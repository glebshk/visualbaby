from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from aufdeckung.config import Config
from aufdeckung.export.lagebild import detection_message
from aufdeckung.export.sdf import scenario_to_sdf, write_world
from aufdeckung.export.waypoints import to_ned_setpoints, to_qgc_plan, write_json
from aufdeckung.geo import GeoOrigin
from aufdeckung.planning.coverage_planner import Waypoint
from aufdeckung.scenario.generator import generate


def test_sdf_world_structure(cfg: Config, tmp_path: Path) -> None:
    sc = generate("urban_ring", 4)
    path = write_world(sc, cfg.arena, tmp_path / "w.sdf", world_name="testworld")
    root = ET.parse(path).getroot()
    world = root.find("world")
    assert world is not None and world.get("name") == "testworld"
    names = [m.get("name") for m in world.findall("model")]
    expected = 1 + 2 * cfg.arena.n_sides + 1 + len(sc.obstacles) + len(sc.targets) + len(sc.rain_zones)
    assert len(names) == expected
    assert len(set(names)) == len(names), "model names must be unique for Gazebo"
    plugins = {p.get("filename") for p in world.findall("plugin")}
    assert {"gz-sim-navsat-system", "gz-sim-sensors-system", "gz-sim-imu-system"} <= plugins
    lat = world.find("spherical_coordinates/latitude_deg")
    assert lat is not None and float(lat.text or 0) == cfg.arena.origin_lat


def test_sdf_poses_match_scenario(cfg: Config) -> None:
    sc = generate("sparse", 2)
    root = ET.fromstring(scenario_to_sdf(sc, cfg.arena))
    by_name = {m.get("name"): m for m in root.iter("model")}
    for obs in sc.obstacles:
        pose = by_name[obs.name].findtext("pose")
        assert pose is not None
        x, y, z = (float(v) for v in pose.split()[:3])
        assert (x, y, z) == pytest.approx((obs.x, obs.y, obs.z0 + obs.height / 2), abs=1e-3)
    rain = [m for name, m in by_name.items() if name and name.startswith("rain_zone")]
    assert all(m.find("link/collision") is None for m in rain), "rain is visual only"


def test_ned_setpoints() -> None:
    sp = to_ned_setpoints([Waypoint(3.0, -14.0, 8.0, "sweep")], home=(0.0, -18.0))
    assert sp == [{"x": 4.0, "y": 3.0, "z": 8.0, "w": 90.0, "kind": "sweep"}]


def test_qgc_plan(cfg: Config, tmp_path: Path) -> None:
    wps = [Waypoint(0.0, -18.0, 8.0), Waypoint(10.0, 0.0, 9.0)]
    plan = to_qgc_plan(wps, cfg.arena, cfg.flight, (0.0, -18.0))
    items = plan["mission"]["items"]
    assert [i["command"] for i in items] == [16, 16]
    o = GeoOrigin(cfg.arena.origin_lat, cfg.arena.origin_lon)
    x, y, _ = o.wgs84_to_enu(items[1]["params"][4], items[1]["params"][5])
    assert (x, y) == pytest.approx((10.0, 0.0), abs=0.01)
    assert items[1]["params"][6] == 9.0
    path = write_json(plan, tmp_path / "sub" / "m.plan")
    assert json.loads(path.read_text())["fileType"] == "Plan"


def test_lagebild_message(cfg: Config) -> None:
    msg = detection_message("class1", 5.0, -3.0, cfg.arena, 42.0, confidence=0.9, object_id="a")
    o = GeoOrigin(cfg.arena.origin_lat, cfg.arena.origin_lon)
    x, y, _ = o.wgs84_to_enu(msg["position"]["lat"], msg["position"]["lon"])
    assert (x, y) == pytest.approx((5.0, -3.0), abs=0.01)
    assert msg["class"] == "class1" and msg["mission_time_s"] == 42.0
    json.dumps(msg)
    with pytest.raises(ValueError):
        detection_message("class1", 0, 0, cfg.arena, 0, confidence=1.5)


def test_world_magnetic_field_matches_the_cage_location(cfg: Config) -> None:
    # Regression (Gazebo flights): the world used PX4's example field (~15 deg east of north), which
    # gave a -7.5 deg heading error (4.6 deg gave +3.5 deg): every lidar point rotated about the drone,
    # phantom halos around buildings that grew with range.
    import math

    root = ET.fromstring(scenario_to_sdf(generate("sparse", 0, cfg.arena), cfg.arena))
    east, north, up = (float(v) for v in root.find("world/magnetic_field").text.split())
    assert math.degrees(math.atan2(east, north)) == pytest.approx(7.8, abs=0.5)  # what PX4 expects
    assert up < 0  # field points down in the northern hemisphere
    assert math.degrees(math.atan2(-up, math.hypot(east, north))) == pytest.approx(67.9, abs=1.0)


def test_sdf_target_stands_at_its_height(cfg: Config) -> None:
    from aufdeckung.geometry import Box
    from aufdeckung.scenario.model import Scenario, Target

    deck = Box(0.0, 0.0, 4.0, 2.0, 0.4, z0=4.0, kind="bridge", name="deck")
    t = Target(1.0, 0.0, "class1", "on_deck", size=0.5, z=4.4)
    world = ET.fromstring(scenario_to_sdf(Scenario("s", obstacles=(deck,), targets=(t,)), cfg.arena))
    pose = world.find(".//model[@name='target_on_deck']/pose")
    assert pose is not None and pose.text is not None
    assert float(pose.text.split()[2]) == pytest.approx(4.4 + t.height / 2)


def test_sdf_doll_targets_stand_on_their_spot(cfg: Config) -> None:
    from aufdeckung.scenario.model import Scenario, Target

    ts = (Target(1.0, 2.0, "class1", "a"), Target(-3.0, 4.0, "class2", "b", z=1.5))
    world = ET.fromstring(scenario_to_sdf(Scenario("s", targets=ts), cfg.arena, targets="doll"))
    assert world.find(".//model[@name='target_a']") is None  # no boxes
    incs = {i.findtext("name"): i for i in world.findall(".//include")}
    yaws = []
    for t in ts:
        inc = incs[f"target_{t.name}"]
        assert inc.findtext("uri") == "model://doll"
        x, y, z, _, _, yaw = (float(v) for v in (inc.findtext("pose") or "").split())
        assert (x, y, z) == pytest.approx((t.x, t.y, t.z))  # the doll's origin is its footprint's middle
        yaws.append(yaw)
    assert yaws[0] != pytest.approx(yaws[1])
    with pytest.raises(ValueError):
        scenario_to_sdf(Scenario("s", targets=ts), cfg.arena, targets="cube")


def test_decoys_stand_free_and_carry_their_own_label(cfg: Config, tmp_path: Path) -> None:
    import math

    import numpy as np

    from aufdeckung.geometry import footprint_mask
    from aufdeckung.scenario.decoys import DECOY_MODELS, load_decoys, place_decoys, save_decoys

    sc = generate("structures", 101)
    decoys = place_decoys(sc, cfg.arena, 10)
    assert len(decoys) == 10 and decoys == place_decoys(sc, cfg.arena, 10)  # same arena, same decoys
    assert {d.kind for d in decoys} == set(DECOY_MODELS)
    for d in decoys:
        assert not any(footprint_mask(s, np.array([d.x]), np.array([d.y]), pad=0.5)[0] for s in sc.obstacles)
        assert all(math.hypot(d.x - t.x, d.y - t.y) >= 2.5 for t in sc.targets)
    save_decoys(decoys, tmp_path / "d.yaml")
    assert load_decoys(tmp_path / "d.yaml") == decoys
    world = ET.fromstring(scenario_to_sdf(sc, cfg.arena, targets="doll", decoys=decoys))
    incs = [i for i in world.findall(".//include") if (i.findtext("name") or "").startswith("decoy_")]
    assert len(incs) == 10
    for inc, d in zip(incs, decoys, strict=True):
        assert inc.findtext("uri") == DECOY_MODELS[d.kind]
        assert inc.findtext("static") == "true"
        assert inc.findtext("plugin/label") == "2"


@pytest.mark.parametrize(("step_ms", "step", "rate"), [(4, "0.004", "250"), (1, "0.001", "1000")])
def test_sdf_physics_step(cfg: Config, step_ms: int, step: str, rate: str) -> None:
    world = ET.fromstring(scenario_to_sdf(generate("sparse", 0), cfg.arena, physics_step_ms=step_ms))
    assert world.findtext("world/physics/max_step_size") == step
    assert world.findtext("world/physics/real_time_update_rate") == rate
