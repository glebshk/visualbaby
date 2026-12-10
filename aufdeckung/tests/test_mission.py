from __future__ import annotations

import numpy as np
import pytest

from aufdeckung.config import Config
from aufdeckung.planning.mission import MissionController, Phase
from aufdeckung.scenario.model import RainZone, Scenario
from aufdeckung.sim.runner import run_mission


def test_requires_prior_when_not_exploring(cfg: Config) -> None:
    with pytest.raises(ValueError):
        MissionController(cfg.with_overrides({"mission": {"explore": False}}), (0.0, -18.0))


def test_first_setpoint_is_vertical_takeoff(cfg: Config) -> None:
    ctrl = MissionController(cfg, (0.0, -18.0))
    sp = ctrl.update(0.0, np.array([0.0, -18.0, 0.0]))
    assert sp.phase == Phase.TAKEOFF
    assert (sp.x, sp.y) == pytest.approx((0.0, -18.0), abs=0.3)
    assert sp.z == pytest.approx(cfg.flight.max_climb * cfg.flight.setpoint_lead)  # lead-limited climb
    assert ctrl.route[0].z >= cfg.flight.min_alt  # towards a safe altitude first


def test_setpoints_stay_close_ahead_on_the_line_to_the_waypoint(cfg: Config) -> None:
    # Regression (Gazebo flight 3): setpoints up to 15 m away made PX4 race at 45 deg tilt.
    from aufdeckung.planning.coverage_planner import Waypoint

    ctrl = MissionController(cfg, (0.0, -18.0))
    ctrl.update(0.0, np.array([0.0, -18.0, 8.0]))
    ctrl.phase = Phase.COVER
    ctrl.route = [Waypoint(15.0, -10.0, 7.0)]
    p = np.array([0.0, -18.0, 8.0])
    sp = ctrl._step(1.0, tuple(p))
    lead = np.array([sp.x, sp.y, sp.z]) - p
    assert np.hypot(lead[0], lead[1]) == pytest.approx(cfg.flight.max_speed * cfg.flight.setpoint_lead)
    direction = np.array([15.0, 8.0, -1.0]) / np.linalg.norm([15.0, 8.0, -1.0])
    np.testing.assert_allclose(lead / np.linalg.norm(lead), direction, atol=1e-9)  # same straight line
    near = ctrl._step(1.1, (14.0, -10.5, 7.0))
    assert (near.x, near.y, near.z) == (15.0, -10.0, 7.0)  # close to the waypoint: the waypoint itself


def test_a_route_planned_in_flight_starts_with_a_stop_where_it_was_planned(cfg: Config) -> None:
    # Regression (structures_2, camera drone): the return home started at 3 m/s, the drone
    # carried on 2 m and then flew an unchecked line from there into a hanging slab.
    ctrl = MissionController(cfg, (0.0, -18.0))
    ctrl.update(0.0, np.array([0.0, -18.0, 0.0]))
    ctrl.phase = Phase.COVER
    p = (5.0, -5.0, 8.5)
    ctrl._start_return(10.0, p)
    assert ctrl.phase == Phase.RETURN
    assert ctrl.route[0].kind == "stop" and ctrl.route[0].xyz == p
    ctrl.phase = Phase.COVER
    ctrl._replan(11.0, p)
    assert ctrl.route[0].kind == "stop" and ctrl.route[0].xyz == p


def test_a_stop_is_done_only_when_the_drone_has_slowed_down(cfg: Config) -> None:
    # Regression (structures_4, camera drone): the stop lies where the drone is when the route is
    # planned, so it counted as reached at once; at 3 m/s the drone carried on 2 m and flew the
    # line home from there, through a wire of a hanging slab.
    from aufdeckung.planning.coverage_planner import Waypoint

    ctrl = MissionController(cfg, (0.0, -18.0))
    ctrl.phase = Phase.COVER
    ctrl.route = [Waypoint(5.0, -5.0, 8.0, "stop"), Waypoint(-5.0, -5.0, 8.0)]
    for k in range(6):  # 3 m/s through the stop
        ctrl.update(10.0 + 0.1 * k, np.array([4.0 + 0.3 * k, -5.0, 8.0]))
        assert ctrl.route[0].kind == "stop"
    sp = ctrl.update(10.6, np.array([5.4, -5.0, 8.0]))
    assert sp.x < 5.4, "back to the stop, not on to the next waypoint from wherever it is"
    for k in range(6):  # hovering at the stop
        ctrl.update(11.0 + 0.1 * k, np.array([5.05, -5.0, 8.0]))
    assert ctrl.route[0].kind != "stop"


def test_open_arena_mission_lifecycle(cfg: Config) -> None:
    result = run_mission(Scenario("open"), cfg)
    m = result.metrics
    phases = [e.detail for e in result.controller.events if e.kind == "phase"]
    assert phases[0] == "takeoff -> cover"
    assert phases[-1].endswith("-> done")
    assert m["completed"] and m["landed_home"]
    assert m["coverage"] > 0.98
    assert m["coverage_bonus"] > 0.95, "an open arena is covered inside the 3 minute bonus window"
    assert m["collisions"] == 0


def test_time_budget_forces_return(cfg: Config, simple_scenario: Scenario) -> None:
    short = cfg.with_overrides({"mission": {"time_budget": 70.0, "return_reserve": 10.0}})
    result = run_mission(simple_scenario, short)
    kinds = [e.kind for e in result.controller.events]
    assert "time_budget" in kinds
    assert result.metrics["landed_home"]
    assert result.metrics["mission_time"] <= 70.0 + 5.0


def test_rain_over_route_is_avoided_and_revisited(cfg: Config) -> None:
    sc = Scenario("rain", rain_zones=(RainZone(0.0, 0.0, 4.0, t_on=10.0, t_off=150.0),))
    result = run_mission(sc, cfg)
    m = result.metrics
    assert m["rain_exposure_s"] <= 5.0, "drone leaves a rain zone that switches on around it"
    assert m["coverage"] > 0.97, "the rain area is imaged after the rain stops"
    assert m["collisions"] == 0


def test_rain_switching_on_over_drone_triggers_escape(cfg: Config) -> None:
    sc = Scenario("rain_start", rain_zones=(RainZone(0.0, -12.0, 3.0, t_on=6.0, t_off=60.0),))
    result = run_mission(sc, cfg)
    assert result.metrics["rain_exposure_s"] <= 5.0
    assert result.metrics["landed_home"]


def test_hold_is_left_as_soon_as_a_way_home_exists(cfg: Config) -> None:
    # Regression (first Gazebo flight): after a failed return the drone hovered in HOLD forever.
    ctrl = MissionController(cfg, (0.0, -18.0))
    ctrl.phase = Phase.HOLD
    for k in range(6):  # hovering: the stop where the way home was planned is done once known
        sp = ctrl.update(20.0 + 0.1 * k, np.array([0.0, -10.0, 8.0]))
    assert ctrl.phase in (Phase.RETURN, Phase.LAND)
    assert (sp.x, sp.y) != (0.0, -10.0) or sp.z != 8.0  # it is heading somewhere, not holding
    assert any(e.kind == "phase" and "hold ->" in e.detail for e in ctrl.events)


def test_phantoms_at_flight_height_around_home_keep_home_flyable(cfg: Config) -> None:
    # Regression (Gazebo flights): misplaced facade hits at flight height near the take-off pad got
    # the +2 m top-beam margin, the home cell became "not flyable", and the drone hovered in HOLD.
    home = (0.0, -18.0)
    ctrl = MissionController(cfg, home)
    ring = np.array([[home[0] + r * np.cos(a), home[1] + r * np.sin(a), 8.1]
                     for r in (0.6, 1.2, 1.8) for a in np.linspace(0, 2 * np.pi, 24, endpoint=False)])
    ctrl.update(0.0, np.array([home[0], home[1], 0.0]))
    ctrl.update(2.0, np.array([home[0], home[1], 8.0]), (ring, np.ones(len(ring), dtype=bool)))
    ctrl.update(3.5, np.array([home[0], home[1], 8.0]))  # rebuild the flight map
    iy, ix = ctrl.fm.cell(*home)
    assert ctrl.fm.hard_ok[iy, ix]
    assert ctrl.phase != Phase.HOLD


def test_cage_net_and_outside_world_are_not_mapped(cfg: Config) -> None:
    # The lidar sees the net (and, in the real cage, people and trees through it). Known structure:
    # it must not become obstacles; an obstacle right along the edge must still be mapped.
    ctrl = MissionController(cfg, (0.0, -18.0))
    r_in = cfg.arena.diameter / 2 * np.cos(np.pi / cfg.arena.n_sides)  # distance to a net panel
    # on the net, outside the cage, at the ceiling
    net = np.array([[0.0, -r_in + 0.2, 8.5], [0.0, -r_in - 3.0, 8.0], [0.0, 0.0, 12.9]])
    edge_box = np.array([[3.0, -r_in + 1.2, 6.0]])  # a building top 1.2 m inside the net
    pts = np.vstack([net, edge_box])
    for t in (1.0, 1.1):  # two scans: a cell must be confirmed (planner.lidar_confirm_scans)
        ctrl.update(t, np.array([0.0, -18.0, 8.0]), (pts, np.zeros(len(pts), dtype=bool)))
    hm, spec = ctrl.hm, ctrl.spec
    assert hm.height[spec.index(0.0, -r_in + 0.2)] == 0.0
    assert hm.height[spec.index(0.0, 0.0)] == 0.0
    assert hm.height[spec.index(3.0, -r_in + 1.2)] == pytest.approx(6.0)


def test_far_hits_are_mapped_only_from_closer(cfg: Config) -> None:
    # Regression (Gazebo flight 6): an attitude error of 2-3 deg moves a hit 20 m away by about 1 m,
    # and such hits drew phantom walls. Beyond planner.lidar_map_range a hit only carves free space.
    ctrl = MissionController(cfg, (0.0, -18.0))
    wall = np.array([[0.0, -18.0 + cfg.planner.lidar_map_range + 3.0, 6.0]])
    cell = ctrl.spec.index(wall[0, 0], wall[0, 1])
    for t in (1.0, 1.1):  # two scans: a cell must be confirmed (planner.lidar_confirm_scans)
        ctrl.update(t, np.array([0.0, -18.0, 8.0]), (wall, np.zeros(1, dtype=bool)))
    assert ctrl.hm.height[cell] == 0.0
    for t in (2.0, 2.1):
        ctrl.update(t, np.array([0.0, -12.0, 8.0]), (wall, np.zeros(1, dtype=bool)))
    assert ctrl.hm.height[cell] == pytest.approx(6.0)


def test_tilted_camera_turns_into_the_direction_of_flight(tilted_cfg: Config, cfg: Config) -> None:
    import math

    from aufdeckung.planning.coverage_planner import Waypoint

    for c, expected in ((tilted_cfg, math.atan2(8.0, 15.0)), (cfg, 0.0)):
        ctrl = MissionController(c, (0.0, -18.0), prior=())
        ctrl.update(0.0, np.array([0.0, -18.0, 5.0]))
        ctrl.phase = Phase.COVER
        ctrl.route = [Waypoint(15.0, -10.0, 5.0)]
        assert ctrl._step(1.0, (0.0, -18.0, 5.0)).yaw == pytest.approx(expected)
        ctrl.route = [Waypoint(15.0, -10.0, 5.0, "view", 2.0)]
        assert ctrl._step(1.1, (0.0, -18.0, 5.0)).yaw == pytest.approx(2.0 if c is tilted_cfg else 0.0)


def test_below_a_level_leg_the_drone_climbs_on_the_spot_first(cfg: Config) -> None:
    from aufdeckung.planning.coverage_planner import Waypoint

    ctrl = MissionController(cfg, (0.0, -18.0))
    ctrl.update(0.0, np.array([0.0, -18.0, 8.0]))
    ctrl.phase = Phase.COVER
    ctrl.route = [Waypoint(10.0, -18.0, 8.0)]
    sp = ctrl._step(1.0, (0.0, -18.0, 7.0))  # 1 m below the leg (overshot a descent)
    assert (sp.x, sp.y) == (0.0, -18.0) and sp.z == pytest.approx(8.0)
    sp = ctrl._step(1.1, (0.0, -18.0, 7.8))  # within the waypoint tolerance: fly the leg
    assert sp.x > 0.0


def test_camera_drone_without_lidar_needs_the_prior(tilted_cfg: Config) -> None:
    with pytest.raises(ValueError):
        run_mission(Scenario("open"), tilted_cfg, use_prior=False)
