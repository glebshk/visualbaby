from __future__ import annotations

import math

import numpy as np
import pytest

from aufdeckung.config import Config
from aufdeckung.scenario.generator import PRESETS, generate
from aufdeckung.scenario.model import Scenario
from aufdeckung.sim.benchmark import Criteria, format_summary, run_benchmark
from aufdeckung.sim.drone import KinematicDrone
from aufdeckung.sim.metrics import observable_mask, summarize
from aufdeckung.sim.runner import run_mission


def test_drone_respects_limits(cfg: Config) -> None:
    d = KinematicDrone(cfg.flight, (0.0, 0.0, 0.0))
    speeds = []
    for _ in range(400):
        d.step((30.0, 0.0, 8.0), 0.05)
        speeds.append(float(np.hypot(*d.vel[:2])))
        assert d.vel[2] <= cfg.flight.max_climb + 1e-9
    assert max(speeds) <= cfg.flight.max_speed + 1e-9
    assert np.linalg.norm(d.pos - np.array([30.0, 0.0, 8.0])) < cfg.flight.waypoint_tolerance


def test_drone_does_not_sink_below_ground(cfg: Config) -> None:
    d = KinematicDrone(cfg.flight, (0.0, 0.0, 0.5))
    for _ in range(100):
        d.step((0.0, 0.0, -5.0), 0.1)
    assert d.pos[2] == 0.0


def test_observable_excludes_hidden_cells(cfg: Config, simple_scenario: Scenario) -> None:
    obs = observable_mask(simple_scenario, cfg)
    from aufdeckung.mapping.grid import GridSpec

    spec = GridSpec.for_arena(cfg.arena, cfg.planner.grid_res)
    assert not obs[spec.index(8.0, 2.0)], "inside the ceiling-high tower"
    assert obs[spec.index(-8.0, 4.0)], "roof of the low building"
    assert obs[spec.index(0.0, 0.0)]


def test_simple_scenario_both_modes(cfg: Config, simple_scenario: Scenario) -> None:
    for prior in (False, True):
        m = run_mission(simple_scenario, cfg, use_prior=prior).metrics
        assert m["collisions"] == 0
        assert m["min_clearance"] >= Criteria().min_clearance
        assert m["coverage"] >= 0.95
        assert m["targets_found"] == m["targets_observable"] == 3
        assert m["landed_home"]
        assert m["mission_time"] <= cfg.mission.time_budget


def test_run_is_reproducible(cfg: Config, simple_scenario: Scenario) -> None:
    a = run_mission(simple_scenario, cfg).metrics
    b = run_mission(simple_scenario, cfg).metrics
    assert a == b


def test_reports_have_small_georeference_error(cfg: Config, simple_scenario: Scenario) -> None:
    result = run_mission(simple_scenario, cfg)
    assert all(r.error < 2.0 for r in result.reports)
    assert all(math.isfinite(r.t_found) for r in result.reports)


def test_summarize() -> None:
    assert summarize([1.0, 3.0]) == {"mean": 2.0, "min": 1.0, "max": 3.0}
    assert math.isnan(summarize([])["mean"])


def test_benchmark_report(cfg: Config) -> None:
    report = run_benchmark(["street"], [0], cfg, workers=1)
    assert report["per_preset"]["street"]["runs"] == 1
    text = format_summary(report)
    assert "street" in text and ("PASS" in text or "FAIL" in text)


def test_criteria_failures(cfg: Config) -> None:
    m = {"collisions": 1, "min_clearance": 0.2, "coverage_time_budget": 0.5, "completed": False,
         "landed_home": False, "mission_time": 700.0}
    assert len(Criteria().failures(m, cfg)) == 5


# The pergola over dense_urban's start pad: in explore mode nothing tells the drone it is there
# (the simulated lidar looks at most 10 deg up), so it takes off into the roof. With the prior it
# leaves below the roof (planning/overhead.py).
_BLIND_OVERHEAD = pytest.mark.xfail(strict=True, reason="explore mode cannot see the pergola roof")


@pytest.mark.slow
@pytest.mark.parametrize("preset", [pytest.param(p, marks=_BLIND_OVERHEAD) if p == "dense_urban" else p
                                    for p in sorted(PRESETS)])
def test_random_layouts_meet_acceptance_criteria(preset: str, cfg: Config) -> None:
    for seed in (100, 101):
        m = run_mission(generate(preset, seed), cfg).metrics
        assert not Criteria().failures(m, cfg), (preset, seed, m)


@pytest.mark.slow
def test_regression_urban_ring_5_returns_home(cfg: Config) -> None:
    """The lidar closed the map around the drone; it must still find its way home."""
    m = run_mission(generate("urban_ring", 5), cfg).metrics
    assert m["landed_home"] and m["collisions"] == 0


@pytest.mark.slow
@pytest.mark.parametrize("drone", ["nadir", "kameradrohne"])
def test_with_the_prior_the_drone_leaves_below_the_pergola(drone: str, cfg: Config, tilted_cfg: Config
                                                           ) -> None:
    c = tilted_cfg if drone == "kameradrohne" else cfg
    for seed in (100, 101):
        m = run_mission(generate("dense_urban", seed), c, use_prior=True).metrics
        assert not Criteria().failures(m, c), (drone, seed, m)


def test_the_simulated_drone_turns_at_the_autopilot_yaw_rate(tilted_cfg: Config) -> None:
    # ArduCopter slews its heading at about 60 deg/s (55 deg/s in Gazebo); a drone that turns
    # instantly hides every problem with views that need a turn.
    r = run_mission(Scenario("open"), tilted_cfg, use_prior=True, record_every=1)
    t, yaw = r.trajectory[:, 0], r.trajectory[:, 5]
    rate = np.abs((np.diff(yaw) + math.pi) % (2 * math.pi) - math.pi) / np.diff(t)
    assert rate.max() <= math.radians(tilted_cfg.flight.max_yaw_rate) + 1e-6
    assert rate.max() >= 0.9 * math.radians(tilted_cfg.flight.max_yaw_rate), "it does turn"
