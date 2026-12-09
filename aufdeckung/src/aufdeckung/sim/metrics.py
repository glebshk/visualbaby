"""Ground-truth evaluation helpers."""

from __future__ import annotations

import math

import numpy as np

from aufdeckung.config import Config
from aufdeckung.geometry import BoolArray, distance_to_polygon_edges, ray_cast, regular_polygon
from aufdeckung.mapping.grid import GridSpec, HeightMap, cage_mask
from aufdeckung.planning.flightmap import build_flight_map
from aufdeckung.planning.paths import reachable
from aufdeckung.scenario.model import Scenario
from aufdeckung.sensors.camera import reach as camera_reach
from aufdeckung.sensors.camera import target_visible, view_yaws, visible_cells

Viewpoint = tuple[float, float, float]


def _viewpoints(scenario: Scenario, cfg: Config, step: float) -> tuple[HeightMap, list[Viewpoint]]:
    """Safe camera positions reachable from the start: every ``step`` m, at cruise and at minimum altitude
    (raised where obstacles require it)."""
    spec = GridSpec.for_arena(cfg.arena, cfg.planner.grid_res)
    hm = HeightMap.from_prior(spec, cfg.arena, scenario.obstacles)
    fm = build_flight_map(hm, cfg, (), assume_unknown_below_cruise=False)
    reach = reachable(fm.flyable, fm.cell(*scenario.start))
    stride = max(round(step / spec.res), 1)
    lattice = np.zeros(spec.shape, dtype=bool)
    lattice[::stride, ::stride] = True
    views: list[Viewpoint] = []
    for iy, ix in np.argwhere(lattice & reach):
        x, y = spec.center(int(iy), int(ix))
        req = float(fm.required_alt[iy, ix])
        views += [(x, y, z) for z in sorted({max(req, cfg.flight.cruise_alt), max(req, cfg.flight.min_alt)})]
    return hm, views


def observable_mask(scenario: Scenario, cfg: Config, step: float = 1.0) -> BoolArray:
    """Cells inside the cage that some safe viewpoint reachable from the start can image.

    This is the oracle denominator for coverage: cells under tree crowns, inside
    ceiling-high buildings or in boxed-in courtyards are excluded.
    """
    hm, views = _viewpoints(scenario, cfg, step)
    seen = np.zeros(hm.spec.shape, dtype=bool)
    for pos in views:
        for yaw in view_yaws(cfg.camera):
            vy, vx = visible_cells(pos, hm.height, hm.spec, cfg.camera, yaw)
            seen[vy, vx] = True
    result: BoolArray = seen & cage_mask(hm.spec, cfg.arena)
    return result


def observable_targets(scenario: Scenario, cfg: Config, step: float = 1.0) -> list[str]:
    """Names of the targets that some safe viewpoint reachable from the start sees in 3D.

    A target under a bridge counts if the camera can look in under the deck from the side.
    """
    _, views = _viewpoints(scenario, cfg, step)
    # Upper bound on how far (horizontally) the camera sees: the image cut at max_detect_agl.
    reach_h = camera_reach(cfg.camera, math.inf)
    found = []
    for tgt in scenario.targets:
        near = [v for v in views if abs(v[0] - tgt.x) <= reach_h and abs(v[1] - tgt.y) <= reach_h]
        if any(target_visible(v, tgt.top_center, scenario.obstacles, cfg.camera, yaw)
               for v in near for yaw in view_yaws(cfg.camera)):
            found.append(tgt.name)
    return found


def hidden_from_above(scenario: Scenario) -> list[str]:
    """Names of the targets with something straight above them (a deck, a roof, a tree crown)."""
    up = np.array([[0.0, 0.0, 1.0]])
    return [t.name for t in scenario.targets
            if np.isfinite(ray_cast(np.array(t.top_center), up, list(scenario.obstacles), 20.0)[0])]


def net_distance(x: float, y: float, cfg: Config) -> float:
    poly = regular_polygon(cfg.arena.diameter, cfg.arena.n_sides)
    return float(distance_to_polygon_edges(np.array([x]), np.array([y]), poly)[0])


def summarize(values: list[float]) -> dict[str, float]:
    if not values:
        return {"mean": math.nan, "min": math.nan, "max": math.nan}
    arr = np.array(values, dtype=float)
    return {"mean": float(arr.mean()), "min": float(arr.min()), "max": float(arr.max())}
