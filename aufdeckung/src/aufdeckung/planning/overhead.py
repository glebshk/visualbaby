"""Leaving from under an overhead structure (a pergola, a deck over the start pad), and coming back.

The flight map is 2.5D: one surface height per cell. A roof with free space below it looks solid
from the ground up, so above the start pad it asks for roof top plus clearance, and the take-off
would climb straight into it. With the prior (the layout plan) the shapes are known in 3D. Under a
roof the drone flies a *low layer*: one altitude below the lowest underside around the start
(minus the vertical clearance), through cells where nothing reaches into the band of +- the
vertical clearance around that altitude, to the nearest cell with open sky. Nothing above the low
altitude stands within the clearance of that cell, so the climb there is safe. The return comes
back the same way.

Only with the prior: the camera drone has no sensor that looks up, and the lidar drone's map in
explore mode is the 2.5D height map.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from itertools import pairwise

import numpy as np

from aufdeckung.config import Config
from aufdeckung.geometry import BoolArray, FloatArray, Shape, footprint_mask
from aufdeckung.mapping.grid import GridSpec, cage_mask
from aufdeckung.planning.coverage_planner import PlanningError
from aufdeckung.planning.flightmap import ALT_STEP, FlightMap
from aufdeckung.planning.paths import astar, reachable, smooth

LOW_MIN_ALT_M = 1.0  # lowest altitude to leave at (ground effect, take-off overshoot)
_EXIT_CANDIDATES = 8  # nearest open-sky cells tried with A*


class NoLowExitError(PlanningError):
    """There is a roof over the start but no safe way out under it."""


@dataclass
class LowLayer:
    alt: float  # the altitude flown under the roof
    fm: FlightMap  # flyable at ``alt``
    roof: FloatArray  # per cell: lowest underside above the ground within the clearance (inf: none)
    open_sky: BoolArray  # flyable at ``alt`` and nothing overhead: the climb from here is safe
    zone: BoolArray  # the roofed cells reachable at ``alt`` from the start pad
    start_roof: str  # name of the structure over the start pad

    def under_roof(self, x: float, y: float, z: float) -> bool:
        """Whether (x, y, z) is below the structure over the start pad (within the clearance)."""
        cell = self.fm.cell(x, y)
        return bool(self.zone[cell]) and z < float(self.roof[cell])

    def exit_path(self, a: tuple[float, float]) -> list[tuple[float, float]]:
        """Low path from ``a`` to the nearest cell with open sky."""
        return self.path(a, self.open_sky)

    def path(self, a: tuple[float, float], b_cells: BoolArray) -> list[tuple[float, float]]:
        """Shortest low path from ``a`` to the nearest reachable cell of ``b_cells`` (smoothed)."""
        start = self.fm.cell(*a)
        if not self.fm.hard_ok[start]:
            raise NoLowExitError(f"({a[0]:.1f}, {a[1]:.1f}) is not flyable at {self.alt:.2f} m")
        targets = b_cells & reachable(self.fm.hard_ok, start)
        if not targets.any():
            raise NoLowExitError(f"no open sky reachable at {self.alt:.2f} m from ({a[0]:.1f}, {a[1]:.1f})")
        gx, gy = self.fm.spec.centers()
        d = np.where(targets, np.hypot(gx - a[0], gy - a[1]), np.inf)
        best: tuple[float, list[tuple[float, float]]] | None = None
        for idx in np.argsort(d, axis=None)[:_EXIT_CANDIDATES]:
            if not np.isfinite(d.flat[idx]):
                break
            cells = astar(self.fm.hard_ok, start, (int(idx // self.fm.spec.nx), int(idx % self.fm.spec.nx)))
            if cells is None:
                continue
            pts = [a] + [self.fm.spec.center(*c) for c in cells[1:]]
            pts = smooth(self.fm, pts)
            length = sum(math.dist(p, q) for p, q in pairwise(pts))
            if best is None or length < best[0]:
                best = (length, pts)
        if best is None:
            raise NoLowExitError(f"no low path from ({a[0]:.1f}, {a[1]:.1f})")
        return best[1]

    def path_home(self, a: tuple[float, float], home: tuple[float, float]) -> list[tuple[float, float]]:
        cells = np.zeros(self.fm.spec.shape, dtype=bool)
        cells[self.fm.cell(*home)] = True
        pts = self.path(a, cells)
        pts[-1] = home
        return pts


def build_low_layer(shapes: tuple[Shape, ...] | list[Shape], start: tuple[float, float], spec: GridSpec,
                    cfg: Config) -> LowLayer | None:
    """The low layer for a start pad under a roof, or None if the sky above the pad is open."""
    fl = cfg.flight
    gx, gy = spec.centers()
    near = [(s, footprint_mask(s, gx, gy, pad=fl.clearance)) for s in shapes]
    roof = np.full(spec.shape, np.inf)
    owner = np.full(spec.shape, -1)
    for i, (s, m) in enumerate(near):
        if s.z0 > 0:
            lower = m & (s.z0 < roof)
            roof[lower] = s.z0
            owner[lower] = i
    start_cell = spec.index(*start)
    if not math.isfinite(roof[start_cell]):
        return None
    name = near[int(owner[start_cell])][0].name or near[int(owner[start_cell])][0].kind
    alt = math.floor((float(roof[start_cell]) - fl.vertical_clearance) / ALT_STEP + 1e-9) * ALT_STEP
    alt = min(alt, fl.min_alt)
    if alt < LOW_MIN_ALT_M:
        raise NoLowExitError(f"{name} over the start pad leaves no room: {alt:.2f} m below it with "
                        f"{fl.vertical_clearance} m clearance, at least {LOW_MIN_ALT_M} m needed")
    ok = cage_mask(spec, cfg.arena, margin=cfg.arena.net_margin)
    overhead = np.zeros(spec.shape, dtype=bool)
    for s, m in near:
        if s.z0 < alt + fl.vertical_clearance and s.top > alt - fl.vertical_clearance:
            ok &= ~m  # reaches into the band around the low altitude
        elif s.z0 >= alt + fl.vertical_clearance:
            overhead |= m
    req = np.where(ok, alt, np.inf)
    layer_fm = FlightMap(spec, req, ok, ok.copy(), alt, alt, alt)
    open_sky = ok & ~overhead
    zone = reachable(ok & overhead, start_cell)
    return LowLayer(alt, layer_fm, roof, open_sky, zone, name)
