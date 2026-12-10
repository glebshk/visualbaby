"""Aufdeckung coverage planner (multi-altitude).

Everything is costed in seconds of flight (``leg_time``): the drone stops at every waypoint, so
a route of many short legs is slow even when it is short.

1. Lay out lawnmower rows (both axes are tried, the faster one wins). Row
   spacing comes from the camera footprint at cruise altitude and the overlap.
2. Sample each row; keep samples that are reachable and would image at least
   one still-unseen cell. Each sample flies at the cell's *transit altitude*:
   cruise altitude, raised locally where obstacles below demand it. A row
   segment is flown at one altitude, the highest it needs: every altitude
   change costs extra stops.
3. Order the row segments greedily (fastest to reach first), joining them with
   A* paths that are smoothed without climbing higher than needed.
4. Gap filling: predict what the route will image (with occlusion), then add
   extra viewpoints - also at low altitude where the map is known. Each one is
   inserted where it delays the route least; the view with the most new cells
   per second of delay goes first.
5. Expand to 3D waypoints: climbs happen before a leg, descents after it, so
   every horizontal leg is flown at or above the required altitude.
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass

import numpy as np

from aufdeckung.config import Config, FlightConfig
from aufdeckung.geometry import BoolArray, FloatArray
from aufdeckung.mapping.grid import HeightMap, IntArray, dilate
from aufdeckung.planning.flightmap import FlightMap, quantize_alt
from aufdeckung.planning.paths import Cell, astar, reachable, smooth
from aufdeckung.sensors.camera import reach as camera_reach
from aufdeckung.sensors.camera import swath_width, view_yaws, visible_cells


class PlanningError(RuntimeError):
    """No safe plan exists (e.g. the drone is boxed in)."""


@dataclass(frozen=True)
class Waypoint:
    x: float
    y: float
    z: float
    kind: str = "transit"
    # Heading to hold on the way to this waypoint (ENU, rad); None: face the direction of travel
    # (tilted camera) or the mission's fixed yaw (nadir camera).
    yaw: float | None = None

    @property
    def xyz(self) -> tuple[float, float, float]:
        return self.x, self.y, self.z


@dataclass
class CoveragePlan:
    waypoints: list[Waypoint]
    predicted: BoolArray
    axis: str
    need_cells: int
    reachable_need_cells: int
    est_time: float
    hopeless: BoolArray | None = None  # need cells no reachable viewpoint can image


@dataclass
class _Sample:
    x: float
    y: float
    z: float
    vis: tuple[IntArray, IntArray]
    yaw: float | None = None  # camera heading the coverage ``vis`` assumes (None: nadir)
    back: tuple[IntArray, IntArray] | None = None  # coverage when a row is flown the other way
    kind: str = "sweep"

    def flipped(self) -> _Sample:
        """The same row sample flown in the opposite direction."""
        if self.yaw is None or self.back is None:
            return self
        return _Sample(self.x, self.y, self.z, self.back, self.yaw + math.pi, self.vis, self.kind)

    @property
    def xyz(self) -> tuple[float, float, float]:
        return self.x, self.y, self.z


# Most gap-fill views per plan; each one is a stop.
MAX_VIEWS = 60


# x, y, z, kind, yaw (see Waypoint.yaw)
_Pt = tuple[float, float, float, str, float | None]


def plan_coverage(
    start: tuple[float, float, float],
    hm: HeightMap,
    fm: FlightMap,
    need: BoolArray,
    cfg: Config,
    axes: tuple[str, ...] = ("x", "y"),
    rescue: FlightMap | None = None,
    anchor: tuple[float, float] | None = None,
) -> CoveragePlan:
    """Plan a route from ``start`` that images as many ``need`` cells as possible.

    ``rescue`` is a flight map with reduced clearances used only to get back into the
    area connected to ``anchor`` (home) when the map has closed in around the drone.
    """
    spec = fm.spec
    fl = cfg.flight
    entry_pts, entry = _entry(start, fm, rescue, anchor)
    reach = reachable(fm.flyable, entry)
    if not reach.any():
        raise PlanningError("no flyable cell reachable from the current position")
    sx, sy = spec.center(*entry)
    s0 = (sx, sy, fm.transit_alt(*entry))
    need_count = int(np.count_nonzero(need))
    if need_count == 0:
        return CoveragePlan([], np.zeros(spec.shape, bool), "-", 0, 0, 0.0)

    # Prefer the axis that images more (in 1 % steps), then the faster route.
    best: tuple[tuple[float, float], list[list[_Sample]], BoolArray, str] | None = None
    for axis in axes:
        rows = _order(_row_segments(axis, fm, hm, reach, need, cfg), s0, fm, fl)
        route, predicted = _link(rows, (sx, sy), fm)
        gained = float(np.count_nonzero(predicted & need)) / need_count
        key = (-round(gained, 2), _route_time(route, s0, fm, fl))
        if best is None or key < best[0]:
            best = (key, rows, predicted, axis)
    assert best is not None
    _, rows, predicted, axis = best

    remaining = need & ~predicted
    views, seeable = _gap_candidates(remaining, fm, hm, reach, cfg)
    home = None if anchor is None else (anchor[0], anchor[1], fm.transit_alt(*fm.cell(*anchor)))
    route, predicted = _link(_insert_views(rows, views, remaining, s0, home, cfg), (sx, sy), fm)

    pts: list[_Pt] = [*entry_pts, (*s0, "transit", None), *route]
    waypoints = to_waypoints([(start[0], start[1], start[2], "start", None), *pts], fm)[1:]
    reach_need = _observable_from(reach, need, fm, hm, cfg)
    return CoveragePlan(waypoints, predicted, axis, need_count, reach_need,
                        estimate_time(waypoints, start, fl), remaining & ~seeable)


def plan_transit(start: tuple[float, float, float], goal: tuple[float, float], fm: FlightMap,
                 rescue: FlightMap | None = None) -> list[Waypoint]:
    """Safe path to ``goal`` (x, y) at transit altitude, ending above the goal."""
    entry_pts, entry = _entry(start, fm, rescue, goal)
    goal_cell = fm.cell(*goal)
    free = fm.flyable.copy()
    free[goal_cell] = free[goal_cell] or bool(fm.hard_ok[goal_cell])
    cells = astar(free, entry, goal_cell)
    if cells is None and rescue is not None and not entry_pts:
        entry_pts, entry = _rescue(start, fm, rescue, goal)
        cells = astar(free, entry, goal_cell)
    if cells is None:
        raise PlanningError(f"goal {goal} is not reachable")
    xy = smooth(fm, [fm.spec.center(*c) for c in cells])
    xy[-1] = (goal[0], goal[1])
    pts: list[_Pt] = [*entry_pts]
    for x, y in xy:
        pts.append((x, y, fm.transit_alt(*fm.cell(x, y)), "transit", None))
    return to_waypoints([(start[0], start[1], start[2], "start", None), *pts], fm)[1:]


# --------------------------------------------------------------------------- steps


def _entry(start: tuple[float, float, float], fm: FlightMap, rescue: FlightMap | None = None,
           anchor: tuple[float, float] | None = None) -> tuple[list[_Pt], Cell]:
    """Points needed to reach a flyable cell (escaping a rain zone if necessary) and that cell."""
    cell = fm.cell(start[0], start[1])
    if fm.flyable[cell]:
        if rescue is not None and anchor is not None and _cut_off(fm, cell, anchor):
            # Flyable here, but the map has closed in: this pocket no longer connects to home.
            # Planning from inside it would see almost nothing and write the rest off as hopeless.
            try:
                return _rescue(start, fm, rescue, anchor)
            except PlanningError:
                pass  # no way out even with reduced margins: work with the pocket
        return [], cell
    hard = fm.hard_ok
    if not hard[cell] and rescue is not None and anchor is not None:
        return _rescue(start, fm, rescue, anchor)
    if not hard[cell]:
        gx, gy = fm.spec.centers()
        d = np.where(hard, np.hypot(gx - start[0], gy - start[1]), np.inf)
        if not np.isfinite(d).any():
            raise PlanningError("no flyable cell in the map")
        cell = (int(np.unravel_index(np.argmin(d), d.shape)[0]),
                int(np.unravel_index(np.argmin(d), d.shape)[1]))
        if fm.flyable[cell]:
            x, y = fm.spec.center(*cell)
            return [(x, y, fm.transit_alt(*cell), "escape", None)], cell
    # Inside a rain zone: shortest path over hard-flyable cells to the nearest flyable cell.
    gx, gy = fm.spec.centers()
    d = np.where(fm.flyable & reachable(hard, cell), np.hypot(gx - start[0], gy - start[1]), np.inf)
    if not np.isfinite(d).any():
        raise PlanningError("trapped: no rain-free flyable cell reachable")
    flat = np.argsort(d, axis=None)[:5]
    for idx in flat:
        target = (int(idx // fm.spec.nx), int(idx % fm.spec.nx))
        path = astar(hard, cell, target)
        if path is not None:
            xy = smooth(fm, [fm.spec.center(*c) for c in path], soft=True)
            return [(x, y, fm.transit_alt(*fm.cell(x, y)), "escape", None) for x, y in xy], target
    raise PlanningError("trapped: no escape path from rain zone")


def _cut_off(fm: FlightMap, cell: Cell, anchor: tuple[float, float]) -> bool:
    """True if ``cell`` cannot reach ``anchor`` on the rain-free flight map.

    Rain is ignored on purpose: an active rain zone between the drone and home is temporary
    and must not trigger a rescue path through it.
    """
    home = fm.cell(*anchor)
    if not fm.hard_ok[home] or not fm.hard_ok[cell]:
        return False
    return not bool(reachable(fm.hard_ok, cell)[home])


def _rescue(start: tuple[float, float, float], fm: FlightMap, rescue: FlightMap,
            anchor: tuple[float, float]) -> tuple[list[_Pt], Cell]:
    """Path on the reduced-clearance map into the flyable area that is connected to ``anchor``."""
    anchor_cell = fm.cell(*anchor)
    home_area = reachable(fm.flyable if fm.flyable[anchor_cell] else fm.hard_ok, anchor_cell)
    if not home_area.any():
        raise PlanningError("home area is not flyable")
    cell = rescue.cell(start[0], start[1])
    gx, gy = fm.spec.centers()
    if not rescue.hard_ok[cell]:
        d0 = np.where(rescue.hard_ok, np.hypot(gx - start[0], gy - start[1]), np.inf)
        if not np.isfinite(d0).any():
            raise PlanningError("no flyable cell in the rescue map")
        idx = int(np.argmin(d0))
        cell = (idx // fm.spec.nx, idx % fm.spec.nx)
    targets = home_area & reachable(rescue.hard_ok, cell)
    d = np.where(targets, np.hypot(gx - start[0], gy - start[1]), np.inf)
    for idx in np.argsort(d, axis=None)[:5]:
        if not np.isfinite(d.flat[idx]):
            break
        target = (int(idx // fm.spec.nx), int(idx % fm.spec.nx))
        path = astar(rescue.hard_ok, cell, target)
        if path is not None:
            xy = smooth(rescue, [rescue.spec.center(*c) for c in path], soft=True)
            pts: list[_Pt] = [(x, y, max(rescue.transit_alt(*rescue.cell(x, y)), start[2]), "escape", None)
                              for x, y in xy]
            return pts, target
    raise PlanningError("trapped: no rescue path back to the home area")


def _row_segments(axis: str, fm: FlightMap, hm: HeightMap, reach: BoolArray, need: BoolArray,
                  cfg: Config) -> list[list[_Sample]]:
    across = swath_width(cfg.camera, fm.cruise_alt, axis) * (1 - cfg.planner.overlap)
    radius = cfg.arena.diameter / 2
    n_rows = max(math.ceil(2 * radius / across), 1)
    offsets = (np.arange(n_rows) - (n_rows - 1) / 2) * across
    along = np.arange(-radius, radius + 1e-9, cfg.planner.sample_step)
    segments: list[list[_Sample]] = []
    for k, off in enumerate(offsets):
        samples = along if k % 2 == 0 else along[::-1]
        # The direction this row is laid out in (the ordering may fly it the other way).
        yaw = (0.0 if axis == "x" else math.pi / 2) + (0.0 if k % 2 == 0 else math.pi)
        current: list[_Sample] = []
        for a in samples:
            x, y = (a, off) if axis == "x" else (off, a)
            sample = _sample(x, y, fm, hm, reach, need, cfg, yaw)
            if sample is not None and current:
                ok, _ = fm.segment_profile((current[-1].x, current[-1].y), (x, y))
                if not ok:
                    segments.append(current)
                    current = []
            if sample is None:
                if current:
                    segments.append(current)
                current = []
            else:
                current.append(sample)
        if current:
            segments.append(current)
    segments = [_level(seg, fm, hm, cfg) for seg in segments]
    return [seg for seg in segments if _row_gain(seg, need) >= cfg.planner.gapfill_min_gain]


def _level(seg: list[_Sample], fm: FlightMap, hm: HeightMap, cfg: Config) -> list[_Sample]:
    """Fly a row segment at one altitude, the highest any of its samples needs.

    Following the required altitude sample by sample makes a sawtooth: every change splits the
    level leg and adds a vertical one, four stops for each dip. Measured on 8 dense_urban layouts
    (camera drone), one altitude per segment was faster and imaged more in the first 3 minutes
    than letting the row dip below its surroundings for stretches longer than 8 or 20 m. Raising
    never breaks the required altitude; the coverage of raised samples is recomputed.
    """
    z = max(s.z for s in seg)
    out = []
    for s in seg:
        p = (s.x, s.y, z)
        if s.z == z:
            out.append(s)
        elif s.yaw is None:
            out.append(_Sample(*p, visible_cells(p, hm.height, fm.spec, cfg.camera)))
        else:
            out.append(_Sample(*p, visible_cells(p, hm.height, fm.spec, cfg.camera, s.yaw), s.yaw,
                               visible_cells(p, hm.height, fm.spec, cfg.camera, s.yaw + math.pi)))
    return out


def _row_gain(seg: list[_Sample], need: BoolArray) -> int:
    """Needed cells a row segment images (the better of its two directions)."""
    gains = []
    for d in ("vis", "back"):
        m = np.zeros(need.shape, dtype=bool)
        for s in seg:
            v = getattr(s, d) or s.vis
            m[v] = True
        gains.append(int(np.count_nonzero(m & need)))
    return max(gains)


def _sample(x: float, y: float, fm: FlightMap, hm: HeightMap, reach: BoolArray, need: BoolArray,
            cfg: Config, yaw: float) -> _Sample | None:
    """A row sample, kept if it images a needed cell. A tilted camera looks along the row, so
    its coverage is stored for both directions the row may be flown in."""
    if not fm.spec.contains(x, y):
        return None
    cell = fm.spec.index(x, y)
    if not reach[cell]:
        return None
    z = fm.transit_alt(*cell)
    if cfg.camera.nadir:
        vis = visible_cells((x, y, z), hm.height, fm.spec, cfg.camera)
        return _Sample(x, y, z, vis) if need[vis].any() else None
    fwd = visible_cells((x, y, z), hm.height, fm.spec, cfg.camera, yaw)
    back = visible_cells((x, y, z), hm.height, fm.spec, cfg.camera, yaw + math.pi)
    if not (need[fwd].any() or need[back].any()):
        return None
    return _Sample(x, y, z, fwd, yaw, back)


def _order(groups: list[list[_Sample]], start: tuple[float, float, float], fm: FlightMap,
           fl: FlightConfig, k_eval: int = 6) -> list[list[_Sample]]:
    """Greedy ordering of sample groups: always fly next to the group that is fastest to reach.

    Groups that cannot be reached are dropped. Rows are flipped when entered from their far end.
    """
    out: list[list[_Sample]] = []
    pos = start
    todo = [g for g in groups if g]
    while todo:
        ends: list[tuple[float, int, bool]] = []
        for gi, g in enumerate(todo):
            for rev in (False, True) if len(g) > 1 else (False,):
                head = g[-1] if rev else g[0]
                ends.append((float(_hop(pos, head.xyz, fl, straight=True)), gi, rev))
        ends.sort()
        best: tuple[float, int, bool] | None = None
        for evaluated, (lower_bound, gi, rev) in enumerate(ends):
            # The straight hop is a lower bound on the time along a path with corners (every
            # corner is a stop): stop once it cannot beat the best found so far.
            if best is not None and (lower_bound >= best[0] - 1e-9 or evaluated >= k_eval):
                break
            head = todo[gi][-1] if rev else todo[gi][0]
            path = _connect((pos[0], pos[1]), (head.x, head.y), fm)
            if path is None:
                continue
            cost = _path_time(path, pos[2], head.z, fl)
            if best is None or cost < best[0]:
                best = (cost, gi, rev)
        if best is None:
            # Remaining groups cannot be reached from here (map changed); drop them.
            break
        _, gi, rev = best
        group = todo.pop(gi)
        if rev:
            group = [s.flipped() for s in group[::-1]]
        out.append(group)
        pos = group[-1].xyz
    return out


def _link(groups: list[list[_Sample]], start: tuple[float, float], fm: FlightMap
          ) -> tuple[list[_Pt], BoolArray]:
    """Route points for ``groups`` in this order, joined by transit paths, and what they image."""
    predicted = np.zeros(fm.spec.shape, dtype=bool)
    route: list[_Pt] = []
    pos = start
    for group in groups:
        path = _connect(pos, (group[0].x, group[0].y), fm)
        if path is None:
            continue
        for x, y in path[1:-1]:
            route.append((x, y, fm.transit_alt(*fm.cell(x, y)), "transit", None))
        head = group[0]
        if head.yaw is not None and len(group) > 1:
            # Fly the link to a row facing the way it goes, turn to the row on arrival (this
            # point replaces the row's first sample). A single view is approached holding its
            # heading: the waypoint at the view is where that heading is commanded.
            route.append((head.x, head.y, head.z, "transit", None))
        for s in group:
            route.append((s.x, s.y, s.z, s.kind, s.yaw))
            predicted[s.vis] = True
        pos = (group[-1].x, group[-1].y)
    return route, predicted


def _connect(a: tuple[float, float], b: tuple[float, float], fm: FlightMap
             ) -> list[tuple[float, float]] | None:
    ok, peak = fm.segment_profile(a, b)
    za = fm.transit_alt(*fm.cell(*a))
    zb = fm.transit_alt(*fm.cell(*b))
    if ok and peak <= max(za, zb) + 1e-6:
        return [a, b]
    cells = astar(fm.flyable, fm.cell(*a), fm.cell(*b))
    if cells is None:
        return None
    pts = [a] + [fm.spec.center(*c) for c in cells[1:-1]] + [b]
    return smooth(fm, pts)


def _gap_candidates(remaining: BoolArray, fm: FlightMap, hm: HeightMap, reach: BoolArray, cfg: Config
                    ) -> tuple[list[_Sample], BoolArray]:
    """Viewpoints that image some of ``remaining``, and which remaining cells any of them sees."""
    seeable = np.zeros(fm.spec.shape, dtype=bool)
    if not remaining.any():
        return [], seeable
    spec = fm.spec
    step = max(round(cfg.planner.gapfill_step / spec.res), 1)
    near = dilate(remaining, camera_reach(cfg.camera, fm.max_alt) / spec.res)
    lattice = np.zeros(spec.shape, dtype=bool)
    lattice[step // 2 :: step, step // 2 :: step] = True
    candidates: list[_Sample] = []
    for iy, ix in np.argwhere(lattice & reach & near):
        x, y = spec.center(int(iy), int(ix))
        req = float(fm.required_alt[iy, ix])
        for z in sorted({quantize_alt(max(req, fm.cruise_alt)), quantize_alt(max(req, fm.min_alt))}):
            for yaw in view_yaws(cfg.camera):
                vis = visible_cells((x, y, z), hm.height, spec, cfg.camera, yaw)
                if np.count_nonzero(remaining[vis]) >= cfg.planner.gapfill_min_gain:
                    candidates.append(_Sample(x, y, z, vis, None if cfg.camera.nadir else yaw, kind="view"))
                if remaining[vis].any():
                    seeable[vis] = True
    return candidates, seeable


def _insert_views(groups: list[list[_Sample]], views: list[_Sample], remaining: BoolArray,
                  start: tuple[float, float, float], home: tuple[float, float, float] | None,
                  cfg: Config) -> list[list[_Sample]]:
    """Add gap-fill views to the ordered ``groups``, each where it delays the route least.

    Delay is the extra flight time of the detour a -> view -> b over a -> b (straight hops,
    see ``_hop``), for every pair of consecutive groups, before the first and after the last
    (then b is ``home``: the drone flies there when the route is done). Greedy: the view with
    the most still-unseen cells per second of delay goes in next, until none images at least
    ``gapfill_min_gain`` cells. Slow views are not dropped: the score is objects found, and the
    time budget check sends the drone home when time runs out.
    """
    seq = list(groups)
    if not views:
        return seq
    fl, pc = cfg.flight, cfg.planner
    shape = remaining.shape
    idx = [np.ravel_multi_index(v.vis, shape) for v in views]
    flat_idx = np.concatenate(idx)
    offsets = np.cumsum([0] + [len(i) for i in idx[:-1]])
    left = remaining.ravel().astype(np.int32)
    pts = np.array([v.xyz for v in views])
    used = np.zeros(len(views), dtype=bool)
    for _ in range(MAX_VIEWS):
        gains = np.add.reduceat(left[flat_idx], offsets)
        a = np.array([start] + [g[-1].xyz for g in seq])
        b = np.array([g[0].xyz for g in seq] + [home if home is not None else (np.nan,) * 3])
        detour = _hop(a[:, None], pts[None], fl) + np.nan_to_num(_hop(pts[None], b[:, None], fl))
        delay = detour - np.nan_to_num(_hop(a, b, fl))[:, None]
        where = np.argmin(delay, axis=0)
        cost = np.maximum(delay[where, np.arange(len(views))], 1e-3)
        rate = np.where(~used & (gains >= pc.gapfill_min_gain), gains / cost, -1.0)
        best = int(np.argmax(rate))
        if rate[best] < 0:
            break
        seq.insert(int(where[best]), [views[best]])
        used[best] = True
        left[idx[best]] = 0
    return seq


def _observable_from(reach: BoolArray, need: BoolArray, fm: FlightMap, hm: HeightMap, cfg: Config
                     ) -> int:
    """Rough count of ``need`` cells observable from the reachable area (for reporting)."""
    near = dilate(reach, camera_reach(cfg.camera, fm.max_alt) / fm.spec.res)
    return int(np.count_nonzero(need & near))


# --------------------------------------------------------------------------- 3D expansion


def to_waypoints(points: list[_Pt], fm: FlightMap) -> list[Waypoint]:
    """Insert climb/descend points so that every horizontal leg clears the terrain below it."""
    if not points:
        return []
    out = [Waypoint(*points[0])]
    for p, q in itertools.pairwise(points):
        soft = q[3] == "escape" or p[3] == "escape"
        _, peak = fm.segment_profile((p[0], p[1]), (q[0], q[1]), soft=soft)
        z_seg = quantize_alt(max(p[2], q[2], peak if math.isfinite(peak) else max(p[2], q[2])))
        if z_seg > out[-1].z + 1e-6:
            out.append(Waypoint(p[0], p[1], z_seg, "climb"))
        out.append(Waypoint(q[0], q[1], z_seg, q[3], q[4]))
        if q[2] < z_seg - 1e-6:
            out.append(Waypoint(q[0], q[1], q[2], q[3], q[4]))
    return _simplify(_without_dips(out), fm)


def _without_dips(wps: list[Waypoint]) -> list[Waypoint]:
    """Drop a descent that the next waypoint climbs straight back from (same x, y): it images
    hardly more, and a fast descent overshoots below the climb that follows."""
    out: list[Waypoint] = []
    for i, w in enumerate(wps):
        if out and i + 1 < len(wps):
            a, b = out[-1], wps[i + 1]
            same_xy = math.hypot(a.x - w.x, a.y - w.y) < 1e-6 and math.hypot(b.x - w.x, b.y - w.y) < 1e-6
            if same_xy and w.z < min(a.z, b.z) - 1e-6:
                continue
        out.append(w)
    return out


def _simplify(wps: list[Waypoint], fm: FlightMap, tol: float = 0.05) -> list[Waypoint]:
    """Drop repeated points and points in line with their neighbours. A point up to ``tol`` off
    the line is dropped only if the shortcut is still safe: it may cut the corner of a cell."""
    if len(wps) <= 2:
        return wps
    out = [wps[0]]
    for i in range(1, len(wps) - 1):
        a, b, c = np.array(out[-1].xyz), np.array(wps[i].xyz), np.array(wps[i + 1].xyz)
        if np.linalg.norm(b - a) < 1e-6:
            continue
        ac = c - a
        denom = float(np.dot(ac, ac))
        if denom > 1e-12:
            t = float(np.clip(np.dot(b - a, ac) / denom, 0.0, 1.0))
            # A waypoint in line is dropped only if the next one asks for the same heading:
            # the leg to a waypoint is flown with that waypoint's yaw.
            off = float(np.linalg.norm(a + t * ac - b))
            in_line = off < 1e-6 or (off < tol and _safe_leg(a, c, fm))
            if in_line and 0.0 < t < 1.0 and wps[i].yaw == wps[i + 1].yaw:
                continue
        out.append(wps[i])
    if np.linalg.norm(np.array(wps[-1].xyz) - np.array(out[-1].xyz)) > 1e-6:
        out.append(wps[-1])
    return out


def _safe_leg(a: FloatArray, b: FloatArray, fm: FlightMap) -> bool:
    ok, peak = fm.segment_profile((float(a[0]), float(a[1])), (float(b[0]), float(b[1])))
    return ok and peak <= min(float(a[2]), float(b[2])) + 1e-6


def leg_time(h: float, dz: float, fl: FlightConfig) -> float:
    """Seconds for one leg between waypoints: ``h`` m level and ``dz`` m up or down at once.

    The mission stops at every waypoint, so each leg accelerates from rest to the speed limit
    and brakes again (trapezoid at ``max_accel``): a 2 m leg takes 2.0 s, 30 m take 11.5 s, as
    long as 10 m at constant speed. Slightly pessimistic: the simulated drone is up to 0.6 s
    faster per leg, as it passes a waypoint within the tolerance before it has fully stopped.
    """
    return max(float(_ramp(h, fl.max_speed, fl.max_accel)), float(_ramp(abs(dz), fl.max_climb, fl.max_accel)))


def estimate_time(wps: list[Waypoint], start: tuple[float, float, float], fl: FlightConfig) -> float:
    total = 0.0
    prev = start
    for w in wps:
        total += leg_time(math.hypot(w.x - prev[0], w.y - prev[1]), w.z - prev[2], fl)
        prev = w.xyz
    return total


def _ramp(d: FloatArray | float, v: float, a: float) -> FloatArray:
    """Stop-to-stop time over ``d`` m with speed limit ``v`` and acceleration ``a``."""
    d = np.maximum(np.asarray(d, dtype=float), 0.0)
    out: FloatArray = np.where(d >= v * v / a, d / v + v / a, 2.0 * np.sqrt(d / a))
    return out


def _hop(a: FloatArray | tuple[float, float, float], b: FloatArray | tuple[float, float, float],
         fl: FlightConfig, straight: bool = False) -> FloatArray:
    """Time from ``a`` to ``b`` (x, y, z) as ``to_waypoints`` flies it: the altitude change on the
    spot, then the level leg (separate stops). ``straight``: as one level leg only (a lower bound
    for paths around obstacles)."""
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    h = _ramp(np.hypot(b[..., 0] - a[..., 0], b[..., 1] - a[..., 1]), fl.max_speed, fl.max_accel)
    if straight:
        return h
    out: FloatArray = h + _ramp(np.abs(b[..., 2] - a[..., 2]), fl.max_climb, fl.max_accel)
    return out


def _path_time(path: list[tuple[float, float]], z0: float, z1: float, fl: FlightConfig) -> float:
    """Time along a transit path (one stop per corner) plus the altitude change."""
    level = sum(float(_ramp(math.hypot(q[0] - p[0], q[1] - p[1]), fl.max_speed, fl.max_accel))
                for p, q in itertools.pairwise(path))
    return level + float(_ramp(abs(z1 - z0), fl.max_climb, fl.max_accel))


def _route_time(route: list[_Pt], start: tuple[float, float, float], fm: FlightMap,
                fl: FlightConfig) -> float:
    pts: list[_Pt] = [(*start, "start", None), *route]
    return estimate_time(to_waypoints(pts, fm)[1:], start, fl)
