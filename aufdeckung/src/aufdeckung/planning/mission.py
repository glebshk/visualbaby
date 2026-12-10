"""Mission controller: the same state machine runs in the Python simulator and the ROS 2 node.

Phases: TAKEOFF -> COVER <-> WAIT -> RETURN -> LAND -> DONE (HOLD on unrecoverable errors).

Every update fuses lidar hits into the height map, books camera coverage and
re-validates the remaining route. The route is replanned when the map or the
active rain zones make it unsafe, when it runs out while unseen cells remain,
or the drone returns home when the time budget requires it.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from enum import Enum

import numpy as np

from aufdeckung.config import Config, FlightConfig
from aufdeckung.geometry import BoolArray, FloatArray, Shape, inside_with_margin, regular_polygon
from aufdeckung.mapping.coverage import CoverageMap
from aufdeckung.mapping.grid import GridSpec, HeightMap, cage_mask
from aufdeckung.planning.coverage_planner import (
    PlanningError,
    Waypoint,
    plan_coverage,
    plan_transit,
)
from aufdeckung.planning.flightmap import FlightMap, build_flight_map, rain_mask
from aufdeckung.planning.overhead import LowLayer, build_low_layer
from aufdeckung.scenario.model import RainZone
from aufdeckung.sensors.camera import visible_cells

HOLD_RETRY_S = 3.0
# A tilted camera faces the direction of flight; legs shorter than this (climbs, position
# corrections) keep the heading instead of spinning the drone around.
TURN_MIN_LEG_M = 0.5
# A stop is done below this speed (m/s), measured over SPEED_WINDOW_S of positions.
STOP_SPEED_MS = 0.3
SPEED_WINDOW_S = 0.5
FREE_BELOW_DRONE_M = 0.6  # body half-height plus position noise
# The cage itself is known structure: its net (and, in the real cage, everything seen through it) is
# not an obstacle to map. Points outside the cage, within this distance of the net or at the ceiling
# are not mapped (their beams still carve free space). 1 m covers the residual position/heading
# error seen in Gazebo (net hits up to 0.8 m inside the net). An obstacle closer than this to the
# net goes unmapped, so ArenaConfig.net_margin keeps the drone NET_IGNORE_M + clearance (2.5 m) from
# the net: such an obstacle stays >= 1.5 m away.
NET_IGNORE_M = 1.0
CEILING_IGNORE_M = 0.5


class Phase(str, Enum):
    TAKEOFF = "takeoff"
    COVER = "cover"
    WAIT = "wait"
    RETURN = "return"
    LAND = "land"
    DONE = "done"
    HOLD = "hold"


@dataclass(frozen=True)
class Setpoint:
    x: float
    y: float
    z: float
    yaw: float  # ENU, rad (0 = +x, counter-clockwise)
    phase: Phase


@dataclass
class MissionEvent:
    t: float
    kind: str
    detail: str = ""


@dataclass
class MissionController:
    cfg: Config
    start: tuple[float, float]
    prior: tuple[Shape, ...] | None = None
    spec: GridSpec = field(init=False)
    hm: HeightMap = field(init=False)
    coverage: CoverageMap = field(init=False)
    need: BoolArray = field(init=False)
    fm: FlightMap = field(init=False)
    rescue_fm: FlightMap = field(init=False)
    phase: Phase = field(init=False, default=Phase.TAKEOFF)
    route: list[Waypoint] = field(init=False, default_factory=list)
    events: list[MissionEvent] = field(init=False, default_factory=list)
    replans: int = field(init=False, default=0)

    def __post_init__(self) -> None:
        self.spec = GridSpec.for_arena(self.cfg.arena, self.cfg.planner.grid_res)
        if self.prior is not None:
            self.hm = HeightMap.from_prior(self.spec, self.cfg.arena, self.prior)
        elif self.cfg.mission.explore:
            self.hm = HeightMap(self.spec, self.cfg.arena)
        else:
            raise ValueError("explore=False needs a prior map")
        self.hm.confirm_scans = max(self.cfg.planner.lidar_confirm_scans, 1)  # lidar on top of a prior too
        if self.cfg.mission.home_clear_radius > 0:
            self.hm.mark_free(self.start[0], self.start[1], 0.0, self.cfg.mission.home_clear_radius)
        self._cage_poly = regular_polygon(self.cfg.arena.diameter, self.cfg.arena.n_sides)
        self.coverage = CoverageMap(self.spec)
        self.need = cage_mask(self.spec, self.cfg.arena)
        fl = self.cfg.flight
        # Reduced margins, only for getting out when the map closes in around the drone.
        self._rescue_cfg = self.cfg.with_overrides({"flight": {
            "clearance": fl.drone_radius + 0.3,
            "vertical_clearance": min(fl.vertical_clearance, 0.75),
            "min_alt": min(fl.min_alt, fl.cruise_alt),
        }})
        self.hopeless = np.zeros(self.spec.shape, dtype=bool)
        self._hopeless_retry_version = -1
        self._rain: tuple[RainZone, ...] = ()
        self._dirty = True
        self._last_check = -math.inf
        self._last_cam = -math.inf
        self._last_replan = -math.inf
        self._last_hold_try = -math.inf
        self._track: deque[tuple[float, tuple[float, float, float]]] = deque()  # recent (t, position)
        self._hold: tuple[float, float, float] | None = None
        self._last_plan_state: tuple[int, int] = (-1, -1)
        self._axis: str | None = None
        self._yaw = 0.0  # commanded heading: fixed for a nadir camera, else the way we fly
        # A roof over the start pad (known from the prior): leave and come back below it.
        self.low: LowLayer | None = None
        self._exit: list[tuple[float, float]] = []
        if self.prior is not None:
            self.low = build_low_layer(self.prior, self.start, self.spec, self.cfg)
            if self.low is not None:
                self._exit = self.low.exit_path(self.start)
                self._log(0.0, "low_exit", f"{self.low.start_roof} over the start: leave at "
                          f"{self.low.alt:.2f} m to ({self._exit[-1][0]:.1f}, {self._exit[-1][1]:.1f})")
        self._rebuild()

    # ----------------------------------------------------------------- public API

    def update(
        self,
        t: float,
        pos: FloatArray,
        scan: tuple[FloatArray, BoolArray] | None = None,
        rain_active: tuple[RainZone, ...] = (),
        yaw: float | None = None,
    ) -> Setpoint:
        """One control step. ``yaw`` is the drone's measured heading (ENU, rad); without it the
        camera is assumed to point where it was last commanded to."""
        p = (float(pos[0]), float(pos[1]), float(pos[2]))
        self._track.append((t, p))
        while self._track[-1][0] - self._track[0][0] > SPEED_WINDOW_S:
            self._track.popleft()
        if p[2] > 1.0:
            # The drone occupies its own position: nothing below it reaches up to it.
            self.hm.mark_free(p[0], p[1], p[2] - FREE_BELOW_DRONE_M, self.cfg.flight.drone_radius)
        if scan is not None and len(scan[0]) and self.hm.integrate_hits(
                scan[0], p[2], scan[1], origin=p, mapped=self.mapping_mask(scan[0], p)):
            self._dirty = True
        if tuple(rain_active) != self._rain:
            self._rain = tuple(rain_active)
            self._dirty = True
            self._log(t, "rain", f"{len(self._rain)} zone(s) active")
            if self.phase == Phase.WAIT:
                self._set_phase(t, Phase.COVER)
                self.route = []
        if t - self._last_cam >= 1.0 / self.cfg.camera.rate_hz and p[2] > 0.5:
            self._last_cam = t
            iy, ix = visible_cells(p, self.hm.height, self.spec, self.cfg.camera,
                                   self._yaw if yaw is None else yaw)
            mask = np.zeros(self.spec.shape, dtype=bool)
            mask[iy, ix] = True
            self.coverage.mark(mask, t)

        if self._dirty and t - self._last_check >= self.cfg.planner.replan_min_interval:
            self._last_check = t
            self._dirty = False
            self._rebuild()
            if self.route and not self._route_valid(p):
                self._log(t, "route_invalid", self.phase.value)
                self._replan(t, p)

        self._check_time(t, p)
        if self.phase == Phase.HOLD and t - self._last_hold_try >= HOLD_RETRY_S:
            # HOLD means "no way home was found". The reason can be temporary (a rain zone, a map
            # artefact that later scans correct), so keep looking instead of hovering forever.
            self._last_hold_try = t
            self._start_return(t, p)
        return self._step(t, p)

    def mapping_mask(self, pts: FloatArray, origin: tuple[float, float, float]) -> BoolArray:
        """Hits that may raise cells: not the known structure (net, ceiling, outside the cage) and
        within ``lidar_map_range`` of the drone. The others only carve free space."""
        keep: BoolArray = inside_with_margin(pts[:, 0], pts[:, 1], self._cage_poly, NET_IGNORE_M) & (
            pts[:, 2] < self.cfg.arena.height - CEILING_IGNORE_M) & (
            np.hypot(pts[:, 0] - origin[0], pts[:, 1] - origin[1]) <= self.cfg.planner.lidar_map_range)
        return keep

    @property
    def done(self) -> bool:
        return self.phase == Phase.DONE

    # ----------------------------------------------------------------- internals

    def _step(self, t: float, p: tuple[float, float, float]) -> Setpoint:
        tol = self.cfg.flight.waypoint_tolerance
        while self.route and _dist(p, self.route[0].xyz) < tol and (
                self.route[0].kind != "stop" or self._speed() < STOP_SPEED_MS):
            self.route.pop(0)
        if not self.route:
            self._on_route_end(t, p)
        if self.phase == Phase.DONE:
            return Setpoint(self.start[0], self.start[1], 0.0, self._yaw, self.phase)
        if self.phase in (Phase.WAIT, Phase.HOLD) or not self.route:
            if self._hold is None:
                self._hold = p
            return Setpoint(*self._hold, self._yaw, self.phase)
        self._hold = None
        if self.phase == Phase.TAKEOFF and p[2] >= self.cfg.flight.min_alt - tol:
            self._set_phase(t, Phase.COVER)
        if self.phase == Phase.RETURN and len(self.route) == 1:
            self._set_phase(t, Phase.LAND)
        wp = self.route[0]
        target = wp.xyz
        if wp.z - p[2] > tol and math.hypot(wp.x - p[0], wp.y - p[1]) > tol:
            # Below the altitude of a level leg (overshot a descent, or replanned from low):
            # climb on the spot first. Flying the slope up from here would pass below the
            # altitude the leg was planned (and checked) at.
            target = (p[0], p[1], wp.z)
        x, y, z = _lead_limited(p, target, self.cfg.flight)
        if not self.cfg.camera.nadir:
            if wp.yaw is not None:
                self._yaw = wp.yaw
            elif math.hypot(wp.x - p[0], wp.y - p[1]) > TURN_MIN_LEG_M:
                self._yaw = math.atan2(wp.y - p[1], wp.x - p[0])
        return Setpoint(x, y, z, self._yaw, self.phase)

    def _speed(self) -> float:
        """Speed over the last ~0.5 s of positions (inf until known). A stop (``_stop_at``) lies
        where the drone was when the route was planned, so it is within tolerance at once; it is
        done only when the drone has slowed down."""
        if self._track[-1][0] - self._track[0][0] < 0.3:
            return math.inf
        (t0, p0), (t1, p1) = self._track[0], self._track[-1]
        return _dist(p0, p1) / (t1 - t0)

    def _on_route_end(self, t: float, p: tuple[float, float, float]) -> None:
        if self.phase in (Phase.LAND, Phase.RETURN):
            if math.hypot(p[0] - self.start[0], p[1] - self.start[1]) < 1.0 and p[2] < 0.3:
                self._set_phase(t, Phase.DONE)
            else:
                self._start_return(t, p)
            return
        if self.phase in (Phase.TAKEOFF, Phase.COVER):
            self._replan(t, p, route_ended=True)
            if not self.route and self.hopeless.any() and self._hopeless_retry_version != self.hm.version:
                # "Hopeless" is judged on the map known at that moment, which early in the flight
                # is coarse and pessimistic. Before giving up, retry those cells once with the
                # current map (again after each map change); the stall check stops no-progress loops.
                self._hopeless_retry_version = self.hm.version
                self._log(t, "hopeless_retry", f"{int(np.count_nonzero(self.hopeless))} cells")
                self.hopeless[:] = False
                self._replan(t, p, route_ended=True)
            if not self.route:
                if self._rain_blocked_need():
                    self._set_phase(t, Phase.WAIT)
                else:
                    self._start_return(t, p)

    def _replan(self, t: float, p: tuple[float, float, float], route_ended: bool = False) -> None:
        if self.phase in (Phase.RETURN, Phase.LAND):
            self._start_return(t, p)
            return
        if t - self._last_replan < 1e-9 and self.route:
            return
        self._last_replan = t
        self.replans += 1
        need = self.need & ~self.coverage.covered & ~self.hopeless
        try:
            exit_wps = self._low_exit(p)
            q = exit_wps[-1].xyz if exit_wps else p
            axes = (self._axis,) if self._axis else ("x", "y")
            plan = plan_coverage(q, self.hm, self.fm, need, self.cfg, axes=axes,
                                 rescue=self.rescue_fm, anchor=self.start)
            if plan.axis in ("x", "y"):
                self._axis = plan.axis
        except PlanningError as exc:
            self._log(t, "planning_error", str(exc))
            self.route = []
            self._start_return(t, p)
            return
        if plan.hopeless is not None:
            # Cells no reachable viewpoint can image (inside tall buildings, under
            # tree crowns, ...) are dropped for good, except near rain zones.
            soft = rain_mask(self.spec, self._rain, self.cfg.flight.clearance + 6.0)
            self.hopeless |= plan.hopeless & ~soft
        useful = int(np.count_nonzero(plan.predicted & need))
        covered = int(np.count_nonzero(self.coverage.covered))
        # A finished route that taught us nothing new would loop forever: stop instead.
        stalled = route_ended and (covered, useful) == self._last_plan_state
        if route_ended:
            self._last_plan_state = (covered, useful)
        if useful < self.cfg.planner.route_min_gain or stalled:
            self.route = []
        else:
            self.route = (exit_wps or self._stop_at(p)) + plan.waypoints
        self._log(t, "replan", f"#{self.replans} {len(self.route)} wps, +{useful} cells, "
                               f"est {plan.est_time:.0f}s, axis {plan.axis}")

    def _low_exit(self, p: tuple[float, float, float]) -> list[Waypoint]:
        """Under the roof over the start: to its altitude on the spot, then low to open sky."""
        if self.low is None or not self.low.under_roof(*p):
            return []
        path = self.low.exit_path((p[0], p[1]))
        return [Waypoint(x, y, self.low.alt, "under") for x, y in [(p[0], p[1]), *path[1:]]]

    def _start_return(self, t: float, p: tuple[float, float, float]) -> None:
        try:
            if self.low is None:
                wps = [*self._stop_at(p), *plan_transit(p, self.start, self.fm, rescue=self.rescue_fm)]
            elif self.low.under_roof(*p):
                alt = self.low.alt
                wps = [Waypoint(x, y, alt, "under")
                       for x, y in [(p[0], p[1]), *self.low.path_home((p[0], p[1]), self.start)[1:]]]
            else:
                # Home is under a roof: to open sky next to it, down there, then in below the roof.
                ex, ey = self._exit[-1]
                wps = [*self._stop_at(p), *plan_transit(p, (ex, ey), self.fm, rescue=self.rescue_fm),
                       *(Waypoint(x, y, self.low.alt, "under") for x, y in self._exit[::-1])]
        except PlanningError as exc:
            self._log(t, "return_failed", str(exc))
            self.route = []
            self._set_phase(t, Phase.HOLD)
            return
        self.route = [*wps, Waypoint(self.start[0], self.start[1], 0.0, "land")]
        if self.phase not in (Phase.RETURN, Phase.LAND):
            self._set_phase(t, Phase.RETURN)

    def _stop_at(self, p: tuple[float, float, float]) -> list[Waypoint]:
        """A new route is planned and checked from ``p``, but a drone in motion carries on past it
        (3 m/s brakes in 2.3 m at 2 m/s2) and would then fly an unchecked line from where it ends
        up (structures_2: the return home started at full speed and clipped a hanging slab).
        So the route starts with a stop at ``p``, unless ``p`` itself is not safe on the map."""
        iy, ix = self.fm.cell(p[0], p[1])
        if p[2] < 0.5 or not self.fm.hard_ok[iy, ix] or self.fm.required_alt[iy, ix] > p[2] + 0.05:
            return []
        return [Waypoint(*p, "stop")]

    def _check_time(self, t: float, p: tuple[float, float, float]) -> None:
        if self.phase not in (Phase.TAKEOFF, Phase.COVER, Phase.WAIT):
            return
        fl = self.cfg.flight
        home = math.hypot(p[0] - self.start[0], p[1] - self.start[1])
        needed = 1.5 * home / fl.max_speed + (fl.max_alt + p[2]) / fl.max_climb
        if t + needed + self.cfg.mission.return_reserve >= self.cfg.mission.time_budget:
            self._log(t, "time_budget", f"{needed:.0f}s needed to get home")
            self._start_return(t, p)

    def _route_valid(self, p: tuple[float, float, float]) -> bool:
        prev = p
        for i, wp in enumerate(self.route):
            if wp.kind == "under":  # checked against the prior when planned; the prior does not change
                prev = wp.xyz
                continue
            soft = wp.kind == "escape"
            horiz = math.hypot(wp.x - prev[0], wp.y - prev[1])
            if horiz < 0.5:
                iy, ix = self.fm.cell(wp.x, wp.y)
                ok = wp.kind == "land" or (
                    bool((self.fm.hard_ok if soft else self.fm.flyable)[iy, ix])
                    and self.fm.required_alt[iy, ix] <= wp.z + 0.05
                )
            else:
                flat, peak = self.fm.segment_profile((prev[0], prev[1]), (wp.x, wp.y), soft=soft)
                floor = wp.z if i == 0 else min(prev[2], wp.z)
                ok = flat and peak <= floor + 0.05
            if not ok:
                return False
            prev = wp.xyz
        return True

    def _rain_blocked_need(self) -> bool:
        if not self._rain:
            return False
        blocked = rain_mask(self.spec, self._rain, self.cfg.flight.clearance + 6.0)
        return bool((blocked & self.need & ~self.coverage.covered & ~self.hopeless).any())

    def _rebuild(self) -> None:
        unknown = self.prior is None
        self.fm = build_flight_map(self.hm, self.cfg, self._rain, assume_unknown_below_cruise=unknown)
        self.rescue_fm = build_flight_map(self.hm, self._rescue_cfg, self._rain,
                                          assume_unknown_below_cruise=unknown)

    def _set_phase(self, t: float, phase: Phase) -> None:
        if phase != self.phase:
            self._log(t, "phase", f"{self.phase.value} -> {phase.value}")
            self.phase = phase

    def _log(self, t: float, kind: str, detail: str = "") -> None:
        self.events.append(MissionEvent(round(t, 2), kind, detail))


def _lead_limited(p: tuple[float, float, float], target: tuple[float, float, float], fl: FlightConfig
                  ) -> tuple[float, float, float]:
    """The setpoint on the straight line to ``target``, at most ``setpoint_lead`` seconds of flight
    ahead of the drone. PX4's position controller flies at roughly (distance to setpoint) per second,
    capped only by its own 12 m/s: a waypoint 15 m away made it race there at 45 deg tilt (Gazebo
    flight 3). Same straight line, so obstacle clearance is unchanged; only the speed is limited."""
    dx, dy, dz = target[0] - p[0], target[1] - p[1], target[2] - p[2]
    h = math.hypot(dx, dy)
    max_h = fl.max_speed * fl.setpoint_lead
    max_v = fl.max_climb * fl.setpoint_lead
    f = 1.0
    if h > max_h:
        f = min(f, max_h / h)
    if abs(dz) > max_v:
        f = min(f, max_v / abs(dz))
    return p[0] + f * dx, p[1] + f * dy, p[2] + f * dz


def _dist(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    return math.dist(a, b)
