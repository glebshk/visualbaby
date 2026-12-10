"""Configuration dataclasses. Defaults follow the Drone Challenge Brunswick Regelwerk 2027."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, fields, is_dataclass, replace
from typing import Any

# Regelwerk 2027, section 5.1 / 5.3 / 6.5
CAGE_DIAMETER_M = 45.0
CAGE_HEIGHT_M = 13.0
RECOMMENDED_ALTITUDE_LIMIT_M = 10.0
MAX_ALLOWED_SPEED_MS = 10.0
TASK1_DURATION_S = 600.0
TASK1_BONUS_WINDOW_S = 180.0
DETECTION_RADIUS_M = 1.0  # "Durchmesser von 2 Metern"


@dataclass(frozen=True)
class ArenaConfig:
    """Cage geometry (regular polygon approximating the DLR net cage)."""

    diameter: float = CAGE_DIAMETER_M
    height: float = CAGE_HEIGHT_M
    n_sides: int = 16
    net_margin: float = 2.5  # no-fly band along the net (see mission.NET_IGNORE_M)
    origin_lat: float = 52.3110  # placeholder, replace with the surveyed cage centre
    origin_lon: float = 10.5600
    origin_alt: float = 80.0

    def __post_init__(self) -> None:
        if self.diameter <= 0 or self.height <= 0:
            raise ValueError("arena diameter and height must be positive")
        if self.n_sides < 3:
            raise ValueError("arena needs at least 3 sides")
        if not 0 <= self.net_margin < self.diameter / 2:
            raise ValueError("net_margin must be in [0, radius)")


@dataclass(frozen=True)
class CameraConfig:
    """Camera and mount. Defaults: the nadir OakD-Lite IMX214 model in simulation/OakD-Lite_down.

    ``pitch_deg`` is the optical axis below the horizon. 90 looks straight down: the image's long
    side lies along x and the mission holds the yaw. Less looks ahead along the heading: the
    mission then turns the drone (and the camera) into the direction of flight. ``min_agl`` and
    ``max_detect_agl`` bound the distance along the optical axis, which for the nadir camera is
    the height above the surface.
    """

    hfov: float = 1.204
    aspect: float = 4.0 / 3.0
    min_agl: float = 1.0
    max_detect_agl: float = 10.0
    rate_hz: float = 5.0
    pitch_deg: float = 90.0

    @property
    def nadir(self) -> bool:
        return self.pitch_deg >= 90.0 - 1e-9

    @property
    def vfov(self) -> float:
        return 2.0 * math.atan(math.tan(self.hfov / 2.0) / self.aspect)

    def half_extents(self, agl: float) -> tuple[float, float]:
        """Nadir camera: half footprint (along x, along y) on a surface ``agl`` metres below it."""
        return agl * math.tan(self.hfov / 2.0), agl * math.tan(self.vfov / 2.0)

    def __post_init__(self) -> None:
        if not 0 < self.hfov < math.pi:
            raise ValueError("hfov must be in (0, pi)")
        if self.aspect <= 0 or self.rate_hz <= 0:
            raise ValueError("aspect and rate_hz must be positive")
        if not 0 <= self.min_agl < self.max_detect_agl:
            raise ValueError("need 0 <= min_agl < max_detect_agl")
        if not 0 < self.pitch_deg <= 90:
            raise ValueError("pitch_deg must be in (0, 90]")


@dataclass(frozen=True)
class LidarConfig:
    """Spinning 3D lidar, tilted down so it sees both walls and the ground."""

    h_samples: int = 360
    v_min_deg: float = -60.0
    v_max_deg: float = 10.0
    v_samples: int = 16
    min_range: float = 0.2
    max_range: float = 30.0
    noise_std: float = 0.02
    rate_hz: float = 2.0

    def __post_init__(self) -> None:
        if self.h_samples < 1 or self.v_samples < 1:
            raise ValueError("lidar needs at least one sample per axis")
        if not self.v_min_deg <= self.v_max_deg:
            raise ValueError("v_min_deg must be <= v_max_deg")
        if not 0 <= self.min_range < self.max_range:
            raise ValueError("need 0 <= min_range < max_range")


@dataclass(frozen=True)
class FlightConfig:
    """Vehicle limits and safety margins."""

    cruise_alt: float = 8.0
    min_alt: float = 4.0
    max_alt: float = RECOMMENDED_ALTITUDE_LIMIT_M
    max_speed: float = 3.0
    max_climb: float = 1.5
    max_accel: float = 2.0
    clearance: float = 1.5
    vertical_clearance: float = 1.5
    drone_radius: float = 0.35
    waypoint_tolerance: float = 0.3
    setpoint_lead: float = 1.0  # s of flight: setpoints sent to PX4 are at most this far ahead
    # Heading change rate (deg/s) of the autopilot's position mode: ArduCopter slews yaw at
    # ATC_SLEW_YAW = 60 deg/s by default (55 deg/s measured in the Gazebo flight cam_structures101;
    # PX4: MPC_YAWRAUTO_MAX, 45 deg/s). The simulated drone turns at this rate.
    max_yaw_rate: float = 60.0

    def __post_init__(self) -> None:
        if not 0 < self.min_alt <= self.cruise_alt <= self.max_alt:
            raise ValueError("need 0 < min_alt <= cruise_alt <= max_alt")
        if not 0 < self.max_speed <= MAX_ALLOWED_SPEED_MS:
            raise ValueError(f"max_speed must be in (0, {MAX_ALLOWED_SPEED_MS}] m/s (Regelwerk 5.3)")
        if self.max_climb <= 0 or self.max_accel <= 0:
            raise ValueError("max_climb and max_accel must be positive")
        if self.clearance <= self.drone_radius:
            raise ValueError("clearance must exceed the drone radius")
        if self.setpoint_lead <= 0 or self.max_yaw_rate <= 0:
            raise ValueError("setpoint_lead and max_yaw_rate must be positive")
        if self.vertical_clearance <= 0 or self.waypoint_tolerance <= 0:
            raise ValueError("vertical_clearance and waypoint_tolerance must be positive")


@dataclass(frozen=True)
class PlannerConfig:
    """Coverage planner tuning."""

    grid_res: float = 0.5
    overlap: float = 0.2
    sample_step: float = 1.0
    gapfill_step: float = 1.5
    gapfill_min_gain: int = 4
    # A new plan is flown only if it images at least this many needed cells.
    route_min_gain: int = 4
    replan_min_interval: float = 1.0
    # Scans that must agree before a cell is mapped taller (see HeightMap.confirm_scans).
    lidar_confirm_scans: int = 2
    # Hits farther than this (horizontally) from the drone do not raise cells, they only carve free
    # space: an attitude error of 2-3 deg moves a hit 20 m away by about 1 m. 12 m is 4 s of
    # look-ahead at 3 m/s, while the planner replans within a second.
    lidar_map_range: float = 12.0
    # Scans taken while the drone tilts more than this are not mapped. The attitude estimate is
    # least accurate then (Gazebo: >15 deg tilt gave 55 % phantom points, <3 deg gave 5 %).
    # Only the Gazebo node and the bag analyser apply it: the headless drone does not tilt.
    lidar_max_tilt_deg: float = 10.0

    def __post_init__(self) -> None:
        if self.grid_res <= 0 or self.sample_step <= 0 or self.gapfill_step <= 0:
            raise ValueError("resolutions and steps must be positive")
        if self.lidar_map_range <= 0 or self.lidar_max_tilt_deg <= 0:
            raise ValueError("lidar_map_range and lidar_max_tilt_deg must be positive")
        if not 0 <= self.overlap < 1:
            raise ValueError("overlap must be in [0, 1)")


@dataclass(frozen=True)
class MissionConfig:
    """Mission timing (Flugaufgabe 1)."""

    time_budget: float = TASK1_DURATION_S
    bonus_window: float = TASK1_BONUS_WINDOW_S
    return_reserve: float = 30.0
    explore: bool = True
    # Known-free radius around the take-off point (generated arenas keep 3 m clear; for the real
    # cage take it from the layout plan; 0 disables). Lidar phantoms there made home "unflyable".
    home_clear_radius: float = 2.5

    def __post_init__(self) -> None:
        if self.time_budget <= 0 or self.return_reserve < 0:
            raise ValueError("time_budget must be positive and return_reserve >= 0")


@dataclass(frozen=True)
class SimConfig:
    """Headless simulator settings."""

    dt: float = 0.1
    gnss_std: float = 0.02
    wind_std: float = 0.15
    detection_error_std: float = 0.25
    seed: int = 0
    # Whether the simulated drone carries the lidar. The camera drone does not: it flies on the
    # prior (the layout plan) alone, as in Gazebo with use_lidar:=false.
    lidar: bool = True

    def __post_init__(self) -> None:
        if self.dt <= 0:
            raise ValueError("dt must be positive")


@dataclass(frozen=True)
class Config:
    arena: ArenaConfig = field(default_factory=ArenaConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)
    lidar: LidarConfig = field(default_factory=LidarConfig)
    flight: FlightConfig = field(default_factory=FlightConfig)
    planner: PlannerConfig = field(default_factory=PlannerConfig)
    mission: MissionConfig = field(default_factory=MissionConfig)
    sim: SimConfig = field(default_factory=SimConfig)

    def __post_init__(self) -> None:
        if self.flight.max_alt >= self.arena.height:
            raise ValueError("max_alt must stay below the cage ceiling")

    def with_overrides(self, overrides: dict[str, Any]) -> Config:
        """Return a copy with nested overrides, e.g. ``{"flight": {"max_speed": 4.0}}``."""
        result: Config = _apply(self, overrides)
        return result


def _apply(obj: Any, overrides: dict[str, Any]) -> Any:
    names = {f.name for f in fields(obj)}
    changes: dict[str, Any] = {}
    for key, value in overrides.items():
        if key not in names:
            raise KeyError(f"unknown config key {key!r} for {type(obj).__name__}")
        current = getattr(obj, key)
        if is_dataclass(current) and isinstance(value, dict):
            changes[key] = _apply(current, value)
        else:
            changes[key] = value
    return replace(obj, **changes)
