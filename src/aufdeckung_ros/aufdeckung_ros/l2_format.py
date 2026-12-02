"""Unitree L2 point cloud format, without ROS (unit-testable).

The real L2 driver (unilidar_sdk2, unitree_lidar_ros2) publishes `unilidar/cloud` with the fields
x, y, z, intensity (float32), ring (uint16) and time (float32, seconds since the message stamp),
see `PointType` in unitree_lidar_sdk_pcl.h. Point-LIO's L2 handler reads them by name and type
(unilidar_ros::Point in point_lio_ros2/src/preprocess.h); it ignores `ring`.

Gazebo's gpu_lidar captures a whole scan at one instant, but every point still needs its own time.
Point-LIO updates its filter once per distinct point time and inverts a matrix of (points with that
time)^2 entries (esekfom.hpp, update_iterated_dyn_share_modified). With time 0 for all 6,500 points
it inverted a 6,500 x 6,500 matrix per scan and fell 30x behind real time (Gazebo flight 7: 9 s of
data processed in 277 s). The real L2's points are 7.7 us apart, so each one is its own update.
So the simulated points get distinct times SIM_POINT_DT_S apart: 0.65 ms per scan. Spreading them
over a real L2's 83 ms instead would make Point-LIO "undistort" motion that never happened (up to
0.25 m at 3 m/s); over 0.65 ms that invented distortion stays below 2 mm.

Directions: the real L2 scans non-repetitively, every cloud in other directions (measured standing
still with scripts/l2_scan_pattern.py: x20 more of the view after 50 clouds than after one). Gazebo
casts one fixed grid. So the real L2's directions, cloud by cloud, are recorded once (a "pattern",
scripts/l2_scan_pattern.py --save) and the emulator sends, for each of them in order, Gazebo's
nearest ray (pattern_rays). The grid must be fine enough that the real directions keep their own
rays; the --save report says how many do.
"""

from __future__ import annotations

from itertools import pairwise
from pathlib import Path

import numpy as np

# sensor_msgs/PointField datatype codes
FLOAT32 = 7
UINT16 = 4

# Field names, types and order as the real driver; packed offsets. Consumers (PCL, Point-LIO,
# rosbags) read fields by name and offset from the message, so the padding may differ from the
# driver's PCL struct without effect.
L2_DTYPE = np.dtype({
    "names": ["x", "y", "z", "intensity", "ring", "time"],
    "formats": ["<f4", "<f4", "<f4", "<f4", "<u2", "<f4"],
    "offsets": [0, 4, 8, 12, 16, 20],
    "itemsize": 24,
})
L2_FIELDS = (  # (name, offset, datatype, count) for sensor_msgs/PointField
    ("x", 0, FLOAT32, 1),
    ("y", 4, FLOAT32, 1),
    ("z", 8, FLOAT32, 1),
    ("intensity", 12, FLOAT32, 1),
    ("ring", 16, UINT16, 1),
    ("time", 20, FLOAT32, 1),
)

# L2 geometry (user manual v1.1, p. 6 and p. 15): 360 deg around, 0..90 deg above the mounting plane,
# down to -6 deg in negative-angle mode; 0.05 m blind zone, 30 m range at 90 % reflectivity.
L2_MIN_RANGE_M = 0.05
L2_MAX_RANGE_M = 30.0
L2_V_MIN_DEG = -6.0
L2_V_MAX_DEG = 90.0
L2_RINGS = 18  # the driver's cloud_scan_num: 18 mirror sweeps per message
NO_RETURN_MARGIN_M = 0.5  # a beam that hit nothing may be reported at the range limit
SIM_POINT_DT_S = 1e-7  # time between consecutive simulated points (see the module docstring)
L2_H_MIN_DEG, L2_H_MAX_DEG = -180.0, 180.0  # Gazebo's horizontal limits (model.sdf, +-3.14159)
PATTERN_UNIT_DEG = 0.01  # a pattern stores directions as int16 in this unit


def to_l2_cloud(xyz: np.ndarray, intensity: np.ndarray | None = None, *,
                min_range: float = L2_MIN_RANGE_M, max_range: float = L2_MAX_RANGE_M,
                v_min_deg: float = L2_V_MIN_DEG, v_max_deg: float = L2_V_MAX_DEG,
                rings: int = L2_RINGS, point_dt: float = SIM_POINT_DT_S) -> np.ndarray:
    """Sensor-frame points (N, 3) -> structured array in the L2 driver's layout.

    Drops non-finite points, points inside the blind zone and no-return points at the range limit.
    `ring` is the elevation band (0 = lowest), only so the field is meaningful; `time` rises by
    ``point_dt`` from point to point, starting at 0.
    """
    pts = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    inten = (np.zeros(len(pts)) if intensity is None
             else np.asarray(intensity, dtype=np.float64).reshape(-1))
    if len(inten) != len(pts):
        raise ValueError("intensity must have one value per point")
    rng = np.linalg.norm(pts, axis=1)
    keep = np.isfinite(pts).all(axis=1) & np.isfinite(inten) & (rng >= min_range) \
        & (rng < max_range - NO_RETURN_MARGIN_M)
    pts, inten, rng = pts[keep], inten[keep], rng[keep]
    elev = np.degrees(np.arctan2(pts[:, 2], np.hypot(pts[:, 0], pts[:, 1])))
    band = (elev - v_min_deg) / max(v_max_deg - v_min_deg, 1e-9) * rings
    out = np.zeros(len(pts), dtype=L2_DTYPE)
    out["x"], out["y"], out["z"] = pts[:, 0], pts[:, 1], pts[:, 2]
    out["intensity"] = inten
    out["ring"] = np.clip(np.floor(band), 0, rings - 1).astype(np.uint16)
    out["time"] = np.arange(len(out)) * point_dt
    return out


def xyz_intensity(points: object) -> tuple[np.ndarray, np.ndarray | None]:
    """(N, 3) x, y, z and (N,) intensity (or None) from what ``point_cloud2.read_points`` returns:
    a structured array on Humble, a list of tuples on older versions (same rule as
    conversions.cloud_xyz)."""
    if isinstance(points, np.ndarray) and points.dtype.names:
        xyz = np.column_stack([points[n].astype(float).ravel() for n in ("x", "y", "z")])
        inten = points["intensity"].astype(float).ravel() if "intensity" in points.dtype.names else None
        return xyz.reshape(-1, 3), inten
    rows = [tuple(p) for p in points]  # type: ignore[attr-defined]
    if not rows:
        return np.zeros((0, 3)), None
    arr = np.array(rows, dtype=float)
    return arr[:, :3].reshape(-1, 3), (arr[:, 3] if arr.shape[1] > 3 else None)


def imu_offset_in_lidar() -> tuple[float, float, float]:
    """IMU origin in the L2 point cloud frame (unilidar_sdk2 README, section 2), metres."""
    return (-0.007698, -0.014655, 0.00667)


def directions_deg(xyz: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Azimuth (-180..180) and elevation (-90..90) in degrees of sensor-frame points (N, 3)."""
    pts = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    return (np.degrees(np.arctan2(pts[:, 1], pts[:, 0])),
            np.degrees(np.arctan2(pts[:, 2], np.hypot(pts[:, 0], pts[:, 1]))))


def pattern_rays(az_deg: np.ndarray, el_deg: np.ndarray, width: int, height: int, *,
                 h_min: float = L2_H_MIN_DEG, h_max: float = L2_H_MAX_DEG,
                 v_min: float = L2_V_MIN_DEG, v_max: float = L2_V_MAX_DEG) -> np.ndarray:
    """Indices of the Gazebo grid rays nearest to the given directions, in their order, each ray once.

    Grid as Gazebo's gpu_lidar cloud: `height` rows of elevation from v_min to v_max, `width` columns
    of azimuth from h_min to h_max (both ends included), row-major. A direction outside the grid by
    more than half a step is dropped.
    """
    col_f = (np.asarray(az_deg, dtype=np.float64) - h_min) / ((h_max - h_min) / (width - 1))
    row_f = (np.asarray(el_deg, dtype=np.float64) - v_min) / ((v_max - v_min) / max(height - 1, 1))
    ok = (col_f > -0.5) & (col_f < width - 0.5) & (row_f > -0.5) & (row_f < height - 0.5)
    idx = np.rint(row_f[ok]).astype(np.int64) * width + np.rint(col_f[ok]).astype(np.int64)
    _, first = np.unique(idx, return_index=True)
    return idx[np.sort(first)]


def grid_error_deg(xyz: np.ndarray, width: int, height: int) -> float:
    """Largest angle between a Gazebo cloud's returned points and the grid directions pattern_rays
    assumes for them (a check that the grid is laid out as assumed). nan if nothing returned."""
    pts = np.asarray(xyz, dtype=np.float64).reshape(-1, 3)
    az, el = directions_deg(pts)
    ok = np.isfinite(pts).all(axis=1) & (np.linalg.norm(pts, axis=1) > 0)
    if not ok.any():
        return float("nan")
    k = np.flatnonzero(ok)
    az0 = L2_H_MIN_DEG + (k % width) * (L2_H_MAX_DEG - L2_H_MIN_DEG) / (width - 1)
    el0 = L2_V_MIN_DEG + (k // width) * (L2_V_MAX_DEG - L2_V_MIN_DEG) / max(height - 1, 1)
    a, b = np.radians(np.column_stack([az[ok], el[ok]])), np.radians(np.column_stack([az0, el0]))
    cos_d = (np.sin(a[:, 1]) * np.sin(b[:, 1])
             + np.cos(a[:, 1]) * np.cos(b[:, 1]) * np.cos(a[:, 0] - b[:, 0]))
    return float(np.degrees(np.arccos(np.clip(cos_d, -1.0, 1.0))).max())


def save_pattern(path: Path, scans: list[tuple[np.ndarray, np.ndarray]], source: str) -> None:
    """Store the (azimuth, elevation) degrees of every point of every cloud, in order."""
    unit = PATTERN_UNIT_DEG
    az = np.concatenate([a for a, _ in scans]) if scans else np.zeros(0)
    el = np.concatenate([e for _, e in scans]) if scans else np.zeros(0)
    starts = np.cumsum([0] + [len(a) for a, _ in scans]).astype(np.int32)
    np.savez_compressed(path, az=np.rint(az / unit).astype(np.int16), el=np.rint(el / unit).astype(np.int16),
                        starts=starts, source=np.array(source))


def load_pattern(path: Path) -> list[tuple[np.ndarray, np.ndarray]]:
    with np.load(path) as f:
        az, el, starts = f["az"] * PATTERN_UNIT_DEG, f["el"] * PATTERN_UNIT_DEG, f["starts"]
    return [(az[a:b], el[a:b]) for a, b in pairwise(starts)]
