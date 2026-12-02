"""Unitree L2 point cloud format, without ROS (unit-testable).

The real L2 driver (unilidar_sdk2, unitree_lidar_ros2) publishes `unilidar/cloud` with the fields
x, y, z, intensity (float32), ring (uint16) and time (float32, seconds since the message stamp),
see `PointType` in unitree_lidar_sdk_pcl.h. Point-LIO's L2 handler reads them by name and type
(unilidar_ros::Point in point_lio_ros2/src/preprocess.h); it ignores `ring`.

Gazebo's gpu_lidar captures a whole scan at one instant, so every simulated point gets time 0.
Spreading made-up times over the scan would make Point-LIO "undistort" motion that never happened
(up to 0.25 m at 3 m/s over the 83 ms of a real L2 message).
"""

from __future__ import annotations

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


def to_l2_cloud(xyz: np.ndarray, intensity: np.ndarray | None = None, *,
                min_range: float = L2_MIN_RANGE_M, max_range: float = L2_MAX_RANGE_M,
                v_min_deg: float = L2_V_MIN_DEG, v_max_deg: float = L2_V_MAX_DEG,
                rings: int = L2_RINGS) -> np.ndarray:
    """Sensor-frame points (N, 3) -> structured array in the L2 driver's layout.

    Drops non-finite points, points inside the blind zone and no-return points at the range limit.
    `ring` is the elevation band (0 = lowest), only so the field is meaningful; `time` is 0.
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
    out["time"] = 0.0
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
