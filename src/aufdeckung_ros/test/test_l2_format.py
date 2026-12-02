"""The simulated L2 must deliver exactly the fields Point-LIO reads (no ROS needed)."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from aufdeckung_ros.l2_format import (
    FLOAT32,
    L2_DTYPE,
    L2_FIELDS,
    L2_RAYS_PER_SCAN,
    L2_RINGS,
    UINT16,
    imu_offset_in_lidar,
    pick_rays,
    to_l2_cloud,
    xyz_intensity,
)


def test_layout_matches_point_lio_unilidar_point():
    # point_lio_ros2/src/preprocess.h: float x, y, z, intensity; uint16 ring; float time (read by name).
    assert [f[0] for f in L2_FIELDS] == ["x", "y", "z", "intensity", "ring", "time"]
    types = {name: dtype for name, _off, dtype, _cnt in L2_FIELDS}
    assert types == {"x": FLOAT32, "y": FLOAT32, "z": FLOAT32, "intensity": FLOAT32,
                     "ring": UINT16, "time": FLOAT32}
    for name, offset, _dtype, count in L2_FIELDS:
        assert L2_DTYPE.fields[name][1] == offset
        assert count == 1
    assert L2_DTYPE.itemsize == 24


def test_points_keep_their_position_and_intensity():
    xyz = np.array([[5.0, 0.0, -2.0], [0.0, 3.0, 1.0], [-1.0, -1.0, 4.0]])
    out = to_l2_cloud(xyz, np.array([10.0, 20.0, 30.0]))
    assert len(out) == 3
    np.testing.assert_allclose(np.column_stack([out["x"], out["y"], out["z"]]), xyz, atol=1e-6)
    np.testing.assert_allclose(out["intensity"], [10.0, 20.0, 30.0])


def test_every_point_has_its_own_time_within_a_millisecond():
    # Regression (Gazebo flight 7): with time 0 for all points, Point-LIO made one filter update per
    # scan with a 6,500 x 6,500 matrix inverse and fell 30x behind real time. Distinct times give
    # one point per update, as with the real L2; a short span keeps invented motion distortion tiny.
    rng = np.random.default_rng(0)
    xyz = rng.uniform(1.0, 20.0, (6480, 3))
    t = to_l2_cloud(xyz)["time"].astype(float)
    assert len(np.unique(t)) == len(t)
    assert np.all(np.diff(t) > 0)
    assert t[0] == 0.0 and t[-1] < 1e-3  # 0.65 ms: below 2 mm of invented motion at 3 m/s


def test_drops_nan_blind_zone_and_no_return_points():
    xyz = np.array([
        [2.0, 0.0, 0.0],          # kept
        [np.nan, 0.0, 0.0],       # invalid
        [np.inf, 0.0, 0.0],       # no return reported as inf
        [0.03, 0.0, 0.0],         # inside the 0.05 m blind zone
        [29.8, 0.0, 0.0],         # at the 30 m limit: no return
    ])
    out = to_l2_cloud(xyz)
    assert len(out) == 1
    assert out["x"][0] == pytest.approx(2.0)


def test_ring_follows_elevation_within_bounds():
    elev = np.radians(np.linspace(-6.0, 90.0, 50))
    xyz = np.column_stack([5 * np.cos(elev), np.zeros_like(elev), 5 * np.sin(elev)])
    rings = to_l2_cloud(xyz)["ring"].astype(int)
    assert rings.min() == 0 and rings.max() == L2_RINGS - 1
    assert np.all(np.diff(rings) >= 0)


def test_reads_structured_and_tuple_clouds():
    structured = np.zeros(2, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4")])
    structured["x"], structured["intensity"] = [1.0, 2.0], [7.0, 8.0]
    xyz, inten = xyz_intensity(structured)
    assert xyz.shape == (2, 3) and list(inten) == [7.0, 8.0]
    xyz, inten = xyz_intensity([(1.0, 2.0, 3.0)])
    assert xyz.tolist() == [[1.0, 2.0, 3.0]] and inten is None
    xyz, inten = xyz_intensity([])
    assert xyz.shape == (0, 3)


def test_imu_offset_matches_point_lio_extrinsic():
    # point_lio's unilidar_l2.yaml extrinsic_T (lidar in IMU frame) is the negated IMU offset.
    extrinsic_t = (0.007698, 0.014655, -0.00667)
    assert all(math.isclose(a, -b) for a, b in zip(imu_offset_in_lidar(), extrinsic_t, strict=True))


def test_each_cloud_uses_other_rays_and_together_they_fill_the_grid():
    # The real L2 is non-repetitive; a repeated grid laid the ground into Point-LIO's map as thin
    # rings and tilted it during a straight climb (flight 9). Gazebo's grid: 540 x 54 rays.
    rng = np.random.default_rng(0)
    n_grid = 540 * 54
    clouds = [pick_rays(n_grid, rng) for _ in range(10)]
    for idx in clouds:
        assert len(idx) == L2_RAYS_PER_SCAN == len(np.unique(idx))
        assert np.all(np.diff(idx) > 0)  # scan order kept: point times follow it
        assert idx.min() >= 0 and idx.max() < n_grid
    assert len(np.intersect1d(clouds[0], clouds[1])) < 0.4 * L2_RAYS_PER_SCAN
    assert len(np.unique(np.concatenate(clouds))) > 0.85 * n_grid


def test_a_small_cloud_keeps_all_its_rays():
    assert pick_rays(100, np.random.default_rng(0)).tolist() == list(range(100))
