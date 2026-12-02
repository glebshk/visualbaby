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
    L2_RINGS,
    UINT16,
    directions_deg,
    grid_error_deg,
    imu_offset_in_lidar,
    load_pattern,
    pattern_rays,
    save_pattern,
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


def gazebo_grid(width: int, height: int, ranges: np.ndarray) -> np.ndarray:
    """A gpu_lidar cloud as Gazebo lays it out: rows of elevation -6..90, columns of azimuth -180..180."""
    el = np.radians(np.linspace(-6.0, 90.0, height))[:, None]
    az = np.radians(np.linspace(-180.0, 180.0, width))[None, :]
    r = ranges.reshape(height, width)
    xyz = np.stack([r * np.cos(el) * np.cos(az), r * np.cos(el) * np.sin(az), r * np.sin(el) + 0 * az],
                   axis=-1)
    return xyz.reshape(-1, 3)


def test_pattern_rays_pick_the_nearest_ray_in_order_once():
    # 0.5 deg grid; directions near rays (row 12 = 0 deg, column 360 = 0 deg) in a given order.
    w, h = 721, 193
    az = np.array([10.1, 0.2, 0.1, -179.9, 200.0, 5.0])
    el = np.array([0.1, -0.2, 0.0, 89.9, 0.0, -7.0])
    rays = pattern_rays(az, el, w, h)
    # 0.1/0.0 rounds to the same ray as 0.2/-0.2 -> once; 200 deg and -7 deg lie outside the grid.
    assert list(rays) == [12 * w + 380, 12 * w + 360, 192 * w + 0]


def test_pattern_directions_reach_the_gazebo_points_within_half_a_step():
    w, h = 721, 193
    rng = np.random.default_rng(0)
    xyz = gazebo_grid(w, h, rng.uniform(1.0, 20.0, w * h))
    assert grid_error_deg(xyz, w, h) < 1e-4
    az, el = rng.uniform(-180, 180, 5000), rng.uniform(-6, 90, 5000)
    got_az, got_el = directions_deg(xyz[pattern_rays(az, el, w, h)])
    want = pattern_rays(az, el, w, h)
    assert len(got_az) == len(want) > 4000
    # each chosen point lies within half a grid step (0.25 deg) of some pattern direction of its ray
    first = {}
    for k, (a, e) in enumerate(zip(az, el, strict=True)):
        first.setdefault(int(pattern_rays(np.array([a]), np.array([e]), w, h)[0]), k)
    k = np.array([first[int(r)] for r in want])
    d_az = (got_az - az[k] + 180) % 360 - 180
    assert np.abs(d_az * np.cos(np.radians(el[k]))).max() < 0.26
    assert np.abs(got_el - el[k]).max() < 0.26


def test_grid_error_notices_a_grid_laid_out_otherwise():
    w, h = 721, 193
    xyz = gazebo_grid(w, h, np.full(w * h, 5.0))
    flipped = xyz.reshape(h, w, 3)[:, ::-1].reshape(-1, 3)  # azimuth running the other way
    assert grid_error_deg(flipped, w, h) > 10.0
    xyz[::3] = np.inf  # no return
    assert grid_error_deg(xyz, w, h) < 1e-4


def test_pattern_survives_saving(tmp_path):
    scans = [(np.array([-179.99, 0.004, 123.456]), np.array([-6.0, 45.678, 89.99])),
             (np.array([1.0]), np.array([2.0]))]
    path = tmp_path / "p.npz"
    save_pattern(path, scans, source="test")
    back = load_pattern(path)
    assert len(back) == 2 and len(back[0][0]) == 3
    for (a, e), (a2, e2) in zip(scans, back, strict=True):
        assert np.abs(a - a2).max() <= 0.0051 and np.abs(e - e2).max() <= 0.0051
