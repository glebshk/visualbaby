from __future__ import annotations

import math

import numpy as np
import pytest

from aufdeckung.vision.counting import Counter, Sighting, score
from aufdeckung.vision.georef import Camera, Intrinsics, Mount, hit_plane, locate, quat_to_matrix

# The camera drone's AR0234 as in simulation/kameradrohne/model.sdf.
CAM = Camera(Intrinsics.from_hfov(1920, 1200, 0.8954), Mount.pitched(0.1, 0.0, -0.05, math.radians(45)))


def yaw_quat(yaw: float) -> np.ndarray:
    return quat_to_matrix(math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))


def rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr, cp, sp, cy, sy = (math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2),
                              math.sin(pitch / 2), math.cos(yaw / 2), math.sin(yaw / 2))
    return quat_to_matrix(cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                          cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


def test_image_centre_level_drone_hits_ground_ahead() -> None:
    k = CAM.intrinsics
    p = locate(CAM, k.cx, k.cy, np.array([0.0, 0.0, 10.0]), np.eye(3))
    assert p is not None
    # 45 deg down from 9.95 m (camera 5 cm below the body), 0.1 m ahead of the body centre
    assert p == pytest.approx([10.05, 0.0, 0.0], abs=1e-9)


def test_heading_turns_the_point() -> None:
    k = CAM.intrinsics
    p = locate(CAM, k.cx, k.cy, np.array([2.0, 3.0, 10.0]), yaw_quat(math.pi / 2))
    assert p == pytest.approx([2.0, 13.05, 0.0], abs=1e-9)


def test_image_right_is_body_right() -> None:
    k = CAM.intrinsics
    p = locate(CAM, k.width * 0.9, k.cy, np.array([0.0, 0.0, 10.0]), np.eye(3))
    assert p is not None and p[1] < -1.0  # right of a drone flying along +x is -y


def test_project_and_locate_round_trip() -> None:
    rng = np.random.default_rng(1)
    checked = 0
    for _ in range(300):
        att = rpy(*rng.uniform(-0.3, 0.3, 2), rng.uniform(-math.pi, math.pi))
        pos = np.array([*rng.uniform(-20, 20, 2), rng.uniform(3, 12)])
        point = np.array([*(pos[:2] + rng.uniform(-15, 15, 2)), 0.3])
        px = CAM.project(point, pos, att)
        if px is None:
            continue
        back = locate(CAM, *px, pos, att, ground_z=0.0, object_height=0.6)
        assert back == pytest.approx(point, abs=1e-6)
        checked += 1
    assert checked > 30


def test_ray_pointing_up_meets_no_ground() -> None:
    assert hit_plane(np.zeros(3), np.array([1.0, 0.0, 0.1]), 0.0) is None
    down45 = np.array([1.0, 0.0, -1.0]) / math.sqrt(2)
    assert hit_plane(np.array([0.0, 0.0, 10.0]), down45, 0.0, max_range=5.0) is None


def test_counter_merges_sightings_and_drops_one_offs() -> None:
    rng = np.random.default_rng(2)
    truth = [(0.0, 0.0), (5.0, 0.0), (5.0, 5.0)]
    c = Counter(gate=1.0, min_hits=3)
    t = 0.0
    for _ in range(10):
        for x, y in truth:
            dx, dy = rng.normal(0.0, 0.15, 2)
            c.add(Sighting(t, x + dx, y + dy, 0.9))
            t += 0.1
    c.add(Sighting(t, 20.0, 20.0, 0.95))  # a single false detection
    objs = c.objects()
    assert len(objs) == 3
    s = score([(o.x, o.y) for o in objs], truth)
    assert not s.missed and not s.false
    assert max(s.errors) < 0.2


def test_score_reports_missed_and_false() -> None:
    s = score([(0.1, 0.0), (9.0, 9.0)], [(0.0, 0.0), (4.0, 0.0)], radius=1.5)
    assert [(i, j) for i, j, _ in s.pairs] == [(0, 0)]
    assert s.missed == [1]
    assert s.false == [1]
