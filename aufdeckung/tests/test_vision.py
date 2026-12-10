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


def test_pose_track_interpolates_position_and_heading() -> None:
    from aufdeckung.vision.poses import PoseTrack, yaw_of

    q0 = (1.0, 0.0, 0.0, 0.0)
    q1 = (math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))  # 90 deg left
    track = PoseTrack(np.array([0.0, 1.0]), np.array([[0.0, 0.0, 5.0], [2.0, 0.0, 5.0]]), np.array([q0, q1]),
                      max_gap=2.0)
    got = track.at(0.5)
    assert got is not None
    pos, att = got
    assert pos == pytest.approx([1.0, 0.0, 5.0])
    assert math.degrees(yaw_of(att)) == pytest.approx(45.0, abs=1e-6)
    assert track.at(-0.1) is None and track.at(1.1) is None


def test_pose_track_refuses_gaps() -> None:
    from aufdeckung.vision.poses import PoseTrack

    q = (1.0, 0.0, 0.0, 0.0)
    track = PoseTrack(np.array([0.0, 2.0]), np.zeros((2, 3)), np.array([q, q]), max_gap=0.5)
    assert track.at(1.0) is None


def test_ardupilot_frames_to_enu() -> None:
    from aufdeckung.vision.poses import frd_ned_to_flu_enu, ned_to_enu, yaw_of

    # Nose to the east: FRD -> NED is a 90 deg turn about down; in ENU that is heading 0 (+x).
    r_ned = quat_to_matrix(math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))
    att = frd_ned_to_flu_enu(r_ned)
    assert math.degrees(yaw_of(att)) == pytest.approx(0.0, abs=1e-9)
    assert att @ np.array([0.0, 0.0, 1.0]) == pytest.approx([0.0, 0.0, 1.0])  # body up stays up
    assert ned_to_enu(1.0, 2.0, -3.0) == pytest.approx([2.0, 1.0, 3.0])


def test_matrix_to_quat_round_trip() -> None:
    from aufdeckung.vision.poses import matrix_to_quat

    for q in ([1, 0, 0, 0], [0.2, -0.5, 0.7, 0.1], [0, 0, 0, 1], [0.01, 0.99, 0.05, -0.1]):
        r = quat_to_matrix(*q)
        assert np.allclose(quat_to_matrix(*matrix_to_quat(r)), r, atol=1e-9)


def test_locate_on_roof_and_under_deck() -> None:
    from aufdeckung.geometry import Box
    from aufdeckung.mapping.grid import GridSpec
    from aufdeckung.vision.surface import Surface

    spec = GridSpec(-20.0, -20.0, 0.1, 400, 400)
    roof = Box(10.0, 0.0, 4.0, 4.0, 2.0)  # building, top 2 m
    deck = Box(10.0, 10.0, 4.0, 4.0, 0.3, z0=3.0)  # bridge deck, 3.0 to 3.3 m
    surface = Surface.from_shapes([roof, deck], spec)
    cam = Camera(Intrinsics.from_hfov(1920, 1200, 0.9), Mount.pitched(0.0, 0.0, 0.0, math.radians(45.0)))
    level = np.eye(3)
    for target, pos in (((10.0, 0.0, 2.0), (6.0, 0.0, 6.0)),  # doll on the roof
                        ((10.0, 10.0, 0.0), (7.5, 10.0, 2.65))):  # doll on the ground under the deck
        mid = np.array([target[0], target[1], target[2] + 0.15])
        uv = cam.project(mid, np.array(pos), level)
        assert uv is not None
        p = locate(cam, *uv, np.array(pos), level, object_height=0.3, surface=surface)
        assert p is not None and np.allclose(p, mid, atol=0.01)
        flat = locate(cam, *uv, np.array(pos), level, object_height=0.3)
        assert flat is not None
    # flat ground puts the roof doll 2 m too far
    uv = cam.project(np.array([10.0, 0.0, 2.15]), np.array([6.0, 0.0, 6.0]), level)
    assert uv is not None
    flat = locate(cam, *uv, np.array([6.0, 0.0, 6.0]), level, object_height=0.3)
    assert flat is not None and flat[0] == pytest.approx(12.08, abs=0.01)


def test_near_edge_flags_rays_that_graze_a_roof() -> None:
    from aufdeckung.geometry import Box
    from aufdeckung.mapping.grid import GridSpec
    from aufdeckung.vision.georef import near_edge
    from aufdeckung.vision.surface import Surface

    spec = GridSpec(-20.0, -20.0, 0.1, 400, 400)
    surface = Surface.from_shapes([Box(10.0, 0.0, 4.0, 4.0, 2.0)], spec)  # roof 8..12 m, 2 m high
    origin = np.array([0.0, 0.0, 6.0])
    for target, edge in (((10.0, 0.0, 2.15), False),  # middle of the roof
                         ((11.9, 0.0, 2.15), True),  # just before the roof's far edge
                         ((5.0, 0.0, 0.15), False),  # ground in front of the building
                         ((19.0, 0.0, 0.15), True),  # ground behind it: the ray cleared the roof by 0.15 m
                         ((25.0, 0.0, 0.15), False)):  # farther behind: cleared by a metre
        hit = np.array(target)
        d = (hit - origin) / np.linalg.norm(hit - origin)
        assert near_edge(origin, d, hit, surface, lift=0.15) is edge, target
