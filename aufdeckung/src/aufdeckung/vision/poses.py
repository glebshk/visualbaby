"""The drone's pose at the moment a picture was taken.

Pose messages and images arrive at different times. ``PoseTrack.at`` interpolates the pose to an
image's time stamp (position linearly, attitude along the shorter arc), so a drone turning at
30 deg/s does not put each sighting 3 m off at 10 m range from a 100 ms old attitude.
"""

from __future__ import annotations

import math

import numpy as np

from aufdeckung.geometry import FloatArray
from aufdeckung.vision.georef import quat_to_matrix

# ENU <-> NED swaps x and y and flips z; FLU <-> FRD flips y and z.
_ENU_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
_FLU_FRD = np.diag([1.0, -1.0, -1.0])


def frd_ned_to_flu_enu(attitude_frd_to_ned: FloatArray) -> FloatArray:
    """Rotation body FLU -> world ENU from ArduPilot/PX4's body FRD -> NED."""
    r: FloatArray = _ENU_NED @ attitude_frd_to_ned @ _FLU_FRD
    return r


def matrix_to_quat(r: FloatArray) -> FloatArray:
    """Unit quaternion (w, x, y, z) of a rotation matrix."""
    w = math.sqrt(max(0.0, 1.0 + r[0, 0] + r[1, 1] + r[2, 2])) / 2.0
    x = math.copysign(math.sqrt(max(0.0, 1.0 + r[0, 0] - r[1, 1] - r[2, 2])) / 2.0, r[2, 1] - r[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1.0 - r[0, 0] + r[1, 1] - r[2, 2])) / 2.0, r[0, 2] - r[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1.0 - r[0, 0] - r[1, 1] + r[2, 2])) / 2.0, r[1, 0] - r[0, 1])
    return np.array([w, x, y, z])


def ned_to_enu(north: float, east: float, down: float) -> FloatArray:
    return np.array([east, north, -down])


class PoseTrack:
    """Poses over time: ``times`` (s, increasing), ``positions`` (n, 3) and ``quats`` (n, 4: w, x,
    y, z) of body -> world. Outside the recorded span there is no pose."""

    def __init__(self, times: FloatArray, positions: FloatArray, quats: FloatArray,
                 max_gap: float = 0.5) -> None:
        order = np.argsort(times)
        self.t = np.asarray(times, dtype=float)[order]
        self.p = np.asarray(positions, dtype=float)[order]
        q = np.asarray(quats, dtype=float)[order]
        # q and -q are the same rotation: keep neighbours on the same side so blending works.
        for i in range(1, len(q)):
            if float(np.dot(q[i], q[i - 1])) < 0.0:
                q[i] = -q[i]
        self.q = q
        self.max_gap = max_gap

    def at(self, t: float) -> tuple[FloatArray, FloatArray] | None:
        """(position, attitude matrix) at time ``t``, or None outside the track or across a gap
        longer than ``max_gap`` seconds."""
        if len(self.t) == 0 or t < self.t[0] or t > self.t[-1]:
            return None
        i = int(np.searchsorted(self.t, t))
        if i == 0:
            return self.p[0].copy(), quat_to_matrix(*self.q[0])
        t0, t1 = self.t[i - 1], self.t[i]
        if t1 - t0 > self.max_gap:
            return None
        a = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
        pos: FloatArray = (1 - a) * self.p[i - 1] + a * self.p[i]
        q = (1 - a) * self.q[i - 1] + a * self.q[i]
        return pos, quat_to_matrix(*q)


def yaw_of(attitude: FloatArray) -> float:
    """Heading of the body x axis in the world (ENU, rad, 0 = +x, counter-clockwise)."""
    return math.atan2(attitude[1, 0], attitude[0, 0])
