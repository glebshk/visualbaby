"""Georeferencing: a pixel in a camera image -> a point on the ground in the world (ENU, m).

The chain, step by step:

1. pixel (u, v) -> ray in the camera frame, from the pinhole intrinsics (fx, fy, cx, cy);
2. camera frame -> body frame, from how the camera is mounted (position and rotation);
3. body frame -> world, from the drone's attitude (IMU) and position (GNSS/RTK or the simulator);
4. the ray meets a horizontal plane: the ground, or the middle of an object of known height on it;
   or, given a surface (vision.surface: roofs, decks), the first spot where it comes down to the
   object's middle above that surface.

Frames follow Gazebo and ROS: the world is ENU, the body is FLU (x forward, y left, z up), and a
camera link looks along its +x with the image's u to the right (-y) and v downwards (-z).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Protocol

import numpy as np

from aufdeckung.geometry import FloatArray


@dataclass(frozen=True)
class Intrinsics:
    """Pinhole camera without distortion: focal lengths and principal point in pixels."""

    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    @classmethod
    def from_hfov(cls, width: int, height: int, hfov: float) -> Intrinsics:
        """Square pixels and the centre of the image, as Gazebo renders a camera of ``hfov`` rad."""
        f = (width / 2.0) / math.tan(hfov / 2.0)
        return cls(f, f, width / 2.0, height / 2.0, width, height)


def rot_y(angle: float) -> FloatArray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def quat_to_matrix(w: float, x: float, y: float, z: float) -> FloatArray:
    """Rotation matrix of a unit quaternion (normalised here)."""
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


@dataclass(frozen=True)
class Mount:
    """Where the camera sits on the body (FLU, m) and how it is turned (camera -> body)."""

    position: tuple[float, float, float]
    rotation: FloatArray

    @classmethod
    def pitched(cls, x: float, y: float, z: float, pitch: float) -> Mount:
        """A camera looking forward, pitched ``pitch`` rad down: SDF pose ``x y z 0 pitch 0``."""
        return cls((x, y, z), rot_y(pitch))


@dataclass(frozen=True)
class Camera:
    intrinsics: Intrinsics
    mount: Mount

    def ray(self, u: float, v: float, position: FloatArray,
            attitude: FloatArray) -> tuple[FloatArray, FloatArray]:
        """World ray (origin, unit direction) through pixel (u, v), the body at ``position`` (ENU)
        turned by ``attitude`` (body -> world rotation matrix)."""
        k = self.intrinsics
        d_cam = np.array([1.0, -(u - k.cx) / k.fx, -(v - k.cy) / k.fy])
        d_world = attitude @ (self.mount.rotation @ d_cam)
        origin = np.asarray(position, dtype=float) + attitude @ np.asarray(self.mount.position)
        direction: FloatArray = d_world / np.linalg.norm(d_world)
        return origin, direction

    def project(self, point: FloatArray, position: FloatArray,
                attitude: FloatArray) -> tuple[float, float] | None:
        """Pixel of a world point, or None when it is behind the camera or outside the image."""
        origin = np.asarray(position, dtype=float) + attitude @ np.asarray(self.mount.position)
        p_cam = self.mount.rotation.T @ (attitude.T @ (np.asarray(point, dtype=float) - origin))
        if p_cam[0] <= 1e-9:
            return None
        k = self.intrinsics
        u = k.cx - k.fx * p_cam[1] / p_cam[0]
        v = k.cy - k.fy * p_cam[2] / p_cam[0]
        if not (0.0 <= u <= k.width and 0.0 <= v <= k.height):
            return None
        return float(u), float(v)


def hit_plane(origin: FloatArray, direction: FloatArray, z: float,
              max_range: float = math.inf) -> FloatArray | None:
    """Where the ray meets the horizontal plane at height ``z``: None when it points away from the
    plane or meets it farther than ``max_range``."""
    dz = direction[2]
    if abs(dz) < 1e-9:
        return None
    t = (z - origin[2]) / dz
    if t <= 0.0 or t > max_range:
        return None
    hit: FloatArray = origin + t * direction
    return hit


class SurfaceLike(Protocol):
    def top(self, x: FloatArray, y: FloatArray, z: FloatArray) -> FloatArray: ...


def hit_surface(origin: FloatArray, direction: FloatArray, surface: SurfaceLike, lift: float = 0.0,
                max_range: float = math.inf, step: float = 0.05) -> FloatArray | None:
    """First point along the ray at most ``lift`` above the surface (sampled every ``step`` m,
    then narrowed down to millimetres): None when that is farther than ``max_range``. Above the
    ground (z = 0) everywhere, so a ray going down stops at z = ``lift`` at the latest."""
    end = max_range
    if direction[2] < -1e-9:
        end = min(end, (lift - origin[2]) / direction[2])
    if not math.isfinite(end) or end <= 0.0:
        return None
    if origin[2] <= float(surface.top(origin[0:1], origin[1:2], origin[2:3])[0]):
        return None  # the camera is inside something solid: nothing it sees can be trusted
    t = np.append(np.arange(step, end, step), end)
    pts = origin + t[:, None] * direction
    below = pts[:, 2] <= surface.top(pts[:, 0], pts[:, 1], pts[:, 2]) + lift + 1e-6
    if not below.any():
        return None
    i = int(np.argmax(below))
    lo, hi = (float(t[i - 1]) if i else 0.0), float(t[i])
    while hi - lo > 1e-3:
        mid = (lo + hi) / 2
        p = origin + mid * direction
        if p[2] <= float(surface.top(p[0:1], p[1:2], p[2:3])[0]) + lift:
            hi = mid
        else:
            lo = mid
    hit: FloatArray = origin + hi * direction
    return hit


def near_edge(origin: FloatArray, direction: FloatArray, hit: FloatArray, surface: SurfaceLike,
              lift: float = 0.0, margin: float = 0.3, step: float = 0.05) -> bool:
    """Whether a small error in the ray would move ``hit`` by metres: on its way the ray passed
    less than ``margin`` above something higher than where it lands (the doll may stand up there),
    or the surface drops by more than ``margin`` within ``margin`` behind the hit (a roof's far
    edge). There a small heading or timing error decides between a roof and the ground metres
    beyond it."""
    t_hit = float(np.linalg.norm(hit - origin))
    flat = np.array([direction[0], direction[1], 0.0])
    here = float(surface.top(hit[0:1], hit[1:2], hit[2:3])[0])
    if np.linalg.norm(flat) > 1e-9:
        beyond = hit + margin * flat / np.linalg.norm(flat)
        if float(surface.top(beyond[0:1], beyond[1:2], hit[2:3])[0]) < here - margin:
            return True
    # On its way the ray clears everything higher than the hit's surface by at least margin.
    t = np.arange(step, t_hit, step)
    if not len(t):
        return False
    pts = origin + t[:, None] * direction
    tops = surface.top(pts[:, 0], pts[:, 1], pts[:, 2])
    grazed = (pts[:, 2] - tops - lift < margin) & (tops > here + margin)
    return bool(grazed.any())


def locate(camera: Camera, u: float, v: float, position: FloatArray, attitude: FloatArray,
           ground_z: float = 0.0, object_height: float = 0.0, max_range: float = math.inf,
           surface: SurfaceLike | None = None) -> FloatArray | None:
    """World point of an object seen at pixel (u, v), the centre of its box.

    The box centre shows the object's middle, so the ray is cut at half its height above the
    ground (or above ``surface``, then ``ground_z`` is not used); on a tilted view, cutting it at
    the ground instead puts the object too far away.
    """
    origin, direction = camera.ray(u, v, position, attitude)
    if surface is not None:
        return hit_surface(origin, direction, surface, object_height / 2.0, max_range)
    return hit_plane(origin, direction, ground_z + object_height / 2.0, max_range)
