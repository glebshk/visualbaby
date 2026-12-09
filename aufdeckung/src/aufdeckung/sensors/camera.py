"""Camera model: which surface cells are imaged from a given pose.

Used three ways: by the simulator (true map -> ground-truth coverage), by the
mission controller (belief map -> what we think we have seen) and by the
planner (belief map -> predicted coverage of candidate viewpoints).

The camera looks along ``CameraConfig.pitch_deg`` below the horizon, turned by the drone's yaw
(ENU, rad: 0 = +x, counter-clockwise). A cell is imaged when its surface point lies inside the
image (a pinhole frustum), between ``min_agl`` and ``max_detect_agl`` along the optical axis, and
the straight line to it is not blocked.
"""

from __future__ import annotations

import math

import numpy as np

from aufdeckung.config import CameraConfig
from aufdeckung.geometry import BoolArray, FloatArray, Shape, ray_cast
from aufdeckung.mapping.grid import GridSpec, IntArray

# Headings tried for a tilted camera where the planner chooses a viewpoint freely (gap filling,
# the observability oracle). A nadir camera has one: the mission holds its yaw.
TILTED_VIEW_YAWS = (0.0, math.pi / 2, math.pi, 3 * math.pi / 2)
_BORDER_SAMPLES = 8  # per image edge, for the footprint's bounding box


def view_yaws(camera: CameraConfig) -> tuple[float, ...]:
    return (0.0,) if camera.nadir else TILTED_VIEW_YAWS


def camera_axes(camera: CameraConfig, yaw: float = 0.0) -> tuple[FloatArray, FloatArray, FloatArray]:
    """(optical axis, image width axis, image height axis) as world unit vectors."""
    p = math.radians(camera.pitch_deg)
    cy, sy = math.cos(yaw), math.sin(yaw)
    forward = np.array([math.cos(p) * cy, math.cos(p) * sy, -math.sin(p)])
    if camera.nadir:
        # The image's long side along the heading: x at yaw 0, as the planner's rows assume.
        return forward, np.array([cy, sy, 0.0]), np.array([-sy, cy, 0.0])
    right = np.array([sy, -cy, 0.0])
    up = np.array([cy * math.sin(p), sy * math.sin(p), math.cos(p)])
    return forward, right, up


def _border_rays(camera: CameraConfig, yaw: float) -> FloatArray:
    """Directions (n, 3) through the image border, scaled to unit depth along the optical axis."""
    f, r, u = camera_axes(camera, yaw)
    th, tv = math.tan(camera.hfov / 2), math.tan(camera.vfov / 2)
    s = np.linspace(-1.0, 1.0, _BORDER_SAMPLES)
    one = np.ones_like(s)
    a = np.concatenate([s, s, -one, one])
    b = np.concatenate([-one, one, s, s])
    rays: FloatArray = f[None, :] + (a * th)[:, None] * r[None, :] + (b * tv)[:, None] * u[None, :]
    return rays


def _footprint_points(camera: CameraConfig, yaw: float, height: float) -> FloatArray:
    """Horizontal offsets (n, 2) of the image border on the ground ``height`` below the camera,
    cut at ``max_detect_agl`` along the optical axis."""
    rays = _border_rays(camera, yaw)
    down = -rays[:, 2]
    with np.errstate(divide="ignore"):
        t_ground = np.where(down > 1e-9, height / np.maximum(down, 1e-9), np.inf)
    t = np.minimum(t_ground, camera.max_detect_agl)
    pts: FloatArray = rays[:, :2] * t[:, None]
    return pts


def reach(camera: CameraConfig, height: float) -> float:
    """Farthest horizontal distance from the drone to a cell imaged on ground ``height`` below."""
    return float(np.max(np.hypot(*_footprint_points(camera, 0.0, height).T)))


def swath_width(camera: CameraConfig, height: float, axis: str) -> float:
    """Width of the strip imaged across rows along ``axis`` when flying ``height`` above ground.

    Nadir: the footprint's side across the row (the yaw is fixed, so it depends on the axis).
    Tilted: the camera looks along the row, so the width across it at the optical axis' ground
    point (or where ``max_detect_agl`` cuts the axis, if nearer).
    """
    if camera.nadir:
        hx, hy = camera.half_extents(height)
        return 2 * (hy if axis == "x" else hx)
    depth = min(height / math.sin(math.radians(camera.pitch_deg)), camera.max_detect_agl)
    return 2 * depth * math.tan(camera.hfov / 2)


def visible_cells(
    pos: tuple[float, float, float] | FloatArray,
    height: FloatArray,
    spec: GridSpec,
    camera: CameraConfig,
    yaw: float = 0.0,
) -> tuple[IntArray, IntArray]:
    """Indices (iy, ix) of surface cells inside the camera image with a clear line of sight."""
    x, y, z = float(pos[0]), float(pos[1]), float(pos[2])
    foot = _footprint_points(camera, yaw, z)
    fx, fy = foot[:, 0], foot[:, 1]
    x0, x1 = x + min(float(np.min(fx)), 0.0), x + max(float(np.max(fx)), 0.0)
    y0, y1 = y + min(float(np.min(fy)), 0.0), y + max(float(np.max(fy)), 0.0)
    ix0 = max(math.floor((x0 - spec.xmin) / spec.res), 0)
    ix1 = min(math.floor((x1 - spec.xmin) / spec.res), spec.nx - 1)
    iy0 = max(math.floor((y0 - spec.ymin) / spec.res), 0)
    iy1 = min(math.floor((y1 - spec.ymin) / spec.res), spec.ny - 1)
    empty = np.zeros(0, dtype=np.int64)
    if ix0 > ix1 or iy0 > iy1:
        return empty, empty
    iy, ix = np.mgrid[iy0 : iy1 + 1, ix0 : ix1 + 1]
    iy, ix = iy.ravel().astype(np.int64), ix.ravel().astype(np.int64)
    cx = spec.xmin + (ix + 0.5) * spec.res
    cy = spec.ymin + (iy + 0.5) * spec.res
    hs = height[iy, ix]
    ok = _in_image(camera, yaw, cx - x, cy - y, hs - z)
    iy, ix, cx, cy, hs = iy[ok], ix[ok], cx[ok], cy[ok], hs[ok]
    if len(iy) == 0:
        return empty, empty
    dist_xy = np.hypot(cx - x, cy - y)
    k = max(math.ceil(float(dist_xy.max()) / (spec.res / 2)), 1)
    f = (np.arange(1, k + 1) / (k + 1))[None, :]
    sx = x + (cx[:, None] - x) * f
    sy = y + (cy[:, None] - y) * f
    sz = z + (hs[:, None] - z) * f
    siy, six = spec.indices(sx, sy)
    siy = np.clip(siy, 0, spec.ny - 1)
    six = np.clip(six, 0, spec.nx - 1)
    own = (siy == iy[:, None]) & (six == ix[:, None])
    blocked = ((height[siy, six] > sz + 1e-3) & ~own).any(axis=1)
    return iy[~blocked], ix[~blocked]


def _in_image(camera: CameraConfig, yaw: float, dx: FloatArray, dy: FloatArray, dz: FloatArray
              ) -> BoolArray:
    """Whether the offsets (from the camera) lie inside the image and the distance limits."""
    f, r, u = camera_axes(camera, yaw)
    depth = dx * f[0] + dy * f[1] + dz * f[2]
    across = dx * r[0] + dy * r[1] + dz * r[2]
    along = dx * u[0] + dy * u[1] + dz * u[2]
    result: BoolArray = (
        (depth >= camera.min_agl)
        & (depth <= camera.max_detect_agl)
        & (np.abs(across) <= depth * math.tan(camera.hfov / 2))
        & (np.abs(along) <= depth * math.tan(camera.vfov / 2))
    )
    return result


def visible_mask(
    pos: tuple[float, float, float] | FloatArray,
    height: FloatArray,
    spec: GridSpec,
    camera: CameraConfig,
    yaw: float = 0.0,
) -> BoolArray:
    mask = np.zeros(spec.shape, dtype=bool)
    iy, ix = visible_cells(pos, height, spec, camera, yaw)
    mask[iy, ix] = True
    return mask


def target_visible(
    pos: tuple[float, float, float] | FloatArray,
    point: tuple[float, float, float],
    shapes: tuple[Shape, ...] | list[Shape],
    camera: CameraConfig,
    yaw: float = 0.0,
) -> bool:
    """Whether the camera at ``pos`` images ``point`` (a target's top centre) in 3D.

    The 2.5D view of :func:`visible_cells` cannot tell a target under a bridge deck from the deck:
    both are in the same cell. Here the point must lie in the image, and the straight line to it
    must not cross any obstacle.
    """
    x, y, z = (float(v) for v in pos)
    px, py, pz = point
    if not _in_image(camera, yaw, np.array([px - x]), np.array([py - y]), np.array([pz - z]))[0]:
        return False
    d = np.array([px - x, py - y, pz - z])
    dist = float(np.linalg.norm(d))
    hit = ray_cast(np.array([x, y, z]), (d / dist)[None, :], list(shapes), dist)[0]
    return bool(hit >= dist - 0.02)
