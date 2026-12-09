from __future__ import annotations

import math

import numpy as np
import pytest

from aufdeckung.config import Config, LidarConfig
from aufdeckung.geometry import Box
from aufdeckung.mapping.grid import GridSpec, rasterize
from aufdeckung.sensors.camera import reach, swath_width, target_visible, visible_cells, visible_mask
from aufdeckung.sensors.lidar import LidarSensor


def test_open_field_footprint(cfg: Config, spec: GridSpec) -> None:
    h = np.zeros(spec.shape)
    mask = visible_mask((0.0, 0.0, 8.0), h, spec, cfg.camera)
    hx, hy = cfg.camera.half_extents(8.0)
    expected = (2 * hx) * (2 * hy) / spec.res**2
    assert mask.sum() == pytest.approx(expected, rel=0.1)


def test_wall_occludes_cells_behind(cfg: Config, spec: GridSpec) -> None:
    h = rasterize([Box(2.0, 0.0, 0.5, 10.0, 7.0)], spec)
    mask = visible_mask((0.0, 0.0, 8.0), h, spec, cfg.camera)
    assert mask[spec.index(1.0, 0.0)]
    assert not mask[spec.index(4.0, 0.0)], "ground right behind a 7 m wall is hidden"
    assert mask[spec.index(-4.0, 0.0)]


def test_roof_is_imaged(cfg: Config, spec: GridSpec) -> None:
    h = rasterize([Box(0.0, 0.0, 4.0, 4.0, 4.0)], spec)
    mask = visible_mask((0.0, 0.0, 8.0), h, spec, cfg.camera)
    assert mask[spec.index(0.5, 0.5)]
    assert mask.sum() < visible_mask((0.0, 0.0, 8.0), np.zeros(spec.shape), spec, cfg.camera).sum()


def test_too_close_or_too_high(cfg: Config, spec: GridSpec) -> None:
    h = np.zeros(spec.shape)
    assert len(visible_cells((0.0, 0.0, 0.5), h, spec, cfg.camera)[0]) == 0
    assert len(visible_cells((0.0, 0.0, 12.0), h, spec, cfg.camera)[0]) == 0
    assert len(visible_cells((300.0, 0.0, 8.0), h, spec, cfg.camera)[0]) == 0


def test_lidar_sees_wall_and_ground(cfg: Config) -> None:
    sensor = LidarSensor(LidarConfig(noise_std=0.0))
    wall = Box(10.0, 0.0, 1.0, 20.0, 12.0)
    pts, top = sensor.scan(np.array([0.0, 0.0, 5.0]), [wall])
    assert len(pts) > 0
    ahead = pts[np.abs(pts[:, 1]) < 1.0]
    assert ahead[:, 0].max() == pytest.approx(9.5, abs=1e-6)
    ground = pts[np.abs(pts[:, 2]) < 1e-6]
    assert len(ground) > 0
    assert top.any()
    assert (pts[top][:, 2] > 5.0).all(), "top beam points up (+10 deg)"


def test_lidar_noise_and_range(cfg: Config) -> None:
    sensor = LidarSensor(LidarConfig(noise_std=0.05, max_range=6.0))
    pts, _ = sensor.scan(np.array([0.0, 0.0, 5.0]), [], np.random.default_rng(0))
    r = np.linalg.norm(pts - np.array([0.0, 0.0, 5.0]), axis=1)
    assert r.max() <= 6.0 + 0.3
    assert math.isclose(np.abs(pts[:, 2]).max(), 0.0, abs_tol=0.3)


def test_target_under_a_deck_is_hidden_from_above_but_seen_from_the_side(cfg: Config) -> None:
    from aufdeckung.sensors.camera import target_visible

    deck = [Box(0.0, 0.0, 2.6, 10.0, 0.4, z0=4.0, kind="bridge")]
    top = (0.0, 0.0, 0.3)
    assert not target_visible((0.0, 0.0, 8.0), top, deck, cfg.camera)
    assert target_visible((4.0, 0.0, 8.0), top, deck, cfg.camera), "looking in under the deck edge"
    assert not target_visible((9.0, 0.0, 8.0), top, deck, cfg.camera), "outside the footprint"
    assert target_visible((0.0, 0.0, 8.0), (0.0, 0.0, 4.7), deck, cfg.camera), "a target on the deck"


def _cell_xy(spec: GridSpec, cells: tuple[np.ndarray, np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    iy, ix = cells
    return spec.xmin + (ix + 0.5) * spec.res, spec.ymin + (iy + 0.5) * spec.res


@pytest.mark.parametrize("yaw", [0.0, math.pi / 2, math.pi, -math.pi / 2])
def test_tilted_camera_images_a_strip_ahead_along_the_heading(tilted_cfg: Config, yaw: float) -> None:
    spec = GridSpec.for_arena(tilted_cfg.arena, 0.25)
    cam = tilted_cfg.camera
    x, y = _cell_xy(spec, visible_cells((0.0, 0.0, 5.0), np.zeros(spec.shape), spec, cam, yaw))
    ahead = x * math.cos(yaw) + y * math.sin(yaw)
    side = -x * math.sin(yaw) + y * math.cos(yaw)
    p, v = math.radians(cam.pitch_deg), cam.vfov / 2
    near, far = 5.0 / math.tan(p + v), 5.0 / math.tan(p - v)  # image's lower and upper edge
    assert near - 0.2 <= ahead.min() <= near + 0.3
    assert ahead.max() <= far + 0.2, "nothing beyond the upper image edge"
    assert np.abs(side).max() <= cam.max_detect_agl * math.tan(cam.hfov / 2) + 0.2
    assert len(x) > 500


def test_tilted_camera_swath_and_reach(tilted_cfg: Config) -> None:
    cam = tilted_cfg.camera
    depth = 5.0 / math.sin(math.radians(cam.pitch_deg))
    assert swath_width(cam, 5.0, "x") == pytest.approx(2 * depth * math.tan(cam.hfov / 2))
    assert swath_width(cam, 5.0, "x") == swath_width(cam, 5.0, "y"), "the camera turns with the rows"
    spec = GridSpec.for_arena(tilted_cfg.arena, 0.25)
    x, y = _cell_xy(spec, visible_cells((0.0, 0.0, 5.0), np.zeros(spec.shape), spec, cam, 0.7))
    assert np.hypot(x, y).max() <= reach(cam, 5.0) + 0.2


def test_tilted_camera_sees_targets_ahead_only(tilted_cfg: Config) -> None:
    cam = tilted_cfg.camera
    top = (5.0, 0.0, 0.3)
    assert target_visible((0.0, 0.0, 5.0), top, [], cam, 0.0)
    assert not target_visible((0.0, 0.0, 5.0), top, [], cam, math.pi), "behind the drone"
    assert not target_visible((5.0, 0.0, 5.0), top, [], cam, 0.0), "straight below is outside the image"


def test_nadir_footprint_is_unchanged_by_the_generalisation(cfg: Config, spec: GridSpec) -> None:
    x, y = _cell_xy(spec, visible_cells((0.0, 0.0, 8.0), np.zeros(spec.shape), spec, cfg.camera))
    hx, hy = cfg.camera.half_extents(8.0)
    assert np.abs(x).max() <= hx and np.abs(y).max() <= hy
    assert np.abs(x).max() > hx - spec.res and np.abs(y).max() > hy - spec.res
