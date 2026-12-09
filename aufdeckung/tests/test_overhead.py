from __future__ import annotations

import math
from itertools import pairwise

import numpy as np
import pytest

from aufdeckung.config import Config
from aufdeckung.geometry import Box, Cylinder, footprint_mask
from aufdeckung.mapping.grid import GridSpec
from aufdeckung.planning.mission import MissionController
from aufdeckung.planning.overhead import NoLowExitError, build_low_layer

START = (0.0, -18.0)


def pergola(z0: float = 4.0) -> tuple[Box | Cylinder, ...]:
    """A 12 x 8 m roof over the start pad on four posts (as in dense_urban)."""
    roof = Box(0.0, -15.5, 12.0, 8.0, 0.3, z0=z0, kind="canopy", name="pergola_roof")
    posts = tuple(Cylinder(sx * 5.8, -15.5 + sy * 3.8, 0.15, z0, kind="pole", name=f"post_{i}")
                  for i, (sx, sy) in enumerate([(-1, -1), (1, -1), (1, 1), (-1, 1)]))
    return (roof, *posts)


def test_no_low_layer_under_open_sky(spec: GridSpec, cfg: Config) -> None:
    assert build_low_layer(pergola(), (0.0, 5.0), spec, cfg) is None


def test_leaves_below_the_roof_to_the_nearest_open_sky(spec: GridSpec, cfg: Config) -> None:
    shapes = pergola()
    low = build_low_layer(shapes, START, spec, cfg)
    assert low is not None and low.start_roof == "pergola_roof"
    assert low.alt == pytest.approx(4.0 - cfg.flight.vertical_clearance)
    assert low.under_roof(*START, 0.0) and not low.under_roof(*START, 5.0)
    path = low.exit_path(START)
    assert path[0] == START
    ex, ey = path[-1]
    gx, gy = np.array([ex]), np.array([ey])
    # Clear of the roof by the clearance: the climb there is safe.
    assert not footprint_mask(shapes[0], gx, gy, pad=cfg.flight.clearance)[0]
    # The nearest way out: the roof edge is 6 m away (east/west), 6.5 m minus 2.5 net margin south
    # is closed, 8 m north.
    assert math.hypot(ex - START[0], ey - START[1]) < 6.0 + cfg.flight.clearance + 1.0
    for a, b in pairwise(path):
        ok, peak = low.fm.segment_profile(a, b)
        assert ok and peak == pytest.approx(low.alt)


def test_a_roof_too_low_to_fly_under_is_refused(spec: GridSpec, cfg: Config) -> None:
    with pytest.raises(NoLowExitError, match="pergola_roof"):
        build_low_layer(pergola(z0=2.0), START, spec, cfg)


def test_takeoff_and_return_stay_below_the_roof(cfg: Config) -> None:
    ctrl = MissionController(cfg, START, prior=pergola())
    low = ctrl.low
    assert low is not None
    sp = ctrl.update(0.0, np.array([*START, 0.0]))
    assert sp.z <= low.alt + 1e-6
    under = [w for w in ctrl.route if w.kind == "under"]
    assert under and ctrl.route[: len(under)] == under  # the route starts with the low exit
    assert all(w.z == pytest.approx(low.alt) for w in under)
    assert not low.under_roof(under[-1].x, under[-1].y, low.alt)  # it ends in open sky
    ctrl._start_return(100.0, (10.0, 5.0, 8.0))
    assert ctrl.route[-1].kind == "land" and ctrl.route[-1].xyz == (*START, 0.0)
    tail = ctrl.route[-1 - len(under):-1]
    assert all(w.kind == "under" and w.z == pytest.approx(low.alt) for w in tail)
    before = ctrl.route[-2 - len(under)]
    assert (before.x, before.y) == pytest.approx((tail[0].x, tail[0].y))  # down in open sky
