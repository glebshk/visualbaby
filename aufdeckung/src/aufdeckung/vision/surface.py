"""What a ray from the camera can stop on: the ground, roofs, and decks it may pass under.

A doll on a roof is metres away from where a flat-ground cut puts it (2 m roof, 45 deg view: about
2 m too far). ``Surface.top(x, y, z)`` is the highest solid top at (x, y) that a point at height z
is on or above: grounded shapes (buildings, containers) count at every height, raised ones
(a pergola roof, a bridge deck, a tree crown) only from their underside up, so a ray under a
bridge goes on to the ground beneath it.

In the simulation the shapes are the arena's (``from_shapes``). On the real drone the surface
would be the LiDAR drone's 2.5D height map (``from_heights``), which has no undersides.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from aufdeckung.geometry import BoolArray, FloatArray, Shape, footprint_mask
from aufdeckung.mapping.grid import GridSpec


@dataclass
class Surface:
    spec: GridSpec
    ground: FloatArray  # top of the grounded shapes per cell (0 = ground)
    raised: list[tuple[float, float, BoolArray]] = field(default_factory=list)  # (underside, top, cells)

    @classmethod
    def from_shapes(cls, shapes: tuple[Shape, ...] | list[Shape], spec: GridSpec) -> Surface:
        gx, gy = spec.centers()
        ground: FloatArray = np.zeros(spec.shape)
        raised = []
        for s in shapes:
            mask = footprint_mask(s, gx, gy, pad=spec.res / 2)
            if s.z0 > 0.0:
                raised.append((s.z0, s.top, mask))
            else:
                ground = np.where(mask, np.maximum(ground, s.top), ground)
        return cls(spec, ground, raised)

    @classmethod
    def from_heights(cls, heights: FloatArray, spec: GridSpec) -> Surface:
        return cls(spec, np.asarray(heights, dtype=float))

    def top(self, x: FloatArray, y: FloatArray, z: FloatArray) -> FloatArray:
        """Surface height below each point (x, y, z); 0 outside the grid."""
        iy, ix = self.spec.indices(np.asarray(x), np.asarray(y))
        ok = self.spec.valid(iy, ix)
        iy, ix = np.where(ok, iy, 0), np.where(ok, ix, 0)
        h: FloatArray = np.where(ok, self.ground[iy, ix], 0.0)
        for under, top, mask in self.raised:
            h = np.where(ok & mask[iy, ix] & (np.asarray(z) >= under), np.maximum(h, top), h)
        return h
