"""Seeded random arena layouts.

The real layout is only known on competition day, so the planner is validated
across many random layouts drawn from these presets. Every layout is fully
reproducible from ``(preset, seed)``.
"""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np

from aufdeckung.config import ArenaConfig
from aufdeckung.geometry import Box, Cylinder, Shape, footprint_mask, inside_with_margin, regular_polygon
from aufdeckung.scenario.model import START_CLEAR_RADIUS, RainZone, Scenario, Target

GROUNDS = ("grass", "asphalt", "gravel", "sand")


@dataclass
class _Layout:
    arena: ArenaConfig
    rng: np.random.Generator
    start: tuple[float, float]
    shapes: list[Shape] = field(default_factory=list)
    discs: list[tuple[float, float, float]] = field(default_factory=list)
    counter: dict[str, int] = field(default_factory=dict)
    # Designed hiding places for targets (x, y, z, what): under a deck, on a roof, in an alley ...
    spots: list[tuple[float, float, float, str]] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.poly = regular_polygon(self.arena.diameter, self.arena.n_sides)
        self.inradius = self.arena.diameter / 2 * math.cos(math.pi / self.arena.n_sides)

    def label(self, kind: str) -> str:
        self.counter[kind] = self.counter.get(kind, 0) + 1
        return f"{kind}_{self.counter[kind]}"

    def free(self, x: float, y: float, r: float, gap: float, wall_gap: float = 0.3) -> bool:
        if not inside_with_margin(np.array([x]), np.array([y]), self.poly, r + wall_gap)[0]:
            return False
        if math.hypot(x - self.start[0], y - self.start[1]) < r + START_CLEAR_RADIUS + 0.5:
            return False
        return all(math.hypot(x - ox, y - oy) >= r + orad + gap for ox, oy, orad in self.discs)

    def random_point(self, r: float, radius_max: float | None = None) -> tuple[float, float]:
        rmax = (radius_max if radius_max is not None else self.inradius) - r
        rho = math.sqrt(self.rng.uniform(0, 1)) * max(rmax, 0.0)
        phi = self.rng.uniform(0, 2 * math.pi)
        return rho * math.cos(phi), rho * math.sin(phi)

    def place(
        self,
        make: Callable[[float, float], list[Shape]],
        radius: float,
        gap: float,
        tries: int = 60,
        point: Callable[[], tuple[float, float]] | None = None,
    ) -> bool:
        for _ in range(tries):
            x, y = point() if point else self.random_point(radius)
            if self.free(x, y, radius, gap):
                self.shapes.extend(make(x, y))
                self.discs.append((x, y, radius))
                return True
        return False

    # ----------------------------------------------------------------- catalogue

    def building(self, w: float, d: float, h: float, gap: float = 3.0,
                 yaw: float | None = None, point: Callable[[], tuple[float, float]] | None = None,
                 ) -> bool:
        yaw = self.rng.uniform(0, math.pi) if yaw is None else yaw
        h = min(h, self.arena.height)
        name = self.label("building" if h < self.arena.height else "tower")

        def make(x: float, y: float) -> list[Shape]:
            return [Box(x, y, w, d, h, yaw=yaw, kind="building", name=name)]

        return self.place(make, 0.5 * math.hypot(w, d), gap, point=point)

    def vehicle(self, gap: float = 1.0, point: Callable[[], tuple[float, float]] | None = None,
                yaw: float | None = None) -> bool:
        kind, (w, d, h) = [("car", (4.3, 1.8, 1.5)), ("van", (5.2, 2.0, 2.3)),
                           ("truck", (7.5, 2.5, 3.3))][int(self.rng.choice(3, p=[0.65, 0.25, 0.1]))]
        yaw = self.rng.uniform(0, math.pi) if yaw is None else yaw
        name = self.label(kind)
        return self.place(lambda x, y: [Box(x, y, w, d, h, yaw=yaw, kind="vehicle", name=name)],
                          0.5 * math.hypot(w, d), gap, point=point)

    def tree(self, gap: float = 1.0, point: Callable[[], tuple[float, float]] | None = None) -> bool:
        trunk_h = self.rng.uniform(1.8, 3.0)
        crown_r = self.rng.uniform(1.0, 2.2)
        crown_h = self.rng.uniform(2.0, 4.5)
        name = self.label("tree")

        def make(x: float, y: float) -> list[Shape]:
            return [Cylinder(x, y, self.rng.uniform(0.12, 0.25), trunk_h, kind="tree", name=name + "_trunk"),
                    Cylinder(x, y, crown_r, crown_h, z0=trunk_h, kind="tree", name=name + "_crown")]

        return self.place(make, crown_r, gap, point=point)

    def pole(self, gap: float = 0.8, point: Callable[[], tuple[float, float]] | None = None) -> bool:
        kind, r, h = [("lamp", 0.1, self.rng.uniform(4.0, 6.0)),
                      ("sign", 0.05, self.rng.uniform(2.2, 3.0))][int(self.rng.integers(2))]
        name = self.label(kind)
        return self.place(lambda x, y: [Cylinder(x, y, r, h, kind="pole", name=name)], 0.3, gap,
                          point=point)

    def street_furniture(self, gap: float = 0.8) -> bool:
        kind, (w, d, h) = [("bench", (1.8, 0.6, 0.9)), ("bin", (0.6, 0.6, 1.1)),
                           ("bus_stop", (4.0, 1.5, 2.6)), ("container", (6.0, 2.4, 2.6)),
                           ("fence", (float(self.rng.uniform(4, 9)), 0.15, float(self.rng.uniform(1, 2)))),
                           ("hedge", (float(self.rng.uniform(2, 6)), 0.8, 1.2))][int(self.rng.integers(6))]
        yaw = self.rng.uniform(0, math.pi)
        name = self.label(kind)
        return self.place(lambda x, y: [Box(x, y, w, d, h, yaw=yaw, kind="furniture", name=name)],
                          0.5 * math.hypot(w, d), gap)

    def feature(self, x: float = 0.0, y: float = 0.0) -> bool:
        """Central eye-catcher (e.g. the waterfall in Abb. 3)."""
        w, d, h = self.rng.uniform(2.5, 4.0), self.rng.uniform(0.8, 1.5), self.rng.uniform(5.0, 9.0)
        name = self.label("feature")
        return self.place(lambda px, py: [Box(px, py, w, d, h, yaw=self.rng.uniform(0, math.pi),
                                              kind="feature", name=name)],
                          0.5 * math.hypot(w, d), 2.0, tries=5, point=lambda: (x, y))


# --------------------------------------------------------------------------- presets


def _fixed(p: tuple[float, float]) -> Callable[[], tuple[float, float]]:
    """Placement callback that always proposes the same point."""
    return lambda: p


def _height(rng: np.random.Generator, arena: ArenaConfig, p_tall: float) -> float:
    if rng.uniform() < p_tall:
        return float(rng.choice([rng.uniform(9.0, 12.0), arena.height]))
    return float(rng.uniform(3.0, 8.5))


def _sparse(lay: _Layout) -> None:
    rng = lay.rng
    for _ in range(int(rng.integers(2, 5))):
        lay.building(rng.uniform(4, 8), rng.uniform(4, 8), rng.uniform(3, 7), gap=4.0)
    for _ in range(int(rng.integers(4, 9))):
        lay.tree()
    for _ in range(int(rng.integers(2, 5))):
        lay.vehicle()
    for _ in range(int(rng.integers(2, 6))):
        lay.pole()


def _urban_ring(lay: _Layout) -> None:
    rng = lay.rng
    n = int(rng.integers(6, 10))
    offset = rng.uniform(0, 2 * math.pi)
    for i in range(n):
        phi = offset + 2 * math.pi * i / n + rng.uniform(-0.15, 0.15)
        rho = rng.uniform(13.0, 16.5)
        lay.building(rng.uniform(4, 7), rng.uniform(4, 7), _height(rng, lay.arena, 0.45), gap=2.5,
                     yaw=phi, point=_fixed((rho * math.cos(phi), rho * math.sin(phi))))
    lay.feature(rng.uniform(-2, 2), rng.uniform(-2, 2))
    for _ in range(int(rng.integers(4, 8))):
        lay.tree(point=lambda: lay.random_point(1.5, 11.0))
    for _ in range(int(rng.integers(2, 5))):
        lay.vehicle(point=lambda: lay.random_point(2.5, 11.0))
    for _ in range(int(rng.integers(2, 5))):
        lay.street_furniture()


def _dense_urban(lay: _Layout) -> None:
    rng = lay.rng
    for _ in range(int(rng.integers(10, 17))):
        lay.building(rng.uniform(3.5, 8), rng.uniform(3.5, 8), _height(rng, lay.arena, 0.35),
                     gap=float(rng.uniform(2.5, 5.0)))
    for _ in range(int(rng.integers(3, 7))):
        lay.vehicle()
    for _ in range(int(rng.integers(3, 7))):
        lay.pole()
    for _ in range(int(rng.integers(1, 4))):
        lay.tree()
    _start_pergola(lay)  # last, so that the other obstacles keep their seeds' positions


def _start_pergola(lay: _Layout) -> None:
    """A pergola roof over the start pad: 12 x 8 m, underside at 4.0 m, on four posts.

    The drone takes off under it. Climbing straight to cruise altitude would hit the roof; it has
    to leave low (below 4.0 m minus the vertical clearance) to where the sky is open, 7.5 m to
    the east or west or 8 m to the north (the net closes the south side). Obstacles the random
    layout put where the pergola stands are removed.
    """
    sx, sy = lay.start
    w, d, z0 = 12.0, 8.0, 4.0
    cx, cy = sx, sy + 2.5  # the start 1.5 m inside the south edge
    gx, gy = np.meshgrid(np.arange(cx - w / 2, cx + w / 2 + 1e-9, 0.2),
                         np.arange(cy - d / 2, cy + d / 2 + 1e-9, 0.2))
    hit = {s.name for s in lay.shapes if footprint_mask(s, gx, gy, pad=0.2).any()}
    trees = {n.rsplit("_", 1)[0] for n in hit if n.startswith("tree_")}  # trunk and crown go together
    lay.shapes[:] = [s for s in lay.shapes if s.name not in hit and s.name.rsplit("_", 1)[0] not in trees]
    lay.shapes.append(Box(cx, cy, w, d, 0.3, z0=z0, kind="canopy", name="pergola_roof"))
    for i, (px, py) in enumerate([(cx + dx * (w / 2 - 0.2), cy + dy * (d / 2 - 0.2))
                                  for dx in (-1, 1) for dy in (-1, 1)]):
        lay.shapes.append(Cylinder(px, py, 0.15, z0, kind="pole", name=f"pergola_post_{i + 1}"))


def _center_tower(lay: _Layout) -> None:
    rng = lay.rng
    size = rng.uniform(7, 12)
    lay.building(size, size * rng.uniform(0.7, 1.3), lay.arena.height, gap=3.0,
                 point=lambda: (rng.uniform(-2, 2), rng.uniform(-2, 2)))
    _sparse(lay)


def _street(lay: _Layout) -> None:
    rng = lay.rng
    yaw = rng.uniform(0, math.pi / 2)
    c, s = math.cos(yaw), math.sin(yaw)
    half_street = rng.uniform(3.0, 4.5)

    def rot(u: float, v: float) -> tuple[float, float]:
        return c * u - s * v, s * u + c * v

    for qu in (-1, 1):
        for qv in (-1, 1):
            for _ in range(int(rng.integers(1, 3))):
                w, d = rng.uniform(4, 8), rng.uniform(4, 8)
                u = qu * (half_street + 1.0 + w / 2 + rng.uniform(0, 8))
                v = qv * (half_street + 1.0 + d / 2 + rng.uniform(0, 8))
                lay.building(w, d, _height(rng, lay.arena, 0.3), gap=2.5, yaw=yaw,
                             point=_fixed(rot(u, v)))
    for _ in range(int(rng.integers(3, 8))):
        along = rng.uniform(-18, 18)
        side = rng.choice([-1.0, 1.0]) * (half_street - 1.2)
        horizontal = bool(rng.integers(2))
        u, v = (along, side) if horizontal else (side, along)
        lay.vehicle(point=_fixed(rot(u, v)), yaw=yaw if horizontal else yaw + math.pi / 2)
    for _ in range(int(rng.integers(4, 9))):
        along = rng.uniform(-18, 18)
        side = rng.choice([-1.0, 1.0]) * (half_street + 0.5)
        u, v = (along, side) if rng.integers(2) else (side, along)
        if rng.uniform() < 0.5:
            lay.pole(point=_fixed(rot(u, v)))
        else:
            lay.tree(point=_fixed(rot(u, v)))


def _mixed(lay: _Layout) -> None:
    rng = lay.rng
    for _ in range(int(rng.integers(4, 11))):
        lay.building(rng.uniform(3.5, 9), rng.uniform(3.5, 9), _height(rng, lay.arena, 0.3),
                     gap=float(rng.uniform(2.5, 6.0)))
    for _ in range(int(rng.integers(2, 7))):
        lay.tree()
    for _ in range(int(rng.integers(1, 6))):
        lay.vehicle()
    for _ in range(int(rng.integers(1, 6))):
        lay.pole()
    for _ in range(int(rng.integers(0, 4))):
        lay.street_furniture()


def _structures(lay: _Layout) -> None:
    """A designed arena (fixed geometry) of things a 2.5D map and a nadir camera get wrong.

    Overhangs and decks with targets under them, a ceiling slab hanging into the flight band, a
    beam across the cruise altitude, thin scaffold tubes and an overhead wire, a narrow alley
    between ceiling-high towers, and an open plaza at the start (little structure for Point-LIO
    at lift-off). The seed only picks which hiding places get targets, the clutter and the rain.
    North is +y; the start pad is at (0, -18).
    """
    add = lay.shapes.append

    def block(x: float, y: float, r: float) -> None:  # keep random placements (clutter) away
        lay.discs.append((x, y, r))

    def box(name: str, kind: str, x: float, y: float, sx: float, sy: float, h: float,
            z0: float = 0.0, yaw: float = 0.0) -> None:
        add(Box(x, y, sx, sy, h, yaw=yaw, z0=z0, kind=kind, name=name))

    def cyl(name: str, kind: str, x: float, y: float, r: float, h: float, z0: float = 0.0) -> None:
        add(Cylinder(x, y, r, h, z0=z0, kind=kind, name=name))

    # Gate north of the plaza: pillars and a lintel at 5-6 m.
    for i, x in enumerate((-2.5, 2.5)):
        box(f"gate_pillar_{i + 1}", "building", x, -9.0, 1.0, 1.0, 6.0)
    box("gate_lintel", "building", 0.0, -9.0, 6.0, 1.0, 1.0, z0=5.0)
    block(0.0, -9.0, 3.5)
    lay.spots.append((0.0, -9.0, 0.0, "under the gate lintel"))

    # Footbridge along y at x = -13: deck 4.0-4.4 m on piers, railings, abutments at both ends.
    bx, y0, y1, w = -13.0, -8.0, 4.0, 2.6
    box("bridge_deck", "bridge", bx, (y0 + y1) / 2, w, y1 - y0, 0.4, z0=4.0)
    for side in (-1, 1):
        box(f"bridge_railing_{'we'[side > 0]}", "bridge", bx + side * (w / 2 - 0.03), (y0 + y1) / 2,
            0.05, y1 - y0, 1.0, z0=4.4)
        for j, y in enumerate((-4.5, 0.5)):
            cyl(f"bridge_pier_{'we'[side > 0]}{j + 1}", "bridge", bx + side * 0.9, y, 0.25, 4.0)
    for j, y in enumerate((y0 - 0.25, y1 + 0.25)):
        box(f"bridge_abutment_{j + 1}", "bridge", bx, y, w, 0.5, 4.4)
    for j, y in enumerate((-6.5, -2.0, 2.5)):
        box(f"crate_bridge_{j + 1}", "clutter", bx + 0.4 * (-1) ** j, y, 0.6, 0.6, 0.5)
    block(bx, (y0 + y1) / 2, 7.0)
    lay.spots += [(bx - 0.3, -4.0, 0.0, "under the bridge deck"), (bx + 0.3, 2.0, 4.4, "on the bridge deck")]

    # Market hall: a 10 x 7 m roof at 6.0-6.3 m on six slim columns, stalls under it.
    hx, hy = 0.0, 2.0
    box("hall_roof", "canopy", hx, hy, 10.0, 7.0, 0.3, z0=6.0)
    for i, x in enumerate((-4.6, 0.0, 4.6)):
        for j, dy in enumerate((-3.1, 3.1)):
            cyl(f"hall_column_{i + 1}{j + 1}", "pole", hx + x, hy + dy, 0.15, 6.0)
        box(f"hall_stall_{i + 1}", "furniture", hx + x * 0.75, hy - 0.3, 2.0, 1.0, 1.1)
    block(hx, hy, 6.2)
    lay.spots += [(hx - 2.5, hy + 1.6, 0.0, "under the hall roof, middle"),
                  (hx + 3.8, hy - 2.4, 0.0, "under the hall roof, edge")]

    # Building with scaffolding on its south face: tubes 5 cm thick, ledgers and boards every 2 m.
    box("scaffold_building", "building", -11.0, 12.0, 8.0, 6.0, 9.0)
    for i, x in enumerate((-15.0, -13.0, -11.0, -9.0, -7.0)):
        for j, y in enumerate((7.85, 8.95)):
            cyl(f"scaffold_standard_{i + 1}{j + 1}", "scaffold", x, y, 0.025, 9.0)
    for k, z in enumerate((2.0, 4.0, 6.0, 8.0)):
        for j, y in enumerate((7.85, 8.95)):
            box(f"scaffold_ledger_{k + 1}{j + 1}", "scaffold", -11.0, y, 8.0, 0.05, 0.05, z0=z)
        box(f"scaffold_board_{k + 1}", "scaffold", -11.0, 8.4, 8.0, 0.6, 0.05, z0=z + 0.05)
    block(-11.0, 11.0, 6.5)
    lay.spots.append((-11.0, 8.4, 2.1, "on the lowest scaffold board"))

    # Ceiling slab hanging into the flight band: 9 x 5 m at 9.3-9.7 m on four wires from the roof.
    sx_, sy_ = -1.0, 11.5
    box("hanging_slab", "canopy", sx_, sy_, 9.0, 5.0, 0.4, z0=9.3)
    for i, (dx, dy) in enumerate(((-4.3, -2.3), (4.3, -2.3), (-4.3, 2.3), (4.3, 2.3))):
        cyl(f"slab_wire_{i + 1}", "cable", sx_ + dx, sy_ + dy, 0.01, lay.arena.height - 9.7, z0=9.7)
    box("block_8m", "building", 7.0, 12.0, 5.0, 5.0, 8.4)  # flown over at 9.9 m, next to the slab
    block(sx_, sy_, 5.5)
    block(7.0, 12.0, 4.0)
    lay.spots.append((sx_ + 1.5, sy_ - 0.5, 0.0, "under the hanging slab"))

    # Long blank wall and a colonnade in front of it at the north edge: little structure along x,
    # and the same pattern every 2 m (where is the drone along the row?).
    box("blank_wall", "building", 0.0, 18.6, 14.0, 0.3, 6.0)
    for i, x in enumerate((-6.0, -4.0, -2.0, 0.0, 2.0, 4.0, 6.0)):
        cyl(f"colonnade_{i + 1}", "pole", x, 16.6, 0.3, 7.0)
    block(0.0, 17.5, 7.5)
    lay.spots.append((1.0, 17.6, 0.0, "between the colonnade and the wall"))

    # Two ceiling-high towers joined by a closed skybridge at 5.0-7.5 m, a third block south of them
    # leaving a 3 m alley.
    box("tower_north", "building", 15.0, 9.0, 5.0, 5.0, lay.arena.height)
    box("tower_south", "building", 15.0, -1.0, 5.0, 5.0, lay.arena.height)
    box("skybridge", "bridge", 15.0, 4.0, 2.5, 5.0, 2.5, z0=5.0)
    box("alley_block", "building", 15.0, -8.0, 5.0, 4.0, 11.0)
    for x, y, r in ((15.0, 9.0, 4.0), (15.0, -1.0, 4.0), (15.0, 4.0, 3.0), (15.0, -8.0, 3.5)):
        block(x, y, r)
    lay.spots += [(15.0, 4.6, 0.0, "under the skybridge"), (15.4, -4.75, 0.0, "in the 3 m alley")]

    # Sign gantry: a beam across the cruise altitude (7.0-7.8 m) on two posts.
    for i, y in enumerate((-10.5, -3.0)):
        cyl(f"gantry_post_{i + 1}", "pole", 7.5, y, 0.2, 7.8)
    box("gantry_beam", "pole", 7.5, -6.75, 0.6, 8.0, 0.8, z0=7.0)
    block(7.5, -6.75, 4.5)

    # Stacked containers, the upper one shifted 2.5 m: an overhang.
    box("container_low", "furniture", 9.0, -13.5, 6.06, 2.44, 2.59)
    box("container_high", "furniture", 11.5, -13.5, 6.06, 2.44, 2.59, z0=2.59)
    block(10.2, -13.5, 4.5)
    lay.spots += [(13.4, -13.5, 0.0, "under the container overhang"),
                  (10.5, -13.5, 5.18, "on top of the upper container")]

    # Carport with a car under it.
    cx, cy = -9.0, -15.0
    for i, (dx, dy) in enumerate(((-2.7, -1.6), (2.7, -1.6), (-2.7, 1.6), (2.7, 1.6))):
        cyl(f"carport_post_{i + 1}", "pole", cx + dx, cy + dy, 0.08, 2.4)
    box("carport_roof", "canopy", cx, cy, 6.0, 3.6, 0.15, z0=2.4)
    box("carport_car", "vehicle", cx - 0.6, cy - 0.5, 4.3, 1.8, 1.5)
    block(cx, cy, 3.8)
    lay.spots.append((cx + 1.9, cy + 0.9, 0.0, "under the carport roof"))

    # Trees with a target under a crown, and an overhead wire at 7 m along the west side.
    for i, (x, y) in enumerate(((-6.0, -3.5), (5.5, -12.5), (-17.0, 11.5))):
        lay.tree(point=_fixed((x, y)))
        if i == 0:
            lay.spots.append((x + 0.7, y, 0.0, "under a tree crown"))
    for i, y in enumerate((-9.0, 7.0)):
        cyl(f"wire_pole_{i + 1}", "pole", -17.8, y, 0.12, 7.3)
    box("overhead_wire", "cable", -17.8, -1.0, 0.03, 16.0, 0.03, z0=7.0)
    block(-17.8, -1.0, 1.0)

    # Random clutter: crates and pallets that a detector may confuse with targets.
    def crate(w: float, d: float, h: float, yaw: float, name: str) -> Callable[[float, float], list[Shape]]:
        return lambda x, y: [Box(x, y, w, d, h, yaw=yaw, kind="clutter", name=name)]

    for _ in range(int(lay.rng.integers(6, 12))):
        w, d, h = [(0.6, 0.6, 0.5), (1.2, 0.8, 0.15), (0.8, 0.8, 0.8)][int(lay.rng.integers(3))]
        name = lay.label("crate")
        lay.place(crate(w, d, h, float(lay.rng.uniform(0, math.pi)), name), 0.8, 0.8)


PRESETS: dict[str, Callable[[_Layout], None]] = {
    "sparse": _sparse,
    "urban_ring": _urban_ring,
    "dense_urban": _dense_urban,
    "center_tower": _center_tower,
    "street": _street,
    "mixed": _mixed,
    "structures": _structures,
}
# Seeds draw from a stream keyed on this order. Append new presets at the end: a new name sorted in
# among the others would change every layout of the presets after it.
_SEED_ORDER = ("center_tower", "dense_urban", "mixed", "sparse", "street", "urban_ring", "structures")


def _targets(lay: _Layout, n: int) -> list[Target]:
    rng = lay.rng
    targets: list[Target] = []
    classes = ["special"] + [str(rng.choice(["class1", "class2"], p=[0.4, 0.6])) for _ in range(n - 1)]
    if lay.spots:
        # About half the targets (the special box among them) at designed hiding places.
        k = min(len(lay.spots), max(n // 2, 1))
        for i, j in enumerate(rng.choice(len(lay.spots), size=k, replace=False)):
            x, y, z, _ = lay.spots[int(j)]
            size = 0.6 if classes[i] == "special" else float(rng.uniform(0.3, 0.6))
            targets.append(Target(x, y, cls=classes[i], name=f"{classes[i]}_{i}", size=_r(size, 2), z=z))
        classes = classes[k:]
    for i, cls in enumerate(classes, len(targets)):
        for _ in range(200):
            x, y = lay.random_point(0.5)
            if not inside_with_margin(np.array([x]), np.array([y]), lay.poly, 1.0)[0]:
                continue
            if any(_covers(sh, x, y, 0.4) for sh in lay.shapes):
                continue
            if any(math.hypot(x - t.x, y - t.y) < 2.5 for t in targets):
                continue
            if math.hypot(x - lay.start[0], y - lay.start[1]) < START_CLEAR_RADIUS:
                continue
            size = 0.6 if cls == "special" else float(rng.uniform(0.3, 0.8))
            targets.append(Target(_r(x, 2), _r(y, 2), cls=cls, name=f"{cls}_{i}", size=_r(size, 2)))
            break
    return targets


def _covers(shape: Shape, x: float, y: float, pad: float) -> bool:
    from aufdeckung.geometry import footprint_mask

    return bool(footprint_mask(shape, np.array([x]), np.array([y]), pad=pad)[0])


def _rain(lay: _Layout, n: int) -> list[RainZone]:
    rng = lay.rng
    zones: list[RainZone] = []
    for _ in range(n):
        for _ in range(100):
            r = float(rng.uniform(2.0, 4.0))
            x, y = lay.random_point(r)
            if math.hypot(x - lay.start[0], y - lay.start[1]) < r + START_CLEAR_RADIUS + 1.0:
                continue
            t_on = float(rng.uniform(20.0, 300.0))
            zones.append(RainZone(_r(x, 2), _r(y, 2), _r(r, 2), _r(t_on, 1),
                                  _r(t_on + float(rng.uniform(60.0, 150.0)), 1)))
            break
    return zones


START_FROM_NET_M = 4.0


def generate(
    preset: str,
    seed: int,
    arena: ArenaConfig | None = None,
    n_targets: tuple[int, int] = (6, 14),
    rain: bool = True,
) -> Scenario:
    """Generate a valid random scenario for ``preset`` and ``seed``."""
    if preset not in PRESETS:
        raise KeyError(f"unknown preset {preset!r}; choose from {sorted(PRESETS)}")
    arena = arena or ArenaConfig()
    rng = np.random.default_rng([seed, _SEED_ORDER.index(preset)])
    # The start pad sits START_FROM_NET_M inside the net, independent of the no-fly band, so that a
    # changed net_margin does not move it and every seed keeps producing the same arena.
    start = (0.0, -float(arena.diameter / 2 * math.cos(math.pi / arena.n_sides) - START_FROM_NET_M))
    lay = _Layout(arena=arena, rng=rng, start=start)
    PRESETS[preset](lay)
    targets = _targets(lay, int(rng.integers(n_targets[0], n_targets[1] + 1)))
    zones = _rain(lay, int(rng.integers(0, 3))) if rain else []
    shapes = tuple(_round_shape(s) for s in lay.shapes)
    scenario = Scenario(
        name=f"{preset}_{seed}",
        obstacles=shapes,
        targets=tuple(targets),
        rain_zones=tuple(zones),
        start=start,
        preset=preset,
        seed=seed,
        ground=str(rng.choice(GROUNDS)),
    )
    scenario.validate(arena)
    return scenario


def _r(v: float, nd: int = 3) -> float:
    return round(float(v), nd)


def _round_shape(s: Shape) -> Shape:
    """Plain python floats, rounded, so scenarios serialise cleanly and compare exactly."""
    if isinstance(s, Box):
        return Box(_r(s.x), _r(s.y), _r(s.sx), _r(s.sy), _r(s.height), yaw=_r(s.yaw, 4), z0=_r(s.z0),
                   kind=s.kind, name=s.name)
    return Cylinder(_r(s.x), _r(s.y), _r(s.radius), _r(s.height), z0=_r(s.z0), kind=s.kind,
                    name=s.name)
