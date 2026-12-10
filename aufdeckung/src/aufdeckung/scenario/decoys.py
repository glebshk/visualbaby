"""Decoys: things in the arena that are not targets but may look like one to a detector.

The Regelwerk warns of confusing elements in Flugaufgabe 1 (6.5). A decoy is a Gazebo model from
Fuel, loaded by its address (Gazebo downloads it once into ~/.gz/fuel; nothing is copied into the
repository). Real sizes:

    person         Standing person, life size              OpenRobotics, CC0
    woman          Casual female, life size                OpenRobotics, CC0
    toy_dog        scanned toy dog, 23 cm long             Google Scanned Objects, CC BY 4.0
    teddy          scanned teddy bear, 37 cm, lying        Google Scanned Objects, CC BY 4.0
    action_figure  scanned 29 cm action figure, standing   Google Scanned Objects, CC BY 4.0

The three scans are toys about the size of a doll: the hard case for a doll detector. In Gazebo
they carry label 2 (dolls: 1), so the perfect boxes (/camera/front/boxes) tell them apart.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
import yaml

from aufdeckung.config import ArenaConfig
from aufdeckung.geometry import footprint_mask, inside_with_margin, regular_polygon
from aufdeckung.scenario.model import START_CLEAR_RADIUS, Scenario

FUEL = "https://fuel.gazebosim.org/1.0/"
DECOY_MODELS = {
    "person": FUEL + "OpenRobotics/models/Standing person",
    "woman": FUEL + "OpenRobotics/models/Casual female",
    "toy_dog": FUEL + "GoogleResearch/models/Dog",
    "teddy": FUEL + "GoogleResearch/models/Lovable_Huggable_Cuddly_Boutique_Teddy_Bear_Beige",
    "action_figure": FUEL + "GoogleResearch/models/SpiderMan_Titan_Hero_12Inch_Action_Figure_5Hnn4mtkFsP",
}
DECOY_LABEL = 2  # Gazebo label of a decoy; dolls have 1 (simulation/doll)
MIN_GAP = 2.5  # m to targets and to other decoys, as targets keep from each other


@dataclass(frozen=True)
class Decoy:
    kind: str
    x: float
    y: float
    yaw: float = 0.0


def place_decoys(sc: Scenario, arena: ArenaConfig, n: int, seed: int = 0) -> list[Decoy]:
    """``n`` decoys on free ground, the kinds in turn; the same scenario and seed give the same
    decoys. Fewer when the arena has no more room."""
    rng = np.random.default_rng([sc.seed if sc.seed is not None else 0, seed, 2])
    poly = regular_polygon(arena.diameter, arena.n_sides)
    r = arena.diameter / 2
    kinds = list(DECOY_MODELS)
    out: list[Decoy] = []
    for i in range(n):
        for _ in range(500):
            x, y = (float(v) for v in rng.uniform(-r, r, 2))
            if not inside_with_margin(np.array([x]), np.array([y]), poly, 1.5)[0]:
                continue
            if any(footprint_mask(s, np.array([x]), np.array([y]), pad=0.6)[0] for s in sc.obstacles):
                continue
            if any(math.hypot(x - t.x, y - t.y) < MIN_GAP for t in sc.targets):
                continue
            if any(math.hypot(x - d.x, y - d.y) < MIN_GAP for d in out):
                continue
            if math.hypot(x - sc.start[0], y - sc.start[1]) < START_CLEAR_RADIUS:
                continue
            yaw = float(rng.uniform(0.0, 2 * math.pi))
            out.append(Decoy(kinds[i % len(kinds)], round(x, 2), round(y, 2), round(yaw, 3)))
            break
    return out


def save_decoys(decoys: list[Decoy], path: str | Path) -> None:
    Path(path).write_text(yaml.safe_dump({"decoys": [asdict(d) for d in decoys]}, sort_keys=False))


def load_decoys(path: str | Path) -> list[Decoy]:
    data = yaml.safe_load(Path(path).read_text()) or {}
    return [Decoy(**d) for d in data.get("decoys") or []]
