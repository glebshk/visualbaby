"""Counting objects from many sightings, and scoring the count against the truth.

A doll is seen in many frames, each time at a slightly different world point (pose and box
errors). Sightings closer than ``gate`` metres to an existing object join it (its position is the
confidence-weighted mean); others start a new object. An object counts once it was seen at least
``min_hits`` times, which drops one-frame false detections.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Sighting:
    t: float
    x: float
    y: float
    conf: float = 1.0


@dataclass
class Found:
    x: float
    y: float
    weight: float
    hits: int
    first_t: float
    last_t: float
    best_conf: float

    def add(self, s: Sighting) -> None:
        w = max(s.conf, 1e-6)
        total = self.weight + w
        self.x = (self.x * self.weight + s.x * w) / total
        self.y = (self.y * self.weight + s.y * w) / total
        self.weight = total
        self.hits += 1
        self.first_t = min(self.first_t, s.t)
        self.last_t = max(self.last_t, s.t)
        self.best_conf = max(self.best_conf, s.conf)

    def merge(self, other: Found) -> None:
        total = self.weight + other.weight
        self.x = (self.x * self.weight + other.x * other.weight) / total
        self.y = (self.y * self.weight + other.y * other.weight) / total
        self.weight = total
        self.hits += other.hits
        self.first_t = min(self.first_t, other.first_t)
        self.last_t = max(self.last_t, other.last_t)
        self.best_conf = max(self.best_conf, other.best_conf)


class Counter:
    def __init__(self, gate: float = 1.0, min_hits: int = 3) -> None:
        self.gate = gate
        self.min_hits = min_hits
        self._found: list[Found] = []

    def add(self, s: Sighting) -> None:
        best, best_d = None, self.gate
        for f in self._found:
            d = math.hypot(f.x - s.x, f.y - s.y)
            if d <= best_d:
                best, best_d = f, d
        if best is None:
            self._found.append(Found(s.x, s.y, max(s.conf, 1e-6), 1, s.t, s.t, s.conf))
        else:
            best.add(s)

    def objects(self) -> list[Found]:
        """Objects seen often enough, after merging any two that drifted within ``gate``."""
        found = [Found(**vars(f)) for f in self._found]
        merged = True
        while merged:
            merged = False
            for i in range(len(found)):
                for j in range(i + 1, len(found)):
                    if math.hypot(found[i].x - found[j].x, found[i].y - found[j].y) <= self.gate:
                        found[i].merge(found.pop(j))
                        merged = True
                        break
                if merged:
                    break
        return [f for f in found if f.hits >= self.min_hits]


@dataclass(frozen=True)
class Score:
    pairs: list[tuple[int, int, float]]  # (found index, truth index, horizontal error m)
    missed: list[int]  # truth indices nobody found
    false: list[int]  # found indices matching no truth

    @property
    def errors(self) -> list[float]:
        return [e for _, _, e in self.pairs]


def score(found: list[tuple[float, float]], truth: list[tuple[float, float]], radius: float = 1.5) -> Score:
    """Match found positions to true ones, closest pairs first, each used once, within ``radius``."""
    cand = sorted(
        (math.hypot(fx - tx, fy - ty), i, j)
        for i, (fx, fy) in enumerate(found)
        for j, (tx, ty) in enumerate(truth)
    )
    used_f: set[int] = set()
    used_t: set[int] = set()
    pairs: list[tuple[int, int, float]] = []
    for d, i, j in cand:
        if d > radius:
            break
        if i in used_f or j in used_t:
            continue
        used_f.add(i)
        used_t.add(j)
        pairs.append((i, j, d))
    return Score(
        pairs=sorted(pairs, key=lambda p: p[1]),
        missed=[j for j in range(len(truth)) if j not in used_t],
        false=[i for i in range(len(found)) if i not in used_f],
    )
