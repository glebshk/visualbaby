#!/usr/bin/env python3
"""Where does the mission time go? Runs one headless mission and saves the flown route with the
coverage it produced, step by step.

    python3 scripts/flight_waste.py dense_urban 3 --config aufdeckung/configs/kameradrohne.yaml

Every 0.1 s step is "productive" when the camera imaged at least one new observable cell within
+-1 s of it, otherwise "idle". Prints the time per waypoint kind (sweep rows, transit between
them, climb/descend, gap-fill views, return...) split into productive and idle, and saves:
  out/<name>_track.csv     t, x, y, z, yaw, phase, kind, new cells (truth) per step
  out/<name>_coverage.npz  first time each cell was imaged, observable mask, truth heights
  out/<name>_waste.png     route coloured by new cells/s, idle time per 2 m square,
                           passes per 2 m square, coverage over time
"""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "aufdeckung" / "src"))

from aufdeckung.config import Config  # noqa: E402
from aufdeckung.mapping.grid import rasterize  # noqa: E402
from aufdeckung.planning.mission import Phase  # noqa: E402
from aufdeckung.scenario.generator import generate  # noqa: E402
from aufdeckung.sim.runner import run_mission  # noqa: E402

BIN_M = 2.0  # squares for the idle-time and pass maps
PASS_GAP_S = 15.0  # back in a square after this long counts as another pass


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("preset")
    ap.add_argument("seed", type=int)
    ap.add_argument("--config", help="YAML overrides, e.g. aufdeckung/configs/kameradrohne.yaml")
    ap.add_argument("--explore", action="store_true", help="no prior (lidar drone only)")
    ap.add_argument("--out", default=str(REPO / "out"))
    args = ap.parse_args()
    cfg = Config()
    if args.config:
        cfg = cfg.with_overrides(yaml.safe_load(Path(args.config).read_text()))
    sc = generate(args.preset, args.seed)
    r = run_mission(sc, cfg, use_prior=not args.explore, record_every=1)
    tr, kinds = r.trajectory, np.array(r.leg_kinds)
    t = tr[:, 0]
    dt = cfg.sim.dt
    spec = r.controller.spec

    # New observable cells per step, from the time each cell was first imaged (truth).
    first = np.where(r.observable, r.coverage.first_seen, np.inf).ravel()
    first = first[np.isfinite(first)]
    new = np.histogram(first, bins=np.append(t, t[-1] + dt))[0]
    window = max(round(1.0 / dt), 1)
    near_new = np.convolve(new, np.ones(2 * window + 1), mode="same")
    idle = near_new == 0
    flying = tr[:, 3] > 0.3

    name = f"{sc.name}{'_explore' if args.explore else ''}"
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    phases = [p.value for p in Phase]
    with open(out / f"{name}_track.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "y", "z", "yaw", "phase", "kind", "new_cells"])
        for row, k, n in zip(tr, kinds, new, strict=True):
            w.writerow([f"{row[0]:.1f}", f"{row[1]:.2f}", f"{row[2]:.2f}", f"{row[3]:.2f}", f"{row[5]:.3f}",
                        phases[int(row[4])], k, int(n)])
    np.savez_compressed(out / f"{name}_coverage.npz", first_seen=r.coverage.first_seen,
                        observable=r.observable, height=rasterize(sc.obstacles, spec))

    m = r.metrics
    print(f"{name}: mission {m['mission_time']:.0f} s, coverage {m['coverage']:.1%} "
          f"(at 180 s {m['coverage_bonus']:.1%}), path {m['path_length']:.0f} m, replans {m['replans']}")
    for frac in (0.5, 0.8, 0.9, 0.95, 0.98):
        k = int(np.searchsorted(np.cumsum(new), frac * r.observable.sum()))
        print(f"  {frac:.0%} covered at {t[k]:.0f} s" if k < len(t) else f"  {frac:.0%} never reached")
    step = np.linalg.norm(np.diff(tr[:, 1:4], axis=0, prepend=tr[:1, 1:4]), axis=1)
    vert = np.abs(np.diff(tr[:, 3], prepend=tr[0, 3]))
    print(f"{'kind':10s}{'time s':>8s}{'idle s':>8s}{'idle %':>8s}{'path m':>8s}{'vert m':>8s}")
    for k in sorted(set(kinds), key=lambda k: -np.count_nonzero(kinds == k)):
        sel = (kinds == k) & flying
        if not sel.any():
            continue
        tt, ti = sel.sum() * dt, (sel & idle).sum() * dt
        print(f"{k:10s}{tt:8.0f}{ti:8.0f}{100 * ti / tt:8.0f}{step[sel].sum():8.0f}{vert[sel].sum():8.0f}")
    tt, ti = flying.sum() * dt, (flying & idle).sum() * dt
    path_m, vert_m = step[flying].sum(), vert[flying].sum()
    print(f"{'all':10s}{tt:8.0f}{ti:8.0f}{100 * ti / tt:8.0f}{path_m:8.0f}{vert_m:8.0f}")

    # Idle time and number of passes per 2 m square.
    r_ = cfg.arena.diameter / 2
    edges = np.arange(-r_, r_ + BIN_M, BIN_M)
    idle_map = np.histogram2d(tr[idle & flying, 2], tr[idle & flying, 1], bins=(edges, edges))[0] * dt
    passes = np.zeros_like(idle_map)
    last = np.full_like(idle_map, -np.inf)
    iy = np.clip(np.digitize(tr[:, 2], edges) - 1, 0, len(edges) - 2)
    ix = np.clip(np.digitize(tr[:, 1], edges) - 1, 0, len(edges) - 2)
    for k in np.flatnonzero(flying):
        if t[k] - last[iy[k], ix[k]] > PASS_GAP_S:
            passes[iy[k], ix[k]] += 1
        last[iy[k], ix[k]] = t[k]
    worst = np.argsort(passes, axis=None)[::-1][:5]
    print("most passes (2 m square centre: passes, idle s):",
          ", ".join(f"({edges[i % len(passes)] + 1:.0f}, {edges[i // len(passes)] + 1:.0f}): "
                    f"{int(passes.flat[i])}, {idle_map.flat[i]:.0f}" for i in worst))
    _plot(out / f"{name}_waste.png", sc, cfg, r, tr, new, idle_map, passes, edges, name)
    print(f"saved {out}/{name}_track.csv, _coverage.npz, _waste.png")


def _plot(path: Path, sc: object, cfg: Config, r: object, tr: np.ndarray, new: np.ndarray,
          idle_map: np.ndarray, passes: np.ndarray, edges: np.ndarray, name: str) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from aufdeckung.viz import draw_scenario

    fig, ax = plt.subplots(2, 2, figsize=(14, 13))
    rate = np.convolve(new, np.ones(10), mode="same") / (10 * cfg.sim.dt)
    a = ax[0, 0]
    draw_scenario(a, sc, cfg)
    s = a.scatter(tr[:, 1], tr[:, 2], c=np.clip(rate, 0, 200), cmap="turbo", s=2, zorder=5)
    fig.colorbar(s, ax=a, shrink=0.8, label="new cells / s (0 = idle)")
    a.set_title(f"{name}: route coloured by coverage gain")
    ext = (edges[0], edges[-1], edges[0], edges[-1])
    panels = ((ax[0, 1], idle_map, "idle time per 2 m square", "s"),
              (ax[1, 0], passes, f"passes per 2 m square (gap > {PASS_GAP_S:.0f} s)", "passes"))
    for a, grid, title, label in panels:
        draw_scenario(a, sc, cfg)
        im = a.imshow(np.where(grid > 0, grid, np.nan), origin="lower", extent=ext, cmap="inferno_r",
                      alpha=0.8, zorder=4)
        fig.colorbar(im, ax=a, shrink=0.8, label=label)
        a.set_title(title)
    a = ax[1, 1]
    obs = r.observable.sum()
    a.plot(tr[:, 0], np.cumsum(new) / obs * 100)
    a.axvline(cfg.mission.bonus_window, color="grey", ls="--")
    a.set_xlabel("t [s]")
    a.set_ylabel("observable area imaged [%]")
    a.grid(alpha=0.3)
    a.set_title("coverage over time")
    fig.tight_layout()
    fig.savefig(path, dpi=100)


if __name__ == "__main__":
    main()
