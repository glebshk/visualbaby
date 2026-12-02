#!/usr/bin/env python3
"""Does the L2 measure in the same directions every scan (fixed rings), or in new ones each scan?

    python3 scripts/l2_scan_pattern.py bags/l2_still     # the real L2, recorded standing still
    python3 scripts/l2_scan_pattern.py bags/flight9      # the simulated L2, for comparison

Needs no ROS (pip install rosbags). Reads the first N scans of /unilidar/cloud and turns every
point farther than 2 m into a direction in the sensor's own frame (azimuth, elevation). Two tests:

  1  Field of view hit after 1, 10 and N scans (0.5 x 0.5 deg cells). A sensor with fixed rays
     hits the same cells in every scan, so the count stays flat; a non-repetitive one keeps adding
     cells. The real L2 must stand still for this: then only the rays can change, not the scene.
  2  Share of a scan's points in its 18 most used elevations (0.25 deg bins): about 100 % for 18
     fixed rings (the simulated L2), a few % if the elevations are spread out.

The simulated L2's directions do not depend on motion, so any part of a flight works for it.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from l2_truth_check import DTYPES, stamp  # noqa: E402

TOPIC = "/unilidar/cloud"
MIN_RANGE_M = 2.0  # nearer points: a small offset of the sensor's origin would blur their direction
CELL_DEG = 0.5
CELL_EDGE_DEG = 0.137  # cells start off round angles: a simulated ray exactly on an edge flips between two
ELEV_BIN_DEG = 0.25


def read_scans(path: Path, n: int) -> tuple[list[np.ndarray], list[float], set[int], list[float]]:
    """Directions (azimuth, elevation in deg) of the first n scans, stamps, ring values, time spans."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    dirs, stamps, rings, spans = [], [], set(), []
    with AnyReader([path], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        conns = [c for c in reader.connections if c.topic == TOPIC]
        if not conns:
            raise SystemExit(f"no {TOPIC} in {path}")
        for conn, _, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            dt = np.dtype({"names": [f.name for f in msg.fields],
                           "formats": ["<" + DTYPES[f.datatype] for f in msg.fields],
                           "offsets": [f.offset for f in msg.fields], "itemsize": msg.point_step})
            arr = np.frombuffer(bytes(msg.data), dtype=dt, count=msg.width * msg.height)
            xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(float)
            ok = np.isfinite(xyz).all(axis=1) & (np.linalg.norm(xyz, axis=1) > MIN_RANGE_M)
            xyz = xyz[ok]
            if "ring" in arr.dtype.names:
                rings.update(np.unique(arr["ring"][ok]).tolist())
            dirs.append(np.degrees(np.column_stack([np.arctan2(xyz[:, 1], xyz[:, 0]),
                                                    np.arctan2(xyz[:, 2], np.hypot(xyz[:, 0], xyz[:, 1]))])))
            stamps.append(stamp(msg))
            if "time" in arr.dtype.names and len(arr):
                spans.append(float(arr["time"].max() - arr["time"].min()))
            if len(dirs) == n:
                break
    return dirs, stamps, rings, spans


def cells(d: np.ndarray) -> set[int]:
    az = np.floor((d[:, 0] + 180.0 + CELL_EDGE_DEG) / CELL_DEG).astype(np.int64)
    el = np.floor((d[:, 1] + 90.0 + CELL_EDGE_DEG) / CELL_DEG).astype(np.int64)
    return set((az * 1000 + el).tolist())


def top_elevation_share(d: np.ndarray, k: int = 18) -> float:
    counts = np.bincount(np.floor((d[:, 1] + 90.0) / ELEV_BIN_DEG).astype(np.int64))
    return float(np.sort(counts)[-k:].sum() / max(len(d), 1))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    ap.add_argument("--scans", type=int, default=50, help="how many scans from the start (default 50)")
    a = ap.parse_args()
    dirs, stamps, rings, spans = read_scans(a.bag, a.scans)
    if len(dirs) < 10:
        raise SystemExit(f"need at least 10 scans, got {len(dirs)} from {a.bag}")
    n_pts = np.array([len(d) for d in dirs])
    rate = (len(stamps) - 1) / max(stamps[-1] - stamps[0], 1e-9)
    every = np.vstack(dirs)
    print(f"{a.bag}: {len(dirs)} scans at {rate:.1f} Hz, median {np.median(n_pts):.0f} points per scan beyond "
          f"{MIN_RANGE_M:.0f} m; elevations {every[:, 1].min():.1f} to {every[:, 1].max():.1f} deg")
    print(f"ring values in the data: {len(rings)} ({min(rings)}..{max(rings)})" if rings else "no ring field")
    if spans:  # Point-LIO corrects each point for the motion until its own time
        print(f"time of the points within a scan: spread over {1000 * float(np.median(spans)):.1f} ms (median)")

    seen: set[int] = set()
    growth = {}
    for i, d in enumerate(dirs, 1):
        seen |= cells(d)
        if i in (1, 10, len(dirs)):
            growth[i] = len(seen)
    print(f"1  cells of {CELL_DEG} deg hit: " + ", ".join(f"after {i} scans {c}" for i, c in growth.items())
          + f"  (x{growth[len(dirs)] / growth[1]:.1f} from 1 to {len(dirs)} scans)")
    share = float(np.median([top_elevation_share(d) for d in dirs]))
    print(f"2  points in the 18 most used elevations of a scan: {100 * share:.0f} %")

    ratio = growth[len(dirs)] / growth[1]
    if share > 0.8:
        print("=> fixed rings: the same elevations in every scan, "
              + ("at the same azimuths too (as the simulated L2)" if ratio < 1.3 else "the azimuths vary"))
    elif ratio > 3 and share < 0.3:
        print("=> new directions in every scan (non-repetitive)")
    else:
        print("=> neither clearly (did the sensor move?)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
