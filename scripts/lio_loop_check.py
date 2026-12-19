#!/usr/bin/env python3
"""How far off is Point-LIO after a loop that ends where it started? For real L2 recordings, no truth needed.

    python3 scripts/lio_loop_check.py bags/room1_lio_input bags/room1_lio_base

Takes the Point-LIO output of replays (scripts/lio_replay.sh). The recording must start and end with
the L2 lying still on the same marked spot, facing the same way: then Point-LIO's position and heading
at the end should equal those at the start, and every difference is its error over the walk.

Per replay: how long the L2 lay still at the start and at the end (Point-LIO's position changed
slower than STILL_MPS), the gap between the two still positions (horizontal, height,
heading), how much the position wandered while lying still, and the path length. Also writes
out/<replay>_map.ply (the map as a point cloud for CloudCompare and the like) and
out/<replay>_map.png: Point-LIO's map (/cloud_registered) from above (a horizontal slice around the
start height, so walls show as lines) and from the side, with the walked path.

Needs no ROS (pip install rosbags; matplotlib for the picture).
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

STILL_MPS = 0.05  # slower than this (m/s, over SPEED_WINDOW_S): lying still on the mark
SPEED_WINDOW_S = 0.5
MARGIN_S = 0.5
SLICE_M = (-0.5, 0.3)  # top view: points from 0.5 m below to 0.3 m above the start height
VOXEL_M = 0.05
DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def read(bag: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Times, positions, headings (rad) of /aft_mapped_to_init; all points of /cloud_registered."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    t, pos, yaw, clouds = [], [], [], []
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        conns = [c for c in reader.connections if c.topic in ("/aft_mapped_to_init", "/cloud_registered")]
        for conn, stamp, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic == "/aft_mapped_to_init":
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                t.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
                pos.append((p.x, p.y, p.z))
                yaw.append(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            else:
                dt = np.dtype({"names": [f.name for f in msg.fields],
                               "formats": ["<" + DTYPES[f.datatype] for f in msg.fields],
                               "offsets": [f.offset for f in msg.fields], "itemsize": msg.point_step})
                arr = np.frombuffer(bytes(msg.data), dtype=dt, count=msg.width * msg.height)
                xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(float)
                clouds.append(xyz[np.isfinite(xyz).all(axis=1)])
    pts = np.concatenate(clouds) if clouds else np.zeros((0, 3))
    return np.array(t), np.array(pos).reshape(-1, 3), np.array(yaw), pts


def still_spans(t: np.ndarray, pos: np.ndarray) -> tuple[int, int]:
    """(a, b): pos[:a] is the still start, pos[b:] the still end; a >= b if it never moved.

    Moving = faster than STILL_MPS over SPEED_WINDOW_S; MARGIN_S around the motion is left out too
    (picking the L2 up and putting it down)."""
    j = np.searchsorted(t, t + SPEED_WINDOW_S).clip(max=len(t) - 1)
    span = np.maximum(t[j] - t, 1e-9)
    moving = (np.linalg.norm(pos[j] - pos, axis=1) / span > STILL_MPS) & (j > np.arange(len(t)))
    if not moving.any():
        return len(t), 0
    first, last = t[np.argmax(moving)], t[len(t) - 1 - np.argmax(moving[::-1])] + SPEED_WINDOW_S
    return int(np.searchsorted(t, first - MARGIN_S)), int(np.searchsorted(t, last + MARGIN_S))


def mean_angle(a: np.ndarray) -> float:
    return float(np.arctan2(np.sin(a).mean(), np.cos(a).mean()))


def check(bag: Path, out_dir: Path) -> None:
    t, pos, yaw, pts = read(bag)
    print(f"== {bag}: {len(t)} poses over {t[-1] - t[0]:.0f} s, {len(pts):,} map points" if len(t) else
          f"== {bag}: no Point-LIO poses (/aft_mapped_to_init)")
    if len(t) < 10:
        return
    pts = np.unique(np.floor(pts / VOXEL_M).astype(np.int64), axis=0) * VOXEL_M + VOXEL_M / 2
    save_ply(out_dir / f"{bag.name}_map.ply", pts)
    plot(bag, out_dir, pos, pts, pos[0])
    a, b = still_spans(t, pos)
    every = np.unique(np.searchsorted(t, np.arange(t[0], t[-1], SPEED_WINDOW_S)))  # pose noise would add length
    path = float(np.linalg.norm(np.diff(pos[every], axis=0), axis=1).sum())
    if a >= b:
        print(f"   it never moved faster than {STILL_MPS * 100:.0f} cm/s: no walk in this recording?")
        return
    if a == 0 or b == len(t):
        print("   it did not lie still at the start or at the end: no gap to measure")
        return
    print(f"   still at the start {t[a - 1] - t[0]:.1f} s, at the end {t[-1] - t[b]:.1f} s; path {path:.1f} m")
    if t[a - 1] - t[0] < 2 or t[-1] - t[b] < 2:
        print("   WARNING: under 2 s still at the start or end: the gap below is less certain")
    p0, p1 = pos[:a].mean(axis=0), pos[b:].mean(axis=0)
    gap = p1 - p0
    dyaw = np.degrees(np.angle(np.exp(1j * (mean_angle(yaw[b:]) - mean_angle(yaw[:a])))))
    jitter = max(np.linalg.norm(pos[:a] - p0, axis=1).max(), np.linalg.norm(pos[b:] - p1, axis=1).max())
    print(f"   gap end - start: horizontal {np.hypot(gap[0], gap[1]) * 100:.1f} cm, height {gap[2] * 100:+.1f} cm, "
          f"heading {dyaw:+.2f} deg  ({np.linalg.norm(gap) / max(path, 1e-9) * 100:.2f} % of the path)")
    print(f"   while still: position wandered up to {jitter * 100:.1f} cm")


def save_ply(out: Path, pts: np.ndarray) -> None:
    """The map as a binary PLY point cloud (one point per VOXEL_M cube): opens in CloudCompare, MeshLab, Blender."""
    out.parent.mkdir(exist_ok=True)
    head = f"ply\nformat binary_little_endian 1.0\nelement vertex {len(pts)}\n" \
           "property float x\nproperty float y\nproperty float z\nend_header\n"
    with open(out, "wb") as f:
        f.write(head.encode())
        f.write(pts.astype("<f4").tobytes())
    print(f"   map: {out} ({len(pts):,} points, {VOXEL_M * 100:.0f} cm apart)")


def plot(bag: Path, out_dir: Path, pos: np.ndarray, pts: np.ndarray, p0: np.ndarray) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("   (no matplotlib: no picture)")
        return
    layer = pts[(pts[:, 2] > p0[2] + SLICE_M[0]) & (pts[:, 2] < p0[2] + SLICE_M[1])]
    fig, (top, side) = plt.subplots(1, 2, figsize=(14, 7))
    top.scatter(layer[:, 0], layer[:, 1], s=0.3, c="0.3")
    top.set_title(f"from above: map {SLICE_M[0]:+.1f} to {SLICE_M[1]:+.1f} m around the start height")
    side.scatter(pts[:, 0], pts[:, 2], s=0.1, c="0.6")
    side.set_title("from the side (x, height): all points")
    for ax, (i, j) in ((top, (0, 1)), (side, (0, 2))):
        ax.plot(pos[:, i], pos[:, j], "r-", lw=1, label="path")
        ax.plot(pos[0, i], pos[0, j], "go", label="start")
        ax.plot(pos[-1, i], pos[-1, j], "bx", label="end")
        ax.set_aspect("equal")
        ax.set_xlabel("x (m)")
        ax.legend(loc="upper right")
    top.set_ylabel("y (m)")
    side.set_ylabel("height (m)")
    out_dir.mkdir(exist_ok=True)
    out = out_dir / f"{bag.name}_map.png"
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    print(f"   picture: {out}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("replays", nargs="+", type=Path, help="Point-LIO output bags (bags/NAME_lio_TAG)")
    ap.add_argument("--out", type=Path, default=Path(__file__).resolve().parents[1] / "out")
    args = ap.parse_args()
    for bag in args.replays:
        check(bag, args.out)


if __name__ == "__main__":
    main()
