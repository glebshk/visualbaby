#!/usr/bin/env python3
"""How far is Point-LIO from the true flight path? (the sprint's "LIO within 0.10 m" gate)

    python3 scripts/lio_accuracy.py bags/flight7 [--plot out/lio_vs_truth.png]

Needs no ROS (pip install rosbags). Reads Point-LIO's pose (/aft_mapped_to_init) and the drone's
position from PX4 (/drone/out/pos/ned; in Gazebo this is the simulated truth to within the PX4
estimator's few centimetres). Pairs them by recording time, turns and shifts Point-LIO's path onto
the true one (its frame starts at its own start-up pose), and reports what remains:
absolute trajectory error (ATE) horizontally and vertically, the worst point and the end.

The L2 sits 0.13 m from the drone's centre; with the mission's constant heading that lever arm is a
constant offset, which the alignment removes. Turning flights would leave up to 0.13 m of it.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src" / "aufdeckung_ros")]

from aufdeckung_ros.trajectory import align_yaw_translation, match_times  # noqa: E402

GATE_M = 0.10
LIO_TOPIC = "/aft_mapped_to_init"
TRUTH_TOPIC = "/drone/out/pos/ned"


def read(path: Path) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    lio_t, lio_p, ref_t, ref_p = [], [], [], []
    with AnyReader([path], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        conns = [c for c in reader.connections if c.topic in (LIO_TOPIC, TRUTH_TOPIC)]
        for conn, t_ns, raw in reader.messages(connections=conns):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic == LIO_TOPIC:
                q = msg.pose.pose.position
                lio_t.append(t_ns * 1e-9)
                lio_p.append((q.x, q.y, q.z))
            else:
                q = msg.pose.position  # PX4 local NED -> ENU: east, north, up
                ref_t.append(t_ns * 1e-9)
                ref_p.append((q.y, q.x, -q.z))
    return np.array(lio_t), np.array(lio_p).reshape(-1, 3), np.array(ref_t), np.array(ref_p).reshape(-1, 3)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("bag", type=Path)
    ap.add_argument("--plot", type=Path, default=REPO / "out" / "lio_vs_truth.png")
    ap.add_argument("--skip", type=float, default=2.0, help="seconds after Point-LIO's first pose to ignore")
    args = ap.parse_args()
    lio_t, lio_p, ref_t, ref_p = read(args.bag)
    if len(lio_t) == 0:
        print(f"no {LIO_TOPIC} in the recording: was Point-LIO running (--l2)?")
        return 1
    if len(ref_t) == 0:
        print(f"no {TRUTH_TOPIC} in the recording")
        return 1
    keep = ref_t >= lio_t[0] + args.skip
    i_est, i_ref = match_times(lio_t, ref_t[keep], max_gap=0.05)
    if len(i_est) < 3:
        print("too few matching samples between Point-LIO and the truth")
        return 1
    est, ref, t = lio_p[i_est], ref_p[keep][i_ref], ref_t[keep][i_ref]
    a = align_yaw_translation(est, ref)
    span = float(np.ptp(ref[:, 0]) + np.ptp(ref[:, 1]))
    print(f"{a.samples} matched samples over {t[-1] - t[0]:.0f} s, path extent about {span:.0f} m")
    print(f"Point-LIO frame turned by {a.yaw_deg:+.1f} deg against the truth (its start heading)")
    print(f"horizontal error: RMS {a.ate_xy_rms:.3f} m, worst {a.ate_xy_max:.3f} m, at the end {a.end_error_xy:.3f} m")
    print(f"vertical error:   RMS {a.ate_z_rms:.3f} m")
    ok = a.ate_xy_rms <= GATE_M and a.ate_z_rms <= GATE_M
    print(f"gate (RMS <= {GATE_M} m horizontally and vertically): {'PASSED' if ok else 'NOT passed'}")
    _plot(est, ref, t, a, args.plot)
    return 0 if ok else 2


def _plot(est: np.ndarray, ref: np.ndarray, t: np.ndarray, a, out: Path) -> None:  # type: ignore[no-untyped-def]
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    yaw = np.radians(a.yaw_deg)
    rot = np.array([[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]])
    moved = est[:, :2] @ rot.T + np.array(a.shift[:2])
    err = np.linalg.norm(moved - ref[:, :2], axis=1)
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(12, 5))
    ax1.plot(ref[:, 0], ref[:, 1], "k-", lw=1.5, label="truth (PX4)")
    ax1.plot(moved[:, 0], moved[:, 1], "b--", lw=1.0, label="Point-LIO, aligned")
    ax1.set_aspect("equal")
    ax1.set_xlabel("east [m]")
    ax1.set_ylabel("north [m]")
    ax1.legend()
    ax1.set_title("flight path")
    ax2.plot(t - t[0], err * 100, "b-", lw=1.0)
    ax2.axhline(GATE_M * 100, color="r", ls=":", label=f"gate {GATE_M * 100:.0f} cm")
    ax2.set_xlabel("time [s]")
    ax2.set_ylabel("horizontal error [cm]")
    ax2.legend()
    ax2.set_title("Point-LIO error over the flight")
    out.parent.mkdir(exist_ok=True)
    fig.savefig(out, dpi=110, bbox_inches="tight")
    print(f"saved {out}")


if __name__ == "__main__":
    sys.exit(main())
