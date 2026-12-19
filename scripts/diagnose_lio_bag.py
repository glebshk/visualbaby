#!/usr/bin/env python3
"""Where does the L2 -> Point-LIO chain break? A compact report from a flight bag (no ROS needed).

    python3 scripts/diagnose_lio_bag.py bags/flight7

Checks every link separately and prints about 40 lines to paste:
  A  rates of the sensor, Point-LIO and truth topics (and the simulation's real-time factor)
  B  clocks: are sensor and Point-LIO stamps simulation time like /clock?
  C  IMU: rate and gaps in its own stamps, and what it measures at rest (gravity direction!)
  D  point clouds: fields, point count, per-point time, ranges, where the ground appears
  E  Point-LIO output: how often, how continuous, whether it started before the take-off and
     whether it follows the true altitude
  F  warnings and errors the nodes logged
"""

from __future__ import annotations

import argparse
import sys
from collections import Counter
from pathlib import Path

import numpy as np

TOPICS = ("/clock", "/unilidar/imu", "/unilidar/cloud", "/aft_mapped_to_init", "/cloud_registered",
          "/drone/out/pos/ned", "/rosout")
DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def stamp(msg) -> float:  # type: ignore[no-untyped-def]
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def cloud_array(msg) -> np.ndarray:  # type: ignore[no-untyped-def]
    dt = np.dtype({"names": [f.name for f in msg.fields],
                   "formats": ["<" + DTYPES[f.datatype] for f in msg.fields],
                   "offsets": [f.offset for f in msg.fields], "itemsize": msg.point_step})
    return np.frombuffer(bytes(msg.data), dtype=dt, count=msg.width * msg.height)


def q(a: np.ndarray, ps=(5, 50, 95)) -> str:
    return " / ".join(f"{v:.2f}" for v in np.percentile(a, ps)) if len(a) else "-"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("bag", type=Path)
    args = ap.parse_args()
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    recv: dict[str, list[float]] = {t: [] for t in TOPICS}
    clock_wall, clock_sim = [], []
    imu_t, imu_acc, imu_gyr = [], [], []
    lio_t, lio_recv, lio_p = [], [], []
    truth_recv, truth_up = [], []
    cloud_stamps, cloud_recv = [], []
    registered_sizes = []
    sample_clouds: list[tuple[float, object]] = []
    logs: Counter = Counter()
    with AnyReader([args.bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        conns = [c for c in reader.connections if c.topic in TOPICS]
        present = {c.topic for c in conns}
        n_clouds = sum(c.msgcount for c in conns if c.topic == "/unilidar/cloud")
        want_clouds = {0, n_clouds // 4, n_clouds // 2} if n_clouds else set()
        k_cloud = 0
        for conn, t_ns, raw in reader.messages(connections=conns):
            t = t_ns * 1e-9
            recv[conn.topic].append(t)
            if conn.topic == "/unilidar/cloud":
                msg = reader.deserialize(raw, conn.msgtype)
                cloud_stamps.append(stamp(msg))
                cloud_recv.append(t)
                if k_cloud in want_clouds:
                    sample_clouds.append((t, msg))
                k_cloud += 1
                continue
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic == "/clock":
                clock_wall.append(t)
                clock_sim.append(msg.clock.sec + msg.clock.nanosec * 1e-9)
            elif conn.topic == "/unilidar/imu":
                imu_t.append(stamp(msg))
                a, g = msg.linear_acceleration, msg.angular_velocity
                imu_acc.append((a.x, a.y, a.z))
                imu_gyr.append((g.x, g.y, g.z))
            elif conn.topic == "/aft_mapped_to_init":
                p = msg.pose.pose.position
                lio_t.append(stamp(msg))
                lio_recv.append(t)
                lio_p.append((p.x, p.y, p.z))
            elif conn.topic == "/cloud_registered":
                registered_sizes.append(msg.width * msg.height)
            elif conn.topic == "/drone/out/pos/ned":
                truth_recv.append(t)
                truth_up.append(-msg.pose.position.z)
            elif conn.topic == "/rosout" and msg.level >= 30:  # WARN and above
                logs[f"{msg.name}: {msg.msg[:110]}"] += 1

    def sim_of(wall: np.ndarray) -> np.ndarray:
        return np.interp(wall, clock_wall, clock_sim) if len(clock_wall) > 1 else wall

    print(f"== A  topics ({args.bag.name})")
    wall_span = max((v[-1] - v[0] for v in recv.values() if len(v) > 1), default=0.0)
    rtf = ((clock_sim[-1] - clock_sim[0]) / (clock_wall[-1] - clock_wall[0])) if len(clock_wall) > 1 else float("nan")
    print(f"   recording {wall_span:.0f} s wall time; simulation real-time factor {rtf:.2f}")
    for topic in TOPICS[1:6]:
        v = recv[topic]
        if topic not in present or not v:
            print(f"   {topic:22s} MISSING")
            continue
        span = v[-1] - v[0] if len(v) > 1 else 0.0
        print(f"   {topic:22s} {len(v):7d} msgs, {len(v) / max(span, 1e-9):8.1f}/s wall, "
              f"{len(v) / max(span * rtf, 1e-9) if rtf == rtf else float('nan'):8.1f}/s sim")

    print("== B  clocks (stamp minus simulation time at reception; about 0 = simulation time, huge = wall time)")
    for name, st, rv in (("cloud", cloud_stamps, cloud_recv), ("imu", imu_t, recv["/unilidar/imu"]),
                         ("Point-LIO", lio_t, lio_recv)):
        if st and len(clock_wall) > 1:
            d = np.array(st) - sim_of(np.array(rv))
            print(f"   {name:10s} median {np.median(d):+.3f} s, 5/95 % {q(d, (5, 95))} s")

    # Take-off: the first moment the drone is 0.3 m above where the recording found it.
    tr_t, tr_u = sim_of(np.array(truth_recv)), np.array(truth_up)
    up = np.flatnonzero(tr_u > tr_u[0] + 0.3) if len(tr_u) else np.zeros(0, int)
    takeoff = float(tr_t[up[0]]) if len(up) else float("nan")

    print("== C  IMU")
    if imu_t:
        it = np.array(imu_t)
        dt = np.diff(it)
        acc, gyr = np.array(imu_acc), np.array(imu_gyr)
        rest = it < takeoff - 1.0  # on the ground (motors may already spin in the last second)
        if rest.sum() < 50:
            print("   (the recording starts with the drone in the air: 'at rest' below is the first 2 s)")
            rest = np.arange(len(it)) < 500
        mean_acc = acc[rest].mean(axis=0)
        print(f"   own stamps: median step {np.median(dt) * 1000:.2f} ms, max {dt.max() * 1000:.1f} ms, "
              f"backwards {int((dt < 0).sum())}, gaps > 20 ms {int((dt > 0.02).sum())}")
        print(f"   at rest ({rest.sum() / 250:.1f} s): acc mean ({mean_acc[0]:+.2f}, {mean_acc[1]:+.2f}, {mean_acc[2]:+.2f}) m/s2, "
              f"|acc| {np.linalg.norm(mean_acc):.2f} (upright L2: z +9.81, upside down: z -9.81)")
        print(f"   at rest: gyro mean {np.round(gyr[rest].mean(axis=0), 4).tolist()} rad/s, "
              f"std {np.round(gyr[rest].std(axis=0), 4).tolist()}")
        print(f"   whole flight: |acc| 5/50/95 % {q(np.linalg.norm(acc, axis=1))} m/s2, "
              f"|gyro| max {np.linalg.norm(gyr, axis=1).max():.2f} rad/s")
    else:
        print("   no IMU messages")

    print("== D  point clouds (sensor frame; upside-down L2: the ground below appears at +z)")
    if cloud_stamps:
        cs = np.diff(np.array(cloud_stamps))
        print(f"   own stamps: median step {np.median(cs) * 1000:.0f} ms, max {cs.max() * 1000:.0f} ms, "
              f"backwards {int((cs < 0).sum())}")
        # Point-LIO has only the IMU to go on while clouds are missing: a gap of seconds lets it drift away.
        gaps = np.flatnonzero(cs > 3 * np.median(cs))
        if len(gaps):
            lost = int(np.round(cs[gaps] / np.median(cs) - 1).sum())
            print(f"   gaps (> 3 steps): {len(gaps)}, about {lost} clouds missing "
                  f"({100 * lost / (len(cloud_stamps) + lost):.0f} %); longest:")
            for i in gaps[np.argsort(cs[gaps])[::-1][:5]]:
                print(f"      at +{cloud_stamps[i] - cloud_stamps[0]:.1f} s: {cs[i]:.2f} s without a cloud")
    for t, msg in sample_clouds:
        arr = cloud_array(msg)
        fields = ", ".join(f"{f.name}:{DTYPES.get(f.datatype, f.datatype)}@{f.offset}" for f in msg.fields)
        xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(float)
        rng = np.linalg.norm(xyz, axis=1)
        tf = arr["time"].astype(float) if "time" in arr.dtype.names else np.zeros(0)
        print(f"   cloud at +{t - recv['/unilidar/cloud'][0]:.0f} s: {len(arr)} pts, step {msg.point_step}, frame "
              f"'{msg.header.frame_id}', fields {fields}")
        print(f"      range 5/50/95 % {q(rng)} m, < 0.5 m: {100 * np.mean(rng < 0.5):.0f} %, "
              f"z 5/50/95 % {q(xyz[:, 2])} m, time min/max {tf.min() if len(tf) else '-'} / {tf.max() if len(tf) else '-'}")

    print("== E  Point-LIO output")
    if lio_t:
        lt, lp = np.array(lio_t), np.array(lio_p)
        gaps = np.diff(lt)
        print(f"   {len(lt)} poses over {lt[-1] - lt[0]:.0f} s of their own stamps; max gap {gaps.max():.2f} s, "
              f"backwards {int((gaps < 0).sum())}")
        if len(clock_wall) > 1:
            lag = sim_of(np.array(lio_recv)) - lt
            print(f"   delay from scan to pose: median {np.median(lag):.2f} s, max {lag.max():.2f} s "
                  f"(more than about 0.2 s: Point-LIO cannot keep up)")
        print(f"   first pose {lt[0] - takeoff:+.1f} s from the take-off (must be negative: Point-LIO aligns "
              f"gravity at its start and needs the drone at rest)")
        if registered_sizes:
            print(f"   /cloud_registered: {len(registered_sizes)} scans, points per scan 5/50/95 % "
                  f"{q(np.array(registered_sizes, float))}")
        for frac in (0.0, 0.25, 0.5, 0.75, 1.0):
            i = min(int(frac * (len(lt) - 1)), len(lt) - 1)
            up = np.interp(lt[i], tr_t, tr_u) if len(tr_t) else float("nan")
            print(f"   at {int(frac * 100):3d} %: LIO ({lp[i, 0]:+7.2f}, {lp[i, 1]:+7.2f}, {lp[i, 2]:+6.2f}) m"
                  f"   true altitude {up:5.2f} m")
        jumps = np.linalg.norm(np.diff(lp, axis=0), axis=1)
        print(f"   largest step between consecutive poses {jumps.max():.2f} m; total LIO path "
              f"{jumps.sum():.1f} m; LIO z range {lp[:, 2].min():.2f} .. {lp[:, 2].max():.2f} m")
    else:
        print("   no Point-LIO poses")

    print("== F  warnings and errors logged (count)")
    for line, n in logs.most_common(12):
        print(f"   {n:5d}x {line}")
    if not logs:
        print("   none on /rosout (Point-LIO prints some messages only to its terminal)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
