#!/usr/bin/env python3
"""Does the simulated L2 agree with the true flight, and where does Point-LIO leave it?

    python3 scripts/l2_truth_check.py bags/flight9
    python3 scripts/l2_truth_check.py bags/flight9 --lio bags/flight9_lio_input   # a replay's Point-LIO

Needs no ROS (pip install rosbags). The truth is Gazebo's real pose of the drone (/drone/truth/odom,
recorded since flight 11). Older recordings fall back to PX4's position and attitude
(/drone/out/pos/ned, /drone/out/attitude, put on simulation time via /clock): its positions are
right, but its heading is its own estimate and can be off (flight 10: about 15 deg before the
take-off, corrected in flight; section 2b shows it). The L2 hangs upside down under the frame (simulation/x500_aufdeckung/model.sdf, roll pi),
so its axes are PX4's body axes forward-right-down, its origin 0.08 m behind and 0.10 m below the
drone's centre.

  1  IMU: the L2 gyro against the turn rates of the true attitude. A wrong or flipped axis shows
     as a correlation near 0 or -1. The best time shift is the delay of the truth's stamps; the truth
     is moved back by it for the checks below. The accelerometer, turned to east-north-up with the
     true attitude and gravity added, against the true acceleration (from the true position): this
     is what Point-LIO takes "down" from, so it must match in all three directions.
  2  Point-LIO over time against the truth (the L2's true position): height, horizontal error and
     how far its "down" and its heading are off, densely around the take-off, and when each error
     first grows large. Both frames are matched while the drone stands before the take-off, so
     every later error shows as growth from zero.
  3  Point clouds: every 5th scan placed with the TRUE pose. If the sensor data are right, this map
     is sharp and its ground level and flat to a few centimetres. The scans are also placed with
     their stamps shifted: the sharpest map shows whether a scan's stamp is the moment it was taken.
     Point-LIO's own map (/cloud_registered) gets the same ground check. out/l2_maps.png shows both
     from above and from two sides. Also: where the drone itself shows up in the L2's view (what
     Point-LIO's blind zone must cover).
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src" / "aufdeckung_ros")]

from aufdeckung_ros.conversions import quat_to_matrix  # noqa: E402
from aufdeckung_ros.trajectory import align_yaw_translation  # noqa: E402

L2_IN_BODY_FRD = np.array([-0.08, 0.0, 0.10])  # l2_link pose in model.sdf, in body forward-right-down
EVERY_NTH_CLOUD = 5
SUMMARY: dict[str, float] = {}  # key numbers of a run, printed last on one line (scripts/lio_experiments.sh)
VOXEL_M = 0.25
DTYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def xyz_of(msg) -> np.ndarray:  # type: ignore[no-untyped-def]
    dt = np.dtype({"names": [f.name for f in msg.fields],
                   "formats": ["<" + DTYPES[f.datatype] for f in msg.fields],
                   "offsets": [f.offset for f in msg.fields], "itemsize": msg.point_step})
    arr = np.frombuffer(bytes(msg.data), dtype=dt, count=msg.width * msg.height)
    xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(float)
    return xyz[np.isfinite(xyz).all(axis=1)]


def stamp(msg) -> float:  # type: ignore[no-untyped-def]
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def read(path: Path) -> dict:
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    d: dict = {k: [] for k in ("clock", "pos", "att", "gt", "gyro", "acc", "cloud", "lio", "reg")}
    n_cloud = n_reg = 0
    with AnyReader([path], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        topics = {"/clock", "/drone/out/pos/ned", "/drone/out/attitude", "/drone/truth/odom", "/unilidar/imu",
                  "/unilidar/cloud", "/aft_mapped_to_init", "/cloud_registered"}
        conns = [c for c in reader.connections if c.topic in topics]
        for conn, t_ns, raw in reader.messages(connections=conns):
            wall = t_ns * 1e-9
            if conn.topic == "/unilidar/cloud":
                n_cloud += 1
                if n_cloud % EVERY_NTH_CLOUD:
                    continue
            if conn.topic == "/cloud_registered":
                n_reg += 1
                if n_reg % EVERY_NTH_CLOUD:
                    continue
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic == "/clock":
                d["clock"].append((wall, msg.clock.sec + msg.clock.nanosec * 1e-9))
            elif conn.topic == "/drone/out/pos/ned":
                p = msg.pose.position
                d["pos"].append((wall, p.x, p.y, p.z))
            elif conn.topic == "/drone/out/attitude":
                q = msg.quaternion
                d["att"].append((wall, q.w, q.x, q.y, q.z))
            elif conn.topic == "/drone/truth/odom":
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                d["gt"].append((stamp(msg), p.x, p.y, p.z, q.w, q.x, q.y, q.z))
            elif conn.topic == "/unilidar/imu":
                g = msg.angular_velocity
                d["gyro"].append((stamp(msg), g.x, g.y, g.z))
                a = msg.linear_acceleration
                d["acc"].append((stamp(msg), a.x, a.y, a.z))
            elif conn.topic == "/unilidar/cloud":
                d["cloud"].append((stamp(msg), xyz_of(msg)))
            elif conn.topic == "/aft_mapped_to_init":
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                d["lio"].append((stamp(msg), p.x, p.y, p.z, q.w, q.x, q.y, q.z))
            else:
                d["reg"].append(xyz_of(msg))
    for k, width in (("clock", 2), ("pos", 4), ("att", 5), ("gt", 8), ("gyro", 4), ("acc", 4), ("lio", 8)):
        d[k] = np.array(d[k], dtype=float).reshape(len(d[k]), width)  # also when a topic is missing
    return d


class Truth:
    """The true pose on simulation time: ENU position of the drone centre, body (FRD) -> NED rotation.
    From Gazebo (/drone/truth/odom: model frame, x forward, y left, z up, in the world's east-north-up)
    when recorded, else from PX4."""

    ENU_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    FLU_FRD = np.diag([1.0, -1.0, -1.0])

    def __init__(self, d: dict) -> None:
        self.pre = self.post = np.eye(3)  # rotation() = pre @ R(q) @ post
        if len(d["gt"]) > 1:
            gt = d["gt"]
            self.source = "Gazebo's real pose (/drone/truth/odom)"
            self.tp, self.ta = gt[:, 0].copy(), gt[:, 0].copy()
            self.enu = gt[:, 1:4].copy()
            self.pre, self.post = self.ENU_NED, self.FLU_FRD  # FLU -> ENU becomes FRD -> NED
            self.q = self._one_hemisphere(gt[:, 4:8].copy())
            return
        self.source = "PX4's estimate (/drone/out/pos/ned, /drone/out/attitude): its heading may be off"
        clock = d["clock"]

        def sim(wall: np.ndarray) -> np.ndarray:
            return np.interp(wall, clock[:, 0], clock[:, 1]) if len(clock) > 1 else wall

        self.tp = sim(d["pos"][:, 0])
        self.enu = np.column_stack([d["pos"][:, 2], d["pos"][:, 1], -d["pos"][:, 3]])
        self.ta = sim(d["att"][:, 0])
        self.q = self._one_hemisphere(d["att"][:, 1:5].copy())

    @staticmethod
    def _one_hemisphere(q: np.ndarray) -> np.ndarray:  # neighbours on the same side, for blending
        flip = np.cumsum(np.r_[False, np.sum(q[1:] * q[:-1], axis=1) < 0]) % 2 == 1
        q[flip] *= -1
        return q

    def delay(self, seconds: float) -> None:
        """The telemetry arrived ``seconds`` late: move its times back."""
        self.tp = self.tp - seconds
        self.ta = self.ta - seconds

    def position(self, t: np.ndarray) -> np.ndarray:
        return np.column_stack([np.interp(t, self.tp, self.enu[:, i]) for i in range(3)])

    def sensor(self, t: float) -> np.ndarray:
        """ENU position of the L2 (Point-LIO's IMU sits within 2 cm of it)."""
        return self.position(np.array([t]))[0] + ned_to_enu(self.rotation(t) @ L2_IN_BODY_FRD)

    def rotation(self, t: float) -> np.ndarray:
        i = int(np.clip(np.searchsorted(self.ta, t), 1, len(self.ta) - 1))
        a = float(np.clip((t - self.ta[i - 1]) / max(self.ta[i] - self.ta[i - 1], 1e-9), 0.0, 1.0))
        q = (1 - a) * self.q[i - 1] + a * self.q[i]
        return self.pre @ quat_to_matrix(tuple(q / np.linalg.norm(q))) @ self.post


def ned_to_enu(v: np.ndarray) -> np.ndarray:
    return np.array([v[1], v[0], -v[2]])


def check_imu(d: dict, truth: Truth) -> float:
    """Prints the comparison and returns the telemetry delay (s)."""
    print("== 1  IMU: L2 gyro against the turn rates of the true attitude (body axes FRD = L2 axes)")
    if len(truth.ta) < 10 or len(d["gyro"]) < 10:
        print("   not enough attitude or IMU data")
        return 0.0
    rots = [truth.pre @ quat_to_matrix(tuple(q)) @ truth.post for q in truth.q]
    rates, t_mid = [], []
    for k in range(len(rots) - 1):
        dt = truth.ta[k + 1] - truth.ta[k]
        if not 0.005 < dt < 0.2:
            continue
        dr = rots[k].T @ rots[k + 1]
        w = np.array([dr[2, 1] - dr[1, 2], dr[0, 2] - dr[2, 0], dr[1, 0] - dr[0, 1]]) / (2 * dt)
        rates.append(w)
        t_mid.append(0.5 * (truth.ta[k] + truth.ta[k + 1]))
    rates, t_mid = np.array(rates), np.array(t_mid)
    g = d["gyro"]
    best = None
    for shift in np.arange(-0.3, 0.301, 0.005):  # truth stamps are reception times: find their delay
        gi = np.column_stack([np.interp(t_mid + shift, g[:, 0], g[:, i]) for i in (1, 2, 3)])
        err = float(np.sqrt(np.mean(np.sum((gi - rates) ** 2, axis=1))))
        if best is None or err < best[0]:
            best = (err, shift, gi)
    assert best is not None
    err, shift, gi = best
    print(f"   {len(rates)} attitude steps; the truth arrives {-shift * 1000:.0f} ms after the L2 gyro; "
          f"then RMS difference {err:.3f} rad/s, true rates up to {np.abs(rates).max():.2f} rad/s")
    for i, axis in enumerate(("x forward", "y right", "z down")):
        c = np.corrcoef(rates[:, i], gi[:, i])[0, 1] if np.std(rates[:, i]) > 1e-6 else float("nan")
        print(f"   {axis:9s}: correlation {c:+.3f}, true std {np.std(rates[:, i]):.3f}, "
              f"gyro std {np.std(gi[:, i]):.3f} rad/s   (right: about +1 and equal stds)")
    return -float(shift)


def check_acc(d: dict, truth: Truth, t_off: float) -> None:
    """Accelerometer against the true acceleration, both in east-north-up and smoothed alike."""
    acc = d["acc"]
    if len(acc) < 100:
        return
    g_enu = np.array([0.0, 0.0, -9.81])
    rest = acc[acc[:, 0] < t_off - 1.0, 1:4]
    if len(rest) > 50:
        f = rest.mean(axis=0)
        t_rest = acc[acc[:, 0] < t_off - 1.0, 0]
        up = ned_to_enu(truth.rotation(float(t_rest.mean())) @ f)
        print(f"   accelerometer standing: {np.linalg.norm(f):.3f} m/s^2 (right: 9.81), points "
              f"{np.degrees(np.arccos(np.clip(up[2] / np.linalg.norm(up), -1, 1))):.2f} deg away from "
              f"true up (right: 0; Point-LIO takes its first \"down\" from this)")
    # 20 ms bins, turned to ENU with the true attitude, plus gravity: the IMU's acceleration
    step, h = 0.02, 0.3
    t0 = max(acc[0, 0], truth.tp[0], truth.ta[0]) + h
    t1 = min(acc[-1, 0], truth.tp[-1], truth.ta[-1]) - h
    if t1 - t0 < 10 * h:
        return
    edges = np.arange(t0 - h, t1 + h + step, step)
    idx = np.digitize(acc[:, 0], edges) - 1
    ok = (idx >= 0) & (idx < len(edges) - 1)
    n = np.bincount(idx[ok], minlength=len(edges) - 1)
    has = n > 0
    tb = 0.5 * (edges[:-1] + edges[1:])
    fb = np.column_stack([np.bincount(idx[ok], acc[ok, i], minlength=len(edges) - 1) for i in (1, 2, 3)])
    fb = fb[has] / n[has, None]
    a_imu = np.array([ned_to_enu(truth.rotation(float(t)) @ f) for t, f in zip(tb[has], fb)]) + g_enu
    a_imu = np.column_stack([np.interp(tb, tb[has], a_imu[:, i]) for i in range(3)])
    # The true acceleration as a second difference over +-h is the acceleration averaged with a
    # triangle of half-width h: smooth the IMU's the same way.
    k = np.arange(-round(h / step), round(h / step) + 1)
    w = (h - np.abs(k * step)) / h
    w /= w.sum()
    a_imu = np.column_stack([np.convolve(a_imu[:, i], w, mode="same") for i in range(3)])
    t = np.arange(t0 + h, t1 - h, 0.1)
    a_imu = np.column_stack([np.interp(t, tb, a_imu[:, i]) for i in range(3)])
    a_true = (truth.position(t + h) - 2 * truth.position(t) + truth.position(t - h)) / h**2
    fly = t > t_off
    if fly.sum() < 20:
        return
    print(f"   accelerometer in flight ({fly.sum()} points, smoothed over {2 * h:.1f} s; true acceleration "
          f"from the true position, of the drone's centre):")
    for i, axis in enumerate(("east", "north", "up")):
        tr, im = a_true[fly, i], a_imu[fly, i]
        c = np.corrcoef(tr, im)[0, 1] if np.std(tr) > 1e-6 else float("nan")
        print(f"   {axis:5s}: correlation {c:+.3f}, true std {np.std(tr):.2f}, IMU std {np.std(im):.2f}, "
              f"mean difference {np.mean(im - tr):+.3f} m/s^2   (right: about +1, equal stds, about 0)")


def ground_plane(pts: np.ndarray) -> tuple[float, float, float, int]:
    """Robust plane z = a x + b y + c through the lowest large surface: tilt (deg), height at the
    centre of the points (m), spread (m) and inlier count."""
    if len(pts) < 50:
        return float("nan"), float("nan"), float("nan"), 0
    sel = pts[:, 2] <= np.percentile(pts[:, 2], 30)
    for tol in (1.0, 0.5, 0.25, 0.15):
        a_mat = np.column_stack([pts[sel, 0], pts[sel, 1], np.ones(sel.sum())])
        coef, *_ = np.linalg.lstsq(a_mat, pts[sel, 2], rcond=None)
        resid = pts[:, 2] - (coef[0] * pts[:, 0] + coef[1] * pts[:, 1] + coef[2])
        sel = np.abs(resid) < tol
        if sel.sum() < 50:
            break
    centre = pts[:, :2].mean(axis=0)
    height = coef[0] * centre[0] + coef[1] * centre[1] + coef[2]
    tilt = float(np.degrees(np.arctan(np.hypot(coef[0], coef[1]))))
    return tilt, float(height), float(np.std(resid[sel])), int(sel.sum())


def voxel(pts: np.ndarray, size: float = VOXEL_M) -> np.ndarray:
    if len(pts) == 0:
        return pts
    _, idx = np.unique(np.floor(pts / size).astype(np.int64), axis=0, return_index=True)
    return pts[idx]


def place(clouds: list, truth: Truth, offset: float = 0.0) -> np.ndarray:
    """Scans (sensor frame) placed with the true pose at stamp + offset, ENU."""
    out = []
    for t, xyz in clouds:
        xyz = xyz[np.linalg.norm(xyz, axis=1) > 0.5]  # Point-LIO's blind zone: the drone itself
        ned = (xyz + L2_IN_BODY_FRD) @ truth.rotation(t + offset).T
        out.append(np.column_stack([ned[:, 1], ned[:, 0], -ned[:, 2]]) + truth.position(np.array([t + offset]))[0])
    return np.vstack(out) if out else np.zeros((0, 3))


def check_clouds(d: dict, truth: Truth, yaw: float, shift: np.ndarray, t_off: float, plot: Path,
                 quick: bool = False) -> None:
    print("== 3  point clouds placed with the true pose, and Point-LIO's own map")
    clouds = [(t, xyz) for t, xyz in d["cloud"] if truth.tp[0] + 0.2 <= t <= truth.tp[-1] - 0.2 and len(xyz)]
    flying = [c for c in clouds if c[0] > t_off + 5.0][::2]
    best = 0.0
    if len(flying) > 20 and not quick:
        sizes = {off: len(voxel(place(flying, truth, off))) for off in (-0.1, -0.05, -0.025, 0.0, 0.025, 0.05, 0.1)}
        best = min(sizes, key=lambda k: sizes[k])
        print("   sharpness of the in-flight map against a shift of the scan stamps (fewer voxels = sharper):")
        print("   " + ", ".join(f"{1000 * k:+.0f} ms: {v}" for k, v in sizes.items()))
        print(f"   sharpest at {1000 * best:+.0f} ms (right: 0 ms, the stamp is when the scan was taken)")
    true_pts = voxel(place(clouds, truth, best))
    if not quick:
        self_hits([xyz for t, xyz in clouds if truth.position(np.array([t]))[0, 2] > 3.0])
    rot = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
    lio_pts = voxel(np.vstack(d["reg"]) @ rot.T + shift) if d["reg"] else np.zeros((0, 3))
    for name, pts in (("true pose ", true_pts), ("Point-LIO ", lio_pts)):
        tilt, height, spread, n = ground_plane(pts)
        print(f"   {name}: {len(pts):7d} voxels of {VOXEL_M} m; ground plane tilted {tilt:5.1f} deg, "
              f"{100 * spread:4.1f} cm thick, at {height:+.2f} m ({n} voxels)")
        if name.startswith("Point-LIO") and n:
            SUMMARY["map_ground_tilt"], SUMMARY["map_ground_height"] = tilt, height
    print("   (sensor data right: true-pose ground about 0 deg and a few cm thick; Point-LIO right: the same)")
    _plot_maps(true_pts, lio_pts, plot)


def _plot_maps(true_pts: np.ndarray, lio_pts: np.ndarray, out: Path) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, axes = plt.subplots(2, 3, figsize=(18, 10))
    for row, (name, pts) in enumerate((("placed with the true pose", true_pts), ("Point-LIO's map", lio_pts))):
        if len(pts) == 0:
            continue
        order = np.argsort(pts[:, 2])
        p = pts[order]
        kw = {"c": p[:, 2], "cmap": "turbo", "vmin": -1.0, "vmax": 13.0, "s": 0.3, "linewidths": 0}
        axes[row, 0].scatter(p[:, 0], p[:, 1], **kw)
        axes[row, 0].set(title=f"{name}: from above", xlabel="east [m]", ylabel="north [m]", aspect="equal")
        axes[row, 1].scatter(p[:, 0], p[:, 2], **kw)
        axes[row, 1].set(title=f"{name}: from the south", xlabel="east [m]", ylabel="up [m]", aspect="equal")
        sc = axes[row, 2].scatter(p[:, 1], p[:, 2], **kw)
        axes[row, 2].set(title=f"{name}: from the east", xlabel="north [m]", ylabel="up [m]", aspect="equal")
        for ax in axes[row, 1:]:
            ax.set_ylim(-15, 17)
        fig.colorbar(sc, ax=axes[row, 2], label="height [m]")
    out.parent.mkdir(exist_ok=True)
    fig.savefig(out, dpi=110, bbox_inches="tight")
    print(f"   saved {out}")


def take_off(truth: Truth) -> float:
    """Lift-off: the first time the drone is 0.15 m above where it stood 1 to 3 s before (the
    height may drift while the drone stands, so not against the start of the recording)."""
    for i in range(len(truth.tp)):
        before = (truth.tp > truth.tp[i] - 3.0) & (truth.tp < truth.tp[i] - 1.0)
        if before.sum() >= 5 and truth.enu[i, 2] > np.median(truth.enu[before, 2]) + 0.15:
            return float(truth.tp[i])
    return float(truth.tp[0])


def self_hits(scans: list[np.ndarray]) -> None:
    """The drone's own body in the L2's view: points at the same place on the drone in many scans
    (in flight, so the ground is far). Point-LIO's blind zone must reach past them: else they look
    like a landmark that moves along, and pull its estimate back with every scan."""
    if len(scans) < 10:
        return
    cell = 0.1

    def keys(xyz: np.ndarray) -> np.ndarray:
        k = np.floor(xyz[np.linalg.norm(xyz, axis=1) < 3.0] / cell).astype(np.int64) + 100
        return (k[:, 0] * 256 + k[:, 1]) * 256 + k[:, 2]

    seen: dict[int, int] = {}
    for xyz in scans:
        for k in np.unique(keys(xyz)).tolist():
            seen[k] = seen.get(k, 0) + 1
    body = np.array([k for k, n in seen.items() if n >= 0.3 * len(scans)], dtype=np.int64)
    r = np.concatenate([np.linalg.norm(xyz[np.linalg.norm(xyz, axis=1) < 3.0][np.isin(keys(xyz), body)], axis=1)
                        for xyz in scans])
    n = len(scans)
    if not len(r):
        print(f"   the drone itself: not in view ({n} scans above 3 m)")
        return
    bins = [(0.0, 0.3), (0.3, 0.5), (0.5, 0.7), (0.7, 1.0), (1.0, 3.0)]
    counts = ", ".join(f"{a}-{b} m: {np.sum((r >= a) & (r < b)) / n:.0f}" for a, b in bins)
    print(f"   the drone itself (same 10 cm cell on the drone in at least 30 % of {n} scans above 3 m): "
          f"{len(r) / n:.0f} points per scan, farthest {r.max():.2f} m; per scan by range: {counts}")
    print(f"   (Point-LIO ignores points closer than its blind zone, 0.5 m: right if none are beyond it)")


def check_lio(d: dict, truth: Truth, t_off: float) -> tuple[float, np.ndarray]:
    print("== 2  Point-LIO against the truth over time")
    lio = d["lio"]
    if len(lio) < 3:
        print("   no Point-LIO poses")
        return 0.0, np.zeros(3)
    # The frames differ by a turn about the vertical and a shift: match them while the drone stands
    # before the take-off (else fit them over the first 20 s); later errors then show as growth.
    inside = (lio[:, 0] >= truth.tp[0]) & (lio[:, 0] <= truth.tp[-1])
    rest = inside & (lio[:, 0] < t_off - 0.5) & (lio[:, 0] > lio[0, 0] + 1.0)
    if rest.sum() >= 5:  # the heading of both frames' "forward" and the position while standing
        diffs = []
        for row in lio[rest]:
            f_lio = quat_to_matrix(tuple(row[4:8]))[:, 0]
            f_true = ned_to_enu(truth.rotation(row[0])[:, 0])
            diffs.append(np.arctan2(f_true[1], f_true[0]) - np.arctan2(f_lio[1], f_lio[0]))
        yaw = float(np.angle(np.mean(np.exp(1j * np.array(diffs)))))
        rot = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        shift = np.mean([truth.sensor(row[0]) - rot @ row[1:4] for row in lio[rest]], axis=0)
        how = f"matched on the {rest.sum()} poses before the take-off"
    else:
        early = inside & (lio[:, 0] < t_off + 20.0)
        if early.sum() < 3:
            early = inside
        a = align_yaw_translation(lio[early, 1:4], np.array([truth.sensor(t) for t in lio[early, 0]]))
        yaw = np.radians(a.yaw_deg)
        rot = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])
        shift = np.array(a.shift)
        how = "fitted on the first 20 s (too few poses before the take-off)"
    print(f"   take-off at {t_off - lio[0, 0]:.1f} s after Point-LIO's first pose; frames {how}: "
          f"turned {np.degrees(yaw):+.1f} deg")
    print("     t[s]   true E      N      U |  LIO E      N      U | horiz  height | down  heading err"
          " | true speed  tilt")
    rows = list(np.arange(-2.0, 20.0, 2.0)) + list(np.arange(20.0, 60.0, 10.0)) + \
        list(np.arange(60.0, lio[-1, 0] - t_off, 30.0))
    first: dict[str, float] = {}
    t_all = lio[:, 0]
    errs = []  # t, true up, horizontal, height, down, heading
    for k in range(len(lio)):
        t = t_all[k]
        if t < t_off - 2.0 or t > truth.tp[-1]:
            continue
        e = _errors(lio[k], truth, rot, shift)
        errs.append((t, e[0][2], e[2], e[3], e[4], e[5]))
        for key, lim in (("horizontal error > 0.5 m", 0.5), ("height error > 0.5 m", 0.5),
                         ("down off by > 2 deg", 2.0)):
            val = {"horizontal error > 0.5 m": e[2], "height error > 0.5 m": abs(e[3]),
                   "down off by > 2 deg": e[4]}[key]
            if key not in first and val > lim:
                first[key] = t - t_off
        if rows and t >= t_off + rows[0]:
            rows.pop(0)
            p_true, p_lio = e[0], e[1]
            v = np.diff(truth.position(np.array([t - 0.25, t + 0.25])), axis=0)[0] / 0.5
            tilt = np.degrees(np.arccos(np.clip(truth.rotation(t)[2, 2], -1.0, 1.0)))
            print(f"   {t - t_off:6.1f} {p_true[0]:7.2f} {p_true[1]:6.2f} {p_true[2]:6.2f} | "
                  f"{p_lio[0]:6.2f} {p_lio[1]:6.2f} {p_lio[2]:6.2f} | {e[2]:5.2f} {e[3]:+6.2f}  | "
                  f"{e[4]:5.1f} {e[5]:+6.1f} deg | {np.linalg.norm(v):4.1f} m/s {tilt:5.1f} deg")
    for key in ("horizontal error > 0.5 m", "height error > 0.5 m", "down off by > 2 deg"):
        when = f"{first[key]:.1f} s after take-off" if key in first else "never"
        print(f"   first {key}: {when}")
    _summarise(np.array(errs), t_off)
    return float(yaw), shift


def check_heading(d: dict, truth: Truth, yaw: float, t_off: float) -> None:
    """Who turned: the L2 gyro, integrated from 2 s before the take-off, is the reference for heading
    changes (simulated: no bias, white noise only, under 0.2 deg in 5 min). The truth's attitude comes from
    its own sensors and estimator, Point-LIO's from the L2; a heading error between the two shows here
    as the one that leaves the gyro."""
    print("== 2b  Heading changes since 2 s before the take-off: the L2 gyro against the truth and Point-LIO")
    g, lio = d["gyro"], d["lio"]
    t0 = t_off - 2.0
    if len(g) < 100 or len(lio) < 3 or g[0, 0] > t0:
        print("   not enough gyro or Point-LIO data")
        return
    rot = np.array([[np.cos(yaw), -np.sin(yaw), 0], [np.sin(yaw), np.cos(yaw), 0], [0, 0, 1]])

    def heading(r_enu_fwd: np.ndarray) -> float:
        return float(np.degrees(np.arctan2(r_enu_fwd[1], r_enu_fwd[0])))

    def wrap(a: float) -> float:
        return (a + 180.0) % 360.0 - 180.0

    def lio_heading(t: float) -> float:
        k = int(np.clip(np.searchsorted(lio[:, 0], t), 0, len(lio) - 1))
        return heading((rot @ quat_to_matrix(tuple(lio[k, 4:8])))[:, 0])

    k0 = int(np.searchsorted(g[:, 0], t0))
    r = truth.rotation(g[k0, 0])  # body FRD -> NED; only changes from here on count
    h0 = {"gyro": heading(ned_to_enu(r[:, 0])), "truth": heading(ned_to_enu(r[:, 0])),
          "lio": lio_heading(g[k0, 0])}
    rows = list(np.arange(-1.75, 3.01, 0.25)) + list(np.arange(4.0, 20.0, 2.0)) + \
        list(np.arange(20.0, 60.0, 10.0)) + list(np.arange(60.0, g[-1, 0] - t_off, 30.0))  # dense at lift-off
    print("     t[s] | gyro turned | turn rate  | truth minus gyro | Point-LIO minus gyro")
    devs: list[tuple[float, float]] = []
    for k in range(k0 + 1, len(g)):
        dt = g[k, 0] - g[k - 1, 0]
        if not 0.0 < dt < 0.1:
            continue
        w = 0.5 * (g[k, 1:4] + g[k - 1, 1:4]) * dt  # rotation vector in the body frame
        a = float(np.linalg.norm(w))
        if a > 1e-12:
            kx = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]]) / a
            r = r @ (np.eye(3) + np.sin(a) * kx + (1 - np.cos(a)) * kx @ kx)
        t = g[k, 0]
        if t > truth.ta[-1] or t > lio[-1, 0]:
            break
        if rows and t >= t_off + rows[0]:
            rows.pop(0)
            turned = wrap(heading(ned_to_enu(r[:, 0])) - h0["gyro"])
            tru = wrap(wrap(heading(ned_to_enu(truth.rotation(t)[:, 0])) - h0["truth"]) - turned)
            lio_d = wrap(wrap(lio_heading(t) - h0["lio"]) - turned)
            devs.append((tru, lio_d))
            rate = -float(np.degrees((r @ g[k, 1:4])[2]))  # about the vertical, counterclockwise as the headings
            print(f"   {t - t_off:6.2f} | {turned:+8.1f} deg | {rate:+6.1f} d/s | {tru:+9.1f} deg     | "
                  f"{lio_d:+9.1f} deg")
    if devs:
        tru_med, lio_med = (float(np.median(np.abs(col))) for col in zip(*devs, strict=True))
        SUMMARY["heading_truth_vs_gyro_med"], SUMMARY["heading_lio_vs_gyro_med"] = tru_med, lio_med
        print(f"   median off the gyro: truth {tru_med:.1f} deg, Point-LIO {lio_med:.1f} deg "
              "(the one far from 0 has the heading error)")


def _summarise(errs: np.ndarray, t_off: float) -> None:
    """Climb end (95 % of the first 30 s' height), the flight (take-off to landing) and the end."""
    if len(errs) < 10:
        return
    t, up = errs[:, 0], errs[:, 1]
    first = (t >= t_off) & (t <= t_off + 30.0)
    if first.any():
        top = up[first].max()
        i = int(np.flatnonzero(first & (up >= up[first].min() + 0.95 * (top - up[first].min())))[0])
        SUMMARY["climb_height_err"], SUMMARY["climb_down_err"] = errs[i, 3], errs[i, 4]
    rest_up = np.median(up[t < t_off]) if (t < t_off).any() else up.min()
    flying = (t >= t_off) & (up > rest_up + 0.5)
    if flying.any():
        fl = errs[(t >= t_off) & (t <= t[flying].max())]
        SUMMARY["flight_down_med"] = float(np.median(fl[:, 4]))
        SUMMARY["flight_heading_med"] = float(np.median(np.abs(fl[:, 5])))
        SUMMARY["flight_horiz_med"] = float(np.median(fl[:, 2]))
        SUMMARY["flight_height_med"] = float(np.median(np.abs(fl[:, 3])))
    SUMMARY["end_horiz"], SUMMARY["end_height"] = errs[-1, 2], errs[-1, 3]


def _errors(row: np.ndarray, truth: Truth, rot: np.ndarray, shift: np.ndarray) -> tuple:  # type: ignore[type-arg]
    t = row[0]
    p_true = truth.sensor(t)
    p_lio = rot @ row[1:4] + shift
    r_lio = rot @ quat_to_matrix(tuple(row[4:8]))  # L2 (= body FRD) axes in the fitted ENU frame
    r_true = truth.rotation(t)
    down_lio, down_true = r_lio[:, 2], ned_to_enu(r_true[:, 2])
    down_err = float(np.degrees(np.arccos(np.clip(down_lio @ down_true, -1.0, 1.0))))
    fwd_lio, fwd_true = r_lio[:, 0], ned_to_enu(r_true[:, 0])
    head_err = float(np.degrees(np.arctan2(fwd_lio[1], fwd_lio[0]) - np.arctan2(fwd_true[1], fwd_true[0])))
    head_err = (head_err + 180.0) % 360.0 - 180.0
    horiz = float(np.hypot(*(p_lio[:2] - p_true[:2])))
    return p_true, p_lio, horiz, float(p_lio[2] - p_true[2]), down_err, head_err


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("bag", type=Path)
    ap.add_argument("--plot", type=Path, default=REPO / "out" / "l2_maps.png")
    ap.add_argument("--lio", type=Path, help="take Point-LIO's output from this bag (scripts/lio_replay.sh)")
    ap.add_argument("--quick", action="store_true",
                    help="skip the parts that depend on the sensor data only (stamp sharpness, drone in view)")
    args = ap.parse_args()
    d = read(args.bag)
    if args.lio:
        other = read(args.lio)
        d["lio"], d["reg"] = other["lio"], other["reg"]
        print(f"Point-LIO from {args.lio}")
    if len(d["gt"]) < 2 and (len(d["pos"]) < 2 or len(d["att"]) < 2):
        print("no /drone/truth/odom, nor /drone/out/pos/ned and /drone/out/attitude, in the recording")
        return 1
    truth = Truth(d)
    print(f"truth: {truth.source}")
    truth.delay(check_imu(d, truth))
    t_off = take_off(truth)
    check_acc(d, truth, t_off)
    yaw, shift = check_lio(d, truth, t_off)
    check_heading(d, truth, yaw, t_off)
    check_clouds(d, truth, yaw, shift, t_off, args.plot, args.quick)
    print("summary: " + " ".join(f"{k}={v:.2f}" for k, v in SUMMARY.items()))
    return 0


if __name__ == "__main__":
    sys.exit(main())
