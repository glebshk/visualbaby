#!/usr/bin/env python3
"""Count the dolls of a recorded camera-drone flight and score the count against the arena.

    python3 scripts/count_dolls.py bags/NAME                       # Gazebo's perfect boxes, true pose
    python3 scripts/count_dolls.py bags/NAME --pose ardupilot      # the pose the drone itself estimates
    python3 scripts/count_dolls.py bags/NAME --boxes yolo          # the YOLO detector's boxes
    python3 scripts/count_dolls.py bags/NAME --time-offset 0.1     # as if images were stamped 100 ms late
    python3 scripts/count_dolls.py bags/NAME --surface flat        # everything on flat ground

With decoys in the arena (launch ... --decoys N; their list is bags/NAME_decoys.yaml) it also says
which decoys were taken for a doll: in single images (sightings) and as counted dolls.

Needs no ROS (pip install rosbags). Record with
``./scripts/launch-sim-aufdeckung.sh <preset> <seed> plan-only --ardupilot --dolls --record NAME``
(add ``--yolo WEIGHTS`` for the detector). Each box centre becomes a ray from the camera through the
pixel (aufdeckung.vision.georef), turned by the pose at the image's time stamp and cut at the doll's
mid-height above the surface below it: by default the arena's ground, roofs and decks
(aufdeckung.vision.surface), standing in for the LiDAR drone's map. Sightings closer than --gate
metres become one doll once seen --min-hits times (aufdeckung.vision.counting). The truth is the
arena next to the bag (bags/NAME_scenario.yaml): every target is a doll. Saves out/NAME_dolls.png.

What it does not test: boxes from Gazebo are perfect, so the numbers with --boxes gazebo are the
georeferencing and counting alone, not a detector; and the arena's surface is exact, where a LiDAR
map is off by centimetres and misses what it never scanned.
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "aufdeckung" / "src")]

from aufdeckung.config import ArenaConfig  # noqa: E402
from aufdeckung.mapping.grid import GridSpec  # noqa: E402
from aufdeckung.scenario.decoys import load_decoys  # noqa: E402
from aufdeckung.scenario.io import load_scenario  # noqa: E402
from aufdeckung.vision.counting import Counter, Sighting, score  # noqa: E402
from aufdeckung.vision.georef import Camera, Intrinsics, Mount, locate, near_edge, quat_to_matrix  # noqa: E402
from aufdeckung.vision.poses import PoseTrack, frd_ned_to_flu_enu, matrix_to_quat, ned_to_enu, yaw_of  # noqa: E402
from aufdeckung.vision.surface import Surface  # noqa: E402

BOX_TOPICS = {"gazebo": "/camera/front/boxes", "yolo": "/camera/front/detections"}
# What a doll is called: Gazebo's label of simulation/doll (decoys have 2); the YOLO class name
DOLL_CLASSES = {"gazebo": "1", "yolo": "doll,baby"}
# simulation/kameradrohne/model.sdf: camera_link 0.1 m ahead, 5 cm below the body, pitched 45 deg down
MOUNT = Mount.pitched(0.1, 0.0, -0.05, math.radians(45.0))
HFOV, WIDTH, HEIGHT = 0.8954, 1920, 1200
DOLL_HEIGHT = 0.33  # simulation/doll

# vision_msgs (Humble, 4.x) is not in rosbags' built-in types: the definitions as
# `ros2 interface show` gives them.
VISION_MSGS = {
    "vision_msgs/msg/Point2D": "float64 x\nfloat64 y\n",
    "vision_msgs/msg/Pose2D": "vision_msgs/Point2D position\nfloat64 theta\n",
    "vision_msgs/msg/BoundingBox2D": "vision_msgs/Pose2D center\nfloat64 size_x\nfloat64 size_y\n",
    "vision_msgs/msg/ObjectHypothesis": "string class_id\nfloat64 score\n",
    "vision_msgs/msg/ObjectHypothesisWithPose": "vision_msgs/ObjectHypothesis hypothesis\n"
                                                "geometry_msgs/PoseWithCovariance pose\n",
    "vision_msgs/msg/Detection2D": "std_msgs/Header header\nvision_msgs/ObjectHypothesisWithPose[] results\n"
                                   "vision_msgs/BoundingBox2D bbox\nstring id\n",
    "vision_msgs/msg/Detection2DArray": "std_msgs/Header header\nvision_msgs/Detection2D[] detections\n",
}


def stamp(msg) -> float:  # type: ignore[no-untyped-def]
    return float(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)


def read(path: Path, box_topic: str) -> dict:
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_types_from_msg, get_typestore

    store = get_typestore(Stores.ROS2_HUMBLE)
    types: dict = {}
    for name, text in VISION_MSGS.items():
        types.update(get_types_from_msg(text, name))
    store.register(types)
    d: dict = {"boxes": [], "info": None, "gt": [], "pos": [], "att": [], "clock": []}
    topics = {box_topic, "/camera/front/camera_info", "/drone/truth/odom", "/drone/out/pos/ned",
              "/drone/out/attitude", "/clock"}
    with AnyReader([path], default_typestore=store) as reader:
        conns = [c for c in reader.connections if c.topic in topics]
        for conn, t_ns, raw in reader.messages(connections=conns):
            if conn.topic == "/camera/front/camera_info" and d["info"] is not None:
                continue
            msg = reader.deserialize(raw, conn.msgtype)
            wall = t_ns * 1e-9
            if conn.topic == box_topic:
                for det in msg.detections:
                    b = det.bbox
                    best = max(det.results, key=lambda r: r.hypothesis.score, default=None)
                    conf = float(best.hypothesis.score) if best is not None else 1.0
                    cls = str(best.hypothesis.class_id) if best is not None else ""
                    d["boxes"].append((stamp(msg), b.center.position.x, b.center.position.y,
                                       b.size_x, b.size_y, conf if conf > 0 else 1.0, cls))
            elif conn.topic == "/camera/front/camera_info":
                k = msg.k
                d["info"] = Intrinsics(float(k[0]), float(k[4]), float(k[2]), float(k[5]),
                                       int(msg.width), int(msg.height))
            elif conn.topic == "/drone/truth/odom":
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                d["gt"].append((stamp(msg), p.x, p.y, p.z, q.w, q.x, q.y, q.z))
            elif conn.topic == "/drone/out/pos/ned":
                p = msg.pose.position
                d["pos"].append((wall, p.x, p.y, p.z))
            elif conn.topic == "/drone/out/attitude":
                q = msg.quaternion
                d["att"].append((wall, q.w, q.x, q.y, q.z))
            else:
                d["clock"].append((wall, msg.clock.sec + msg.clock.nanosec * 1e-9))
    return d


def track_of(d: dict, source: str, home: tuple[float, float]) -> PoseTrack:
    if source == "truth":
        gt = np.array(d["gt"])
        if not len(gt):
            sys.exit("no /drone/truth/odom in the bag: use --pose ardupilot")
        return PoseTrack(gt[:, 0], gt[:, 1:4], gt[:, 4:8])
    # ArduPilot's pose is stamped on arrival (wall clock); /clock maps that to simulation time.
    if not d["pos"] or not d["att"] or not d["clock"]:
        sys.exit("ArduPilot's pose or /clock is missing from the bag")
    clock = np.array(d["clock"])
    pos, att = np.array(d["pos"]), np.array(d["att"])
    t_att = np.interp(att[:, 0], clock[:, 0], clock[:, 1])
    t_pos = np.interp(pos[:, 0], clock[:, 0], clock[:, 1])
    # positions at the attitude times, so one track holds both
    p = np.stack([np.interp(t_att, t_pos, pos[:, i]) for i in (1, 2, 3)], axis=1)
    enu = np.array([ned_to_enu(*row) + np.array([home[0], home[1], 0.0]) for row in p])
    quats = np.array([matrix_to_quat(frd_ned_to_flu_enu(quat_to_matrix(*row))) for row in att[:, 1:5]])
    return PoseTrack(t_att, enu, quats)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag", type=Path)
    ap.add_argument("--boxes", choices=sorted(BOX_TOPICS), default="gazebo")
    ap.add_argument("--pose", choices=("truth", "ardupilot"), default="truth")
    ap.add_argument("--classes", default=None,
                    help="comma list of box classes that are dolls (default: gazebo 1, yolo doll,baby)")
    ap.add_argument("--surface", choices=("arena", "flat"), default="arena",
                    help="what the dolls stand on: the arena's ground, roofs and decks, or flat ground")
    ap.add_argument("--time-offset", type=float, default=0.0, help="s added to each image stamp (sync error)")
    ap.add_argument("--max-turn", type=float, default=20.0,
                    help="deg/s: frames taken while turning faster are ignored (a time error turns into "
                         "a heading error there)")
    ap.add_argument("--edge", type=float, default=0.3,
                    help="m: sightings whose ray passed this close above something, or that sit this close "
                         "to a roof's far edge, are ignored (a slightly wrong ray falls off a roof onto the "
                         "ground metres away); 0: off")
    ap.add_argument("--gate", type=float, default=1.0, help="m: sightings this close are one doll")
    ap.add_argument("--min-hits", type=int, default=3, help="sightings a doll needs to count")
    ap.add_argument("--min-box", type=float, default=12.0, help="px: smaller boxes are ignored")
    ap.add_argument("--max-range", type=float, default=30.0, help="m from the camera: farther is ignored")
    ap.add_argument("--match", type=float, default=1.5, help="m: a found doll this close to a true one is it")
    ap.add_argument("--plot", type=Path, default=None)
    args = ap.parse_args()

    sc = load_scenario(args.bag.parent / f"{args.bag.name}_scenario.yaml")
    truth = [(t.x, t.y) for t in sc.targets]
    decoys_file = args.bag.parent / f"{args.bag.name}_decoys.yaml"
    decoys = load_decoys(decoys_file) if decoys_file.exists() else []
    doll_classes = set((args.classes or DOLL_CLASSES[args.boxes]).split(","))
    d = read(args.bag, BOX_TOPICS[args.boxes])
    intr = d["info"] or Intrinsics.from_hfov(WIDTH, HEIGHT, HFOV)
    camera = Camera(intr, MOUNT)
    track = track_of(d, args.pose, (float(sc.start[0]), float(sc.start[1])))
    surface = None
    if args.surface == "arena":
        surface = Surface.from_shapes(sc.obstacles, GridSpec.for_arena(ArenaConfig(), 0.05))

    counter = Counter(gate=args.gate, min_hits=args.min_hits)
    used = edge = small = nopose = far = turning = step = other = 0
    classes: dict[str, int] = {}
    sightings: list[Sighting] = []
    for t, u, v, w, h, conf, cls in d["boxes"]:
        classes[cls] = classes.get(cls, 0) + 1
        if cls not in doll_classes:
            other += 1
            continue
        if min(w, h) < args.min_box:
            small += 1
            continue
        if u - w / 2 < 2 or v - h / 2 < 2 or u + w / 2 > intr.width - 2 or v + h / 2 > intr.height - 2:
            edge += 1  # cut by the image border: its centre is not the doll's
            continue
        pose = track.at(t + args.time_offset)
        before, after = track.at(t + args.time_offset - 0.1), track.at(t + args.time_offset + 0.1)
        if pose is None or before is None or after is None:
            nopose += 1
            continue
        turn = (yaw_of(after[1]) - yaw_of(before[1]) + math.pi) % (2 * math.pi) - math.pi
        if abs(math.degrees(turn)) / 0.2 > args.max_turn:
            turning += 1
            continue
        p = locate(camera, u, v, pose[0], pose[1], object_height=DOLL_HEIGHT, max_range=args.max_range,
                   surface=surface)
        if p is None:
            far += 1
            continue
        if surface is not None and args.edge > 0:
            origin, direction = camera.ray(u, v, pose[0], pose[1])
            if near_edge(origin, direction, p, surface, DOLL_HEIGHT / 2, args.edge):
                step += 1
                continue
        s = Sighting(t, float(p[0]), float(p[1]), conf)
        sightings.append(s)
        counter.add(s)
        used += 1
    found = counter.objects()
    sc_ = score([(f.x, f.y) for f in found], truth, radius=args.match)
    seen = {j for j, (tx, ty) in enumerate(truth)
            if any(math.hypot(s.x - tx, s.y - ty) <= args.match for s in sightings)}

    print(f"bag {args.bag.name}: boxes {args.boxes}, pose {args.pose}, surface {args.surface}, "
          f"time offset {args.time_offset:+.3f} s")
    print("box classes: " + ", ".join(f"{k or '(none)'} {n}" for k, n in sorted(classes.items()))
          + f"; dolls are {','.join(sorted(doll_classes))}")
    print(f"boxes: {len(d['boxes'])} in total, {used} used; left out: {other} not a doll, "
          f"{small} smaller than {args.min_box:g} px, "
          f"{edge} cut by the image border, {nopose} without a pose, {turning} turning faster than "
          f"{args.max_turn:g} deg/s, {far} beyond {args.max_range:g} m, {step} at an edge")
    print(f"dolls: {len(truth)} in the arena, {len(found)} counted, {len(sc_.pairs)} right, "
          f"{len(sc_.false)} false, {len(sc_.missed)} missed")
    if sc_.errors:
        e = np.array(sc_.errors)
        print(f"position error of the right ones: median {np.median(e):.2f} m, max {e.max():.2f} m")
    for j in sc_.missed:
        z = sc.targets[j].z
        why = ("sighted, but too few times" if j in seen else f"no sighting within {args.match:g} m") + (
            f"; stands at z = {z:.1f} m" if z > 0.05 else "")
        print(f"  missed {sc.targets[j].name or j} at ({truth[j][0]:.1f}, {truth[j][1]:.1f}): {why}")
    for i in sc_.false:
        f = found[i]
        near = [dc for dc in decoys if math.hypot(dc.x - f.x, dc.y - f.y) <= args.match]
        on = f" on the decoy {near[0].kind}" if near else ""
        print(f"  false doll at ({f.x:.1f}, {f.y:.1f}){on}: {f.hits} sightings")
    if decoys:
        print(f"decoys: {len(decoys)}; sightings of a 'doll' within {args.match:g} m of each:")
        for dc in decoys:
            n = sum(math.hypot(s.x - dc.x, s.y - dc.y) <= args.match for s in sightings)
            counted = any(math.hypot(found[i].x - dc.x, found[i].y - dc.y) <= args.match for i in sc_.false)
            print(f"  {dc.kind:<14} at ({dc.x:5.1f}, {dc.y:5.1f}): {n:3d} sightings"
                  + (", counted as a doll" if counted else ""))
    firsts = sorted(found[i].first_t for i, _, _ in sc_.pairs)
    if firsts and d["boxes"]:
        t0 = min(b[0] for b in d["boxes"])
        print("right dolls first seen (s after the first box): "
              + ", ".join(f"{n + 1}@{t - t0:.0f}" for n, t in enumerate(firsts)))

    out = args.plot or REPO / "out" / f"{args.bag.name}_dolls.png"
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return
    fig, ax = plt.subplots(figsize=(8, 8))
    if sightings:
        sx, sy = zip(*((s.x, s.y) for s in sightings), strict=True)
        ax.scatter(sx, sy, s=3, c="0.6", label="sightings")
    ax.scatter(*zip(*truth, strict=True), s=120, facecolors="none", edgecolors="g", label="true dolls")
    if found:
        ax.scatter([f.x for f in found], [f.y for f in found], marker="x", c="r", s=60, label="counted")
    if decoys:
        ax.scatter([dc.x for dc in decoys], [dc.y for dc in decoys], marker="s", s=60, facecolors="none",
                   edgecolors="tab:purple", label="decoys")
    ax.set_aspect("equal")
    ax.legend(loc="upper right")
    ax.set_title(f"{args.bag.name}: {len(found)} counted of {len(truth)}, "
                 f"pose {args.pose}, boxes {args.boxes}")
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=120, bbox_inches="tight")
    print(f"saved {out}")


if __name__ == "__main__":
    main()
