#!/usr/bin/env python3
"""How well a YOLO model finds dolls, and what it mistakes for one.

    python3 scripts/eval_doll_detector.py WEIGHTS                        # data/openimages, split test
    python3 scripts/eval_doll_detector.py WEIGHTS --doll-class Doll      # the model calls a doll "Doll"
    python3 scripts/eval_doll_detector.py WEIGHTS --data data/videos/data.yaml --split test

Ground truth: a YOLO dataset whose class 0 is the doll; its other classes (person, dog, ...) are
the look-alikes. Only the model's doll class is scored. A doll box that overlaps a true doll by
IoU >= 0.5 is right (each true doll once); a wrong one is charged to what it sits on: a look-alike
of a named class (IoU >= 0.5 with its box), or anything else ("other").

Prints, per confidence threshold: dolls found (recall), share of doll boxes that are dolls
(precision), and the wrong boxes by what they were on; plus AP50 over all thresholds.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]


def iou(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    """IoU of box a (x0, y0, x1, y1) with each row of b."""
    ix = np.clip(np.minimum(a[2], b[:, 2]) - np.maximum(a[0], b[:, 0]), 0, None)
    iy = np.clip(np.minimum(a[3], b[:, 3]) - np.maximum(a[1], b[:, 1]), 0, None)
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[:, 2] - b[:, 0]) * (b[:, 3] - b[:, 1]) - inter
    out: np.ndarray = inter / np.maximum(union, 1e-12)
    return out


def truth(label: Path) -> tuple[np.ndarray, np.ndarray]:
    """(classes, boxes x0 y0 x1 y1 normalised) of a YOLO label file."""
    rows = [list(map(float, line.split())) for line in label.read_text().splitlines() if line.strip()]
    if not rows:
        return np.zeros(0, int), np.zeros((0, 4))
    a = np.array(rows)
    c, x, y, w, h = a[:, 0].astype(int), a[:, 1], a[:, 2], a[:, 3], a[:, 4]
    return c, np.stack([x - w / 2, y - h / 2, x + w / 2, y + h / 2], axis=1)


def ap50(conf: np.ndarray, tp: np.ndarray, n_true: int) -> float:
    order = np.argsort(-conf)
    ctp = np.cumsum(tp[order])
    cfp = np.cumsum(~tp[order])
    recall = ctp / max(n_true, 1)
    precision = ctp / np.maximum(ctp + cfp, 1)
    # COCO-style: precision made monotone, sampled at 101 recall points
    precision = np.maximum.accumulate(precision[::-1])[::-1]
    pts = np.linspace(0, 1, 101)
    idx = np.searchsorted(recall, pts, side="left")
    return float(np.mean([precision[i] if i < len(precision) else 0.0 for i in idx]))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("weights")
    ap.add_argument("--data", type=Path, default=REPO / "data" / "openimages" / "data.yaml")
    ap.add_argument("--split", default="test")
    ap.add_argument("--doll-class", default=None,
                    help="the model's class name for a doll (default: its class 0)")
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--min-conf", type=float, default=0.05)
    args = ap.parse_args()

    from ultralytics import YOLO

    model = YOLO(args.weights)
    names = model.names
    doll_id = 0 if args.doll_class is None else next(k for k, v in names.items() if v == args.doll_class)
    cfg = yaml.safe_load(args.data.read_text())
    root = Path(cfg.get("path", args.data.parent))
    gt_names = cfg["names"]
    images = sorted((root / cfg[args.split]).glob("*.jpg"))
    # YOLO's layout: .../images/<split>/x.jpg -> .../labels/<split>/x.txt (only that folder renamed)
    labels = [p.parents[1].with_name("labels") / p.parent.name / (p.stem + ".txt") for p in images]

    confs: list[float] = []
    hit: list[bool] = []
    on: list[str] = []  # what a wrong box sits on
    n_true = 0
    for img, lbl in zip(images, labels, strict=True):
        cls, boxes = truth(lbl) if lbl.exists() else (np.zeros(0, int), np.zeros((0, 4)))
        dolls, others, other_cls = boxes[cls == 0], boxes[cls != 0], cls[cls != 0]
        n_true += len(dolls)
        r = model.predict(str(img), conf=args.min_conf, imgsz=args.imgsz, verbose=False)[0]
        keep = r.boxes.cls.cpu().numpy().astype(int) == doll_id
        pred = r.boxes.xyxyn.cpu().numpy()[keep]
        pconf = r.boxes.conf.cpu().numpy()[keep]
        used = np.zeros(len(dolls), bool)
        for i in np.argsort(-pconf):
            if len(dolls):
                ious = iou(pred[i], dolls)
                ious[used] = 0.0
                j = int(np.argmax(ious))
                if ious[j] >= 0.5:
                    used[j] = True
                    confs.append(float(pconf[i]))
                    hit.append(True)
                    on.append("")
                    continue
            where = "other"
            if len(others):
                ious = iou(pred[i], others)
                if ious.max() >= 0.5:
                    where = gt_names[int(other_cls[int(np.argmax(ious))])]
            confs.append(float(pconf[i]))
            hit.append(False)
            on.append(where)

    c, h, o = np.array(confs), np.array(hit, bool), np.array(on)
    print(f"{args.weights}: doll class '{names[doll_id]}', {args.data} [{args.split}], imgsz {args.imgsz}")
    print(f"{len(images)} images, {n_true} true dolls; AP50 {ap50(c, h, n_true):.3f}")
    kinds = [n for i, n in sorted(gt_names.items()) if i != 0] + ["other"]
    print(f"{'conf':>5} {'found':>12} {'precision':>9}  wrong boxes on: " + ", ".join(kinds))
    for t in (0.1, 0.25, 0.5, 0.7):
        m = c >= t
        tp = int((h & m).sum())
        fp = int((~h & m).sum())
        prec = f"{tp / (tp + fp):.2f}" if tp + fp else "-"
        wrong = ", ".join(str(int(((o == k) & ~h & m).sum())) for k in kinds)
        print(f"{t:>5} {tp:>5} ({tp / max(n_true, 1):4.0%}) {prec:>9}  {wrong}")


if __name__ == "__main__":
    main()
