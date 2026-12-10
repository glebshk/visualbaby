#!/usr/bin/env python3
"""How well a YOLO model finds dolls, and what it mistakes for one.

    python3 scripts/eval_doll_detector.py WEIGHTS                        # data/openimages, split test
    python3 scripts/eval_doll_detector.py WEIGHTS --doll-class Doll      # the model calls a doll "Doll"
    python3 scripts/eval_doll_detector.py WEIGHTS --data data/videos/data.yaml --split test
    python3 scripts/eval_doll_detector.py WEIGHTS --doll-px 47            # dolls as small as from the drone

--doll-px N shrinks each image until its tallest doll is N px high and puts it at a random spot of
a grey 1920 x 1200 frame (the AR0234's image); images without a doll by the median factor. From
10 m with the 6 mm lens a 0.33 m doll is about 47 px. Only the size is the drone's: not its view
from above, blur or noise.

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
    ap.add_argument("--doll-px", type=float, default=None, help="shrink so the tallest doll is this many px")
    ap.add_argument("--seed", type=int, default=0)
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

    rng = np.random.default_rng(args.seed)
    factors = []
    if args.doll_px:
        from PIL import Image

        for img, lbl in zip(images, labels, strict=True):
            cls, boxes = truth(lbl) if lbl.exists() else (np.zeros(0, int), np.zeros((0, 4)))
            if (cls == 0).any():
                h = Image.open(img).height * float(np.max(boxes[cls == 0, 3] - boxes[cls == 0, 1]))
                factors.append(args.doll_px / h)
        typical = float(np.median(factors)) if factors else 0.1

    confs: list[float] = []
    hit: list[bool] = []
    on: list[str] = []  # what a wrong box sits on
    n_true = 0
    for img, lbl in zip(images, labels, strict=True):
        cls, boxes = truth(lbl) if lbl.exists() else (np.zeros(0, int), np.zeros((0, 4)))
        dolls, others, other_cls = boxes[cls == 0], boxes[cls != 0], cls[cls != 0]
        n_true += len(dolls)
        source: str | np.ndarray = str(img)
        if args.doll_px:
            pic = Image.open(img).convert("RGB")
            tallest = float(np.max(dolls[:, 3] - dolls[:, 1])) if len(dolls) else 0.0
            f = args.doll_px / (pic.height * tallest) if len(dolls) else typical
            f = min(f, 1920 / pic.width, 1200 / pic.height)
            w, h = max(1, round(pic.width * f)), max(1, round(pic.height * f))
            x0, y0 = int(rng.integers(0, 1920 - w + 1)), int(rng.integers(0, 1200 - h + 1))
            canvas = Image.new("RGB", (1920, 1200), (128, 128, 128))
            canvas.paste(pic.resize((w, h), Image.Resampling.LANCZOS), (x0, y0))
            source = np.asarray(canvas)[:, :, ::-1].copy()  # BGR, as ultralytics takes arrays
            scale = np.array([w / 1920, h / 1200, w / 1920, h / 1200])
            shift = np.array([x0 / 1920, y0 / 1200, x0 / 1920, y0 / 1200])
            dolls, others = dolls * scale + shift, others * scale + shift
        r = model.predict(source, conf=args.min_conf, imgsz=args.imgsz, verbose=False)[0]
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
    shrunk = f", dolls shrunk to {args.doll_px:g} px of 1920 x 1200" if args.doll_px else ""
    print(f"{args.weights}: doll class '{names[doll_id]}', {args.data} [{args.split}], "
          f"imgsz {args.imgsz}{shrunk}")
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
