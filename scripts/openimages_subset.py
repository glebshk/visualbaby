#!/usr/bin/env python3
"""Build a YOLO dataset of dolls and look-alikes from Open Images V7 (labels CC BY 4.0, images CC BY 2.0).

    python3 scripts/openimages_subset.py                      # -> data/openimages/ (about 1.5 GB)
    python3 scripts/openimages_subset.py --per-class 300      # small, for a quick look

Classes: 0 doll, 1 person, 2 dog, 3 teddy_bear. The last three are what a doll detector must not
call a doll (the competition warns of decoys); as classes of their own, the evaluation shows
which one a doll is mistaken for. Person is Open Images' Person, Man, Woman, Boy and Girl.

Every doll image is taken; for each other class up to --per-class images that show no doll. Every
chosen image gets the boxes of all four classes in it. Left out: images with a box over a group
of dolls (several dolls in one box), and boxes on drawings of dolls (their pixels stay as
background: a doll printed on a package is not a doll on the ground).

Splits follow Open Images: train -> train, validation -> val, test -> test (never used in
training). Images are stored with the long side at most --max-side px.

Know before training: a doll fills a fifth of an Open Images picture in the median; from the
drone at 10 m it is about 47 px of 1920. The data does not show dolls that small.
"""

from __future__ import annotations

import argparse
import csv
import io
import random
import urllib.request
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
LABELS = "https://storage.googleapis.com/openimages/"
IMAGES = "https://open-images-dataset.s3.amazonaws.com/"
BOX_CSV = {"train": "v6/oidv6-train-annotations-bbox.csv", "validation": "v5/validation-annotations-bbox.csv",
           "test": "v5/test-annotations-bbox.csv"}
SPLIT_DIR = {"train": "train", "validation": "val", "test": "test"}
NAMES = ["doll", "person", "dog", "teddy_bear"]
CLASSES = {"Doll": 0, "Person": 1, "Man": 1, "Woman": 1, "Boy": 1, "Girl": 1, "Dog": 2, "Teddy bear": 3}


def mids() -> dict[str, int]:
    """Open Images label id -> our class."""
    url = LABELS + "v7/oidv7-class-descriptions-boxable.csv"
    with urllib.request.urlopen(url, timeout=60) as r:
        desc = {row[1]: row[0] for row in csv.reader(io.TextIOWrapper(r, "utf-8"))}
    return {desc[name]: cls for name, cls in CLASSES.items()}


def boxes_of(split: str, ours: dict[str, int], cache: Path) -> dict[str, list[tuple]]:
    """Image id -> [(class, x0, x1, y0, y1, group, depiction)], read once from Open Images'
    box list (train: 2.3 GB streamed, only our classes kept in ``cache``)."""
    if not cache.exists():
        cache.parent.mkdir(parents=True, exist_ok=True)
        print(f"reading Open Images' {split} boxes (once)")
        tmp = cache.with_suffix(".part")
        with urllib.request.urlopen(LABELS + BOX_CSV[split], timeout=60) as r, open(tmp, "w") as out:
            out.write(r.readline().decode())
            for line in r:
                s = line.decode()
                if s.split(",", 3)[2] in ours:
                    out.write(s)
        tmp.rename(cache)
    out: dict[str, list[tuple]] = defaultdict(list)
    with open(cache) as f:
        for row in csv.DictReader(f):
            out[row["ImageID"]].append((ours[row["LabelName"]], float(row["XMin"]), float(row["XMax"]),
                                        float(row["YMin"]), float(row["YMax"]),
                                        row["IsGroupOf"] == "1", row["IsDepiction"] == "1"))
    return out


def iou(a: tuple, b: tuple) -> float:
    ix = max(0.0, min(a[2], b[2]) - max(a[1], b[1]))
    iy = max(0.0, min(a[4], b[4]) - max(a[3], b[3]))
    inter = ix * iy
    union = (a[2] - a[1]) * (a[4] - a[3]) + (b[2] - b[1]) * (b[4] - b[3]) - inter
    return inter / union if union > 0 else 0.0


def yolo_lines(boxes: list[tuple]) -> list[str]:
    """Boxes in YOLO format; group boxes and drawings dropped; a person boxed twice (as Person and
    as Woman, say) kept once. Open Images often boxes a doll a second time as Person (11 % of the
    train dolls, 25-33 % in val and test): that person box goes, a doll is not a person."""
    kept: list[tuple] = []
    for b in boxes:
        if b[5] or b[6]:
            continue
        if any(k[0] == b[0] and iou(k, b) > 0.7 for k in kept):
            continue
        kept.append(b)
    dolls = [k for k in kept if k[0] == 0]
    kept = [k for k in kept if k[0] != 1 or not any(iou(k, d) > 0.5 for d in dolls)]
    return [f"{c} {(x0 + x1) / 2:.6f} {(y0 + y1) / 2:.6f} {x1 - x0:.6f} {y1 - y0:.6f}"
            for c, x0, x1, y0, y1, _, _ in kept]


def choose(boxes: dict[str, list[tuple]], per_class: int, rng: random.Random) -> list[str]:
    dolls = {i for i, bs in boxes.items() if any(b[0] == 0 for b in bs)}
    grouped = {i for i in dolls if any(b[0] == 0 and b[5] for b in boxes[i])}
    chosen = sorted(dolls - grouped)
    for cls in (1, 2, 3):
        pool = sorted(i for i, bs in boxes.items()
                      if i not in dolls and any(b[0] == cls and not b[5] for b in bs))
        chosen += rng.sample(pool, min(per_class, len(pool)))
    return sorted(set(chosen))


def fetch(split: str, image_id: str, labels: list[str], out: Path, max_side: int) -> str:
    from PIL import Image

    img_path = out / "images" / SPLIT_DIR[split] / f"{image_id}.jpg"
    lbl_path = out / "labels" / SPLIT_DIR[split] / f"{image_id}.txt"
    lbl_path.write_text("\n".join(labels) + "\n" if labels else "")
    if img_path.exists():
        return "kept"
    try:
        with urllib.request.urlopen(f"{IMAGES}{split}/{image_id}.jpg", timeout=60) as r:
            img = Image.open(io.BytesIO(r.read())).convert("RGB")
    except Exception as e:  # an image Open Images no longer serves
        return f"failed: {e}"
    img.thumbnail((max_side, max_side))
    img.save(img_path, quality=90)
    return "new"


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=REPO / "data" / "openimages")
    ap.add_argument("--per-class", type=int, default=2500,
                    help="train images per look-alike class (val and test: a tenth)")
    ap.add_argument("--max-side", type=int, default=1024)
    ap.add_argument("--workers", type=int, default=16)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    ours = mids()
    rng = random.Random(args.seed)
    for split in ("train", "validation", "test"):
        boxes = boxes_of(split, ours, args.out / "source" / f"{split}_boxes.csv")
        # val and test keep the same proportions of look-alikes as train
        per_class = args.per_class if split == "train" else max(1, args.per_class // 10)
        ids = choose(boxes, per_class, rng)
        for kind in ("images", "labels"):
            (args.out / kind / SPLIT_DIR[split]).mkdir(parents=True, exist_ok=True)
        with ThreadPoolExecutor(args.workers) as pool:
            results = list(pool.map(fetch, [split] * len(ids), ids, [yolo_lines(boxes[i]) for i in ids],
                                    [args.out] * len(ids), [args.max_side] * len(ids)))
        failed = [r for r in results if r.startswith("failed")]
        counts = [0] * len(NAMES)
        for i in ids:
            for line in yolo_lines(boxes[i]):
                counts[int(line.split()[0])] += 1
        for i, r in zip(ids, results, strict=True):
            if r.startswith("failed"):
                (args.out / "labels" / SPLIT_DIR[split] / f"{i}.txt").unlink(missing_ok=True)
        print(f"{SPLIT_DIR[split]}: {len(ids)} images ({results.count('new')} new, {len(failed)} failed); "
              "boxes "
              + ", ".join(f"{n} {c}" for n, c in zip(NAMES, counts, strict=True)))
    (args.out / "data.yaml").write_text(
        f"path: {args.out.resolve()}\ntrain: images/train\nval: images/val\ntest: images/test\n"
        f"names:\n" + "".join(f"  {i}: {n}\n" for i, n in enumerate(NAMES)))
    print(f"saved {args.out / 'data.yaml'}")


if __name__ == "__main__":
    main()
