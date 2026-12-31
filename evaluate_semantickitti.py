"""Evaluate all four classifiers against aligned SemanticKITTI labels."""
import argparse
import csv
from pathlib import Path

import numpy as np

from festa_model import METHODS, load_bin, prepare_frame, segment

GROUND_IDS = (40, 44, 48, 49, 60, 72)
IGNORE_IDS = (0, 1, 52, 99)


def confusion(pred, truth):
    return np.array([
        np.count_nonzero(pred & truth),
        np.count_nonzero(pred & ~truth),
        np.count_nonzero(~pred & truth),
        np.count_nonzero(~pred & ~truth),
    ], dtype=np.int64)


def metrics(counts):
    tp, fp, fn, tn = map(int, counts)
    def ratio(a, b):
        return a / b if b else float("nan")
    return dict(tp=tp, fp=fp, fn=fn, tn=tn,
                precision=ratio(tp, tp+fp), recall=ratio(tp, tp+fn),
                iou=ratio(tp, tp+fp+fn), f1=ratio(2*tp, 2*tp+fp+fn),
                accuracy=ratio(tp+tn, tp+fp+fn+tn))


def evaluate_scan(scan, label, fixed=True):
    points = load_bin(scan)
    if label.stat().st_size != len(points) * 4:
        raise ValueError(f"Point/label count mismatch: {scan}, {label}")
    semantic = np.fromfile(label, dtype="<u4") & 0xffff
    frame = prepare_frame(points, fixed=fixed)
    result = segment(frame)
    labels = semantic[frame.indices]
    valid = ~np.isin(labels, IGNORE_IDS)
    truth = np.isin(labels[valid], GROUND_IDS)
    counts = {k: confusion(getattr(result, k)[valid], truth) for k in METHODS}
    return counts, len(points), len(labels), int(valid.sum())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sequences", type=Path, help="Directory containing sequence folders, e.g. dataset/sequences")
    parser.add_argument("--sequence", nargs="+", default=["08"])
    parser.add_argument("--max-frames", type=int, default=None, help="Maximum frames per sequence")
    parser.add_argument("--precision", choices=["fixed", "float"], default="fixed")
    parser.add_argument("--csv", type=Path, help="Optional per-frame and aggregate metrics CSV")
    args = parser.parse_args()
    if args.max_frames is not None and args.max_frames <= 0:
        parser.error("--max-frames must be positive")
    totals = {k: np.zeros(4, dtype=np.int64) for k in METHODS}
    rows = []
    n = raw = roi = valid = 0
    for seq in args.sequence:
        folder = args.sequences / seq
        scans = sorted((folder / "velodyne").glob("*.bin"))
        if not scans:
            raise FileNotFoundError(f"No scans in {folder / 'velodyne'}")
        for scan in scans[:args.max_frames]:
            counts, a, b, c = evaluate_scan(scan, folder / "labels" / (scan.stem + ".label"), args.precision == "fixed")
            n += 1
            raw += a
            roi += b
            valid += c
            for method, values in counts.items():
                totals[method] += values
                if args.csv:
                    rows.append(dict(sequence=seq, frame=scan.stem, method=method,
                                     raw_points=a, roi_points=b, evaluated_points=c, **metrics(values)))
    if not valid:
        raise ValueError("No labelled ROI points to evaluate")
    print(f"Frames: {n}; raw points: {raw}; ROI points: {roi}; evaluated: {valid}")
    for method, values in totals.items():
        m = metrics(values)
        print(method, " ".join(f"{k}={m[k]:.4f}" for k in ("precision", "recall", "iou", "f1", "accuracy")))
        if args.csv:
            rows.append(dict(sequence="ALL", frame="ALL", method=method,
                             raw_points=raw, roi_points=roi, evaluated_points=valid, **m))
    delta = metrics(totals["neighbour"])["iou"] - metrics(totals["modified"])["iou"]
    removed = totals["modified"] - totals["neighbour"]
    print(f"Neighbour vs modified: IoU change {100 * delta:+.4f} percentage points, "
          f"false positives removed={removed[1]}, true ground lost={removed[0]}")
    if args.csv:
        with args.csv.open("x", newline="") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)


if __name__ == "__main__":
    main()
