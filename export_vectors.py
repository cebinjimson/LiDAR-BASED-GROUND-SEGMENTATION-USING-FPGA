"""Export baseline RTL stimulus and expected output from a KITTI scan."""
import argparse
from pathlib import Path

import numpy as np

from festa_model import SCALE, load_bin, prepare_frame, segment


def pack_vectors(frame):
    """Return 64-bit XYZI input words and 32-bit baseline output words."""
    if not frame.fixed:
        raise ValueError("RTL vectors require fixed-point coordinates")
    xyz = np.rint(frame.points[:, :3] * SCALE).astype(np.int16)
    xyz = xyz.view(np.uint16).astype(np.uint64)
    intensity = np.clip(np.rint(frame.points[:, 3] * 65535), 0, 65535).astype(np.uint64)
    stimulus = (xyz[:, 0] << 48) | (xyz[:, 1] << 32) | (xyz[:, 2] << 16) | intensity
    baseline = segment(frame).baseline.astype(np.uint32)
    expected = (baseline << 31) | (frame.gx.astype(np.uint32) << 24) | (frame.gy.astype(np.uint32) << 17) | 1
    return stimulus, expected


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan", type=Path)
    parser.add_argument("--output-dir", type=Path, default=Path("vectors"))
    args = parser.parse_args()
    stimulus, expected = pack_vectors(prepare_frame(load_bin(args.scan)))
    args.output_dir.mkdir(parents=True, exist_ok=True)
    paths = [args.output_dir / name for name in ("input_stimulus.hex", "expected_output.hex")]
    if any(path.exists() for path in paths):
        parser.error("Output vectors already exist. Choose a new output directory.")
    for path, words, fmt in zip(paths, (stimulus, expected), ("%016X", "%08X")):
        with path.open("x") as handle:
            np.savetxt(handle, words, fmt=fmt)
    print(f"Exported {len(stimulus)} points to {args.output_dir}")


if __name__ == "__main__":
    main()
