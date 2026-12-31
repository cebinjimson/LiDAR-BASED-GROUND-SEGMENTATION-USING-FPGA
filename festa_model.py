"""Shared Python reference for baseline and FESTA-inspired LiDAR segmentation."""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path

import numpy as np

SCALE = 16
GRID_SHAPE = (100, 100)
CELL_SIZE = 0.5
ROI_MIN = np.array([0.0, -25.0, -3.0])
ROI_MAX = np.array([50.0, 25.0, 2.0])
BASELINE_THRESHOLD = 0.20
METHODS = ("baseline", "festa", "modified", "neighbour")
NEIGHBOUR_STEP = 0.25  # metres, four Q12.4 units


@dataclass(frozen=True)
class Thresholds:
    """FESTA Table II defaults (metres) and the experimental flat tolerance."""

    zeta: float = -1.0
    epsilon: float = 0.5
    delta: float = 0.15
    fraction: int = 5
    flat_delta: float = 0.15

    def __post_init__(self):
        values = (self.zeta, self.epsilon, self.delta, self.flat_delta)
        if not all(np.isfinite(values)):
            raise ValueError("Thresholds must be finite.")
        if self.epsilon <= 0 or self.delta <= 0 or self.flat_delta <= 0:
            raise ValueError("Height tolerances must be positive.")
        if not isinstance(self.fraction, int) or self.fraction <= 0:
            raise ValueError("fraction must be a positive integer.")


@dataclass(frozen=True)
class Frame:
    """Points in original input order, with their source indices and grid IDs."""

    points: np.ndarray
    indices: np.ndarray
    gx: np.ndarray
    gy: np.ndarray
    heights: np.ndarray
    fixed: bool
    source_count: int


@dataclass(frozen=True)
class Segmentation:
    frame: Frame
    z_min: np.ndarray
    z_max: np.ndarray
    counts: np.ndarray
    baseline: np.ndarray
    festa: np.ndarray
    modified: np.ndarray

    @cached_property
    def neighbour(self) -> np.ndarray:
        """Reject elevated cells with two lower, occupied axial neighbours."""
        step = NEIGHBOUR_STEP * (SCALE if self.frame.fixed else 1)
        occupied = self.counts > 0
        # Empty cells use the high minimum sentinel and cannot vote as lower.
        # Subtract from the centre to avoid adding to a maximum integer sentinel.
        limit = self.z_min - step
        votes = np.zeros(GRID_SHAPE, dtype=np.uint8)
        votes[1:, :] += self.z_min[:-1, :] < limit[1:, :]
        votes[:-1, :] += self.z_min[1:, :] < limit[:-1, :]
        votes[:, 1:] += self.z_min[:, :-1] < limit[:, 1:]
        votes[:, :-1] += self.z_min[:, 1:] < limit[:, :-1]
        keep = occupied & (votes < 2)
        return self.modified & keep[self.frame.gx, self.frame.gy]


def load_bin(path: Path) -> np.ndarray:
    """Read a KITTI scan: little-endian float32 XYZI records."""
    if path.stat().st_size % 16:
        raise ValueError(f"{path}: expected a multiple of 16 bytes.")
    return np.fromfile(path, dtype="<f4").reshape(-1, 4)


def prepare_frame(raw_points: np.ndarray, *, fixed: bool = True) -> Frame:
    """Apply the existing raw ROI filter, then map coordinates into the grid."""
    raw = np.asarray(raw_points)
    if raw.ndim != 2 or raw.shape[1] != 4:
        raise ValueError("Expected an N x 4 array of XYZI points.")
    xyz = raw[:, :3]
    mask = (
        np.isfinite(xyz).all(axis=1)
        & (xyz >= ROI_MIN).all(axis=1)
        & (xyz < ROI_MAX).all(axis=1)
    )
    indices = np.flatnonzero(mask)
    points = raw[indices]
    if fixed:
        quantized = np.rint(points[:, :3].astype(np.float64) * SCALE).astype(np.int32)
        # Match export_vectors.py: round first and clip the resulting indices.
        gx = (quantized[:, 0] - int(ROI_MIN[0] * SCALE)) >> 3
        gy = (quantized[:, 1] - int(ROI_MIN[1] * SCALE)) >> 3
        heights = quantized[:, 2]
    else:
        xy = points[:, :2].astype(np.float64)
        gx = np.floor((xy[:, 0] - ROI_MIN[0]) / CELL_SIZE).astype(np.int32)
        gy = np.floor((xy[:, 1] - ROI_MIN[1]) / CELL_SIZE).astype(np.int32)
        heights = points[:, 2].astype(np.float64)
    return Frame(points, indices, np.clip(gx, 0, 99), np.clip(gy, 0, 99),
                 heights, fixed, len(raw))


def prepare_hex(path: Path) -> Frame:
    """Read existing prefiltered Q12.4 AXI input vectors without re-filtering.

    The rounded edge coordinates can fall exactly on the upper ROI boundary;
    the existing exporter clips those indices, so preserve its behavior.
    """
    words = []
    with path.open() as handle:
        for line_number, line in enumerate(handle, 1):
            value = line.strip()
            if not value:
                continue
            if len(value) != 16 or any(c not in "0123456789abcdefABCDEF" for c in value):
                raise ValueError(f"{path}:{line_number}: expected 16 hex digits.")
            words.append(int(value, 16))
    packed = np.asarray(words, dtype=np.uint64)
    coordinates = np.column_stack([
        ((packed >> shift) & 0xffff).astype(np.uint16).view(np.int16)
        for shift in (48, 32, 16)
    ]).astype(np.int32)
    points = np.empty((len(packed), 4), dtype=np.float64)
    points[:, :3] = coordinates / SCALE
    points[:, 3] = (packed & 0xffff) / 65535.0
    gx = np.clip(coordinates[:, 0] >> 3, 0, 99)
    gy = np.clip((coordinates[:, 1] + 25 * SCALE) >> 3, 0, 99)
    return Frame(points, np.arange(len(points)), gx, gy, coordinates[:, 2],
                 True, len(points))


def segment(frame: Frame, thresholds: Thresholds = Thresholds()) -> Segmentation:
    """Compute grid statistics and three masks. Neighbour filtering runs on demand.

    FESTA uses strict inequalities from Algorithm 2. The experimental mode
    replaces only the low-height-range branch with z_min + flat_delta.
    Fixed-mode comparisons use Q12.4 point heights; comparing integer offsets
    with scaled thresholds avoids rounding the low-range division.
    """
    dtype = np.int32 if frame.fixed else np.float64
    low_sentinel = np.iinfo(dtype).max if frame.fixed else np.inf
    high_sentinel = np.iinfo(dtype).min if frame.fixed else -np.inf
    size = GRID_SHAPE[0] * GRID_SHAPE[1]
    cell_id = frame.gx * GRID_SHAPE[1] + frame.gy
    z_min = np.full(size, low_sentinel, dtype=dtype)
    z_max = np.full(size, high_sentinel, dtype=dtype)
    np.minimum.at(z_min, cell_id, frame.heights)
    np.maximum.at(z_max, cell_id, frame.heights)
    counts = np.bincount(cell_id, minlength=size).astype(np.int32).reshape(GRID_SHAPE)

    # Pass 2: access statistics only for occupied cells.
    minimum = z_min[cell_id]
    height_range = z_max[cell_id] - minimum
    offset = frame.heights - minimum
    scale = SCALE if frame.fixed else 1
    baseline_limit = round(BASELINE_THRESHOLD * SCALE) if frame.fixed else BASELINE_THRESHOLD
    baseline = offset <= baseline_limit

    eligible = minimum < thresholds.zeta * scale
    tall = height_range >= thresholds.epsilon * scale
    tall_ground = offset < thresholds.delta * scale
    # For the original rule use multiplication instead of integer division.
    low_ground = offset * thresholds.fraction < height_range
    festa = eligible & np.where(tall, tall_ground, low_ground)
    # With equal tolerances the modified rule needs no range-dependent decision.
    if thresholds.flat_delta == thresholds.delta:
        modified = eligible & tall_ground
    else:
        flat_ground = offset < thresholds.flat_delta * scale
        modified = eligible & np.where(tall, tall_ground, flat_ground)
    return Segmentation(frame, z_min.reshape(GRID_SHAPE), z_max.reshape(GRID_SHAPE),
                        counts, baseline, festa, modified)


def print_summary(result: Segmentation) -> None:
    size = len(result.frame.points)
    print(f"Input points: {result.frame.source_count}")
    print(f"Points evaluated: {size}")
    print(f"Occupied cells: {np.count_nonzero(result.counts)}")
    print(f"Representation: {'Q12.4 coordinates' if result.frame.fixed else 'Floating point'}")
    for name in METHODS:
        mask = getattr(result, name)
        n = int(mask.sum())
        percent = 100 * n / size if size else 0.0
        print(f"{name:10s}: ground={n:6d}, non-ground={size-n:6d}, ground share={percent:.2f}%")
    print(f"Baseline vs modified disagreements: {np.count_nonzero(result.baseline != result.modified)}")
    print(f"Ground points removed by neighbour check: {np.count_nonzero(result.modified != result.neighbour)}")
    print("Ground shares and disagreements are not ground-truth accuracy.")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("scan", type=Path, help="KITTI .bin or existing input_stimulus.hex")
    parser.add_argument("--precision", choices=["fixed", "float"], default="fixed")
    parser.add_argument("--output", type=Path, help="Optional new .npz file for later evaluation")
    parser.add_argument("--zeta", type=float, default=-1.0)
    parser.add_argument("--epsilon", type=float, default=0.5)
    parser.add_argument("--delta", type=float, default=0.15)
    parser.add_argument("--fraction", type=int, default=5)
    parser.add_argument("--flat-delta", type=float, default=0.15)
    args = parser.parse_args()
    thresholds = Thresholds(args.zeta, args.epsilon, args.delta,
                            args.fraction, args.flat_delta)
    if args.scan.suffix.lower() == ".hex":
        if args.precision != "fixed":
            parser.error("Hex vectors already contain quantized coordinates; use fixed mode.")
        frame = prepare_hex(args.scan)
    elif args.scan.suffix.lower() == ".bin":
        frame = prepare_frame(load_bin(args.scan), fixed=args.precision == "fixed")
    else:
        parser.error("Input must have a .bin or .hex extension.")
    result = segment(frame, thresholds)
    print_summary(result)
    if args.output:
        # Do not overwrite existing data (particularly the original RTL vectors).
        if args.output.suffix.lower() != ".npz":
            parser.error("--output must use a .npz extension.")
        with args.output.open("xb") as out:
            np.savez_compressed(
                out, points=frame.points, source_indices=frame.indices,
                gx=frame.gx, gy=frame.gy, z_min=result.z_min, z_max=result.z_max,
                counts=result.counts, baseline=result.baseline, festa=result.festa,
                modified=result.modified, neighbour=result.neighbour,
                neighbour_step=NEIGHBOUR_STEP, fixed=frame.fixed, source_count=frame.source_count,
                threshold_zeta=thresholds.zeta, threshold_epsilon=thresholds.epsilon,
                threshold_delta=thresholds.delta, threshold_fraction=thresholds.fraction,
                threshold_flat_delta=thresholds.flat_delta,
            )
        print(f"Saved {args.output}")


if __name__ == "__main__":
    main()
