"""Synthetic regression tests; no KITTI download needed."""
import tempfile
import unittest
from pathlib import Path

import numpy as np

from festa_model import prepare_frame, prepare_hex, segment, load_bin


class FestaModelTests(unittest.TestCase):
    def test_flat_cells_and_roof_rejection(self):
        points = np.array([
            [0.1, 0.1, -1.75, 0], [0.2, 0.2, -1.75, 0],
            [0.3, 0.3, -1.6875, 0], [0.4, 0.4, -1.5, 0],
            [1.1, 0.1, 0.5, 0], [1.2, 0.2, 0.5625, 0],
        ])
        for fixed in (True, False):
            with self.subTest(fixed=fixed):
                r = segment(prepare_frame(points, fixed=fixed))
                np.testing.assert_array_equal(r.baseline, [1, 1, 1, 0, 1, 1])
                np.testing.assert_array_equal(r.festa, [1, 1, 0, 0, 0, 0])
                np.testing.assert_array_equal(r.modified, [1, 1, 1, 0, 0, 0])
                self.assertEqual(r.counts[0, 50], 4)
                self.assertEqual(r.z_min[0, 50], -28 if fixed else -1.75)
                self.assertEqual(r.z_max[0, 50], -24 if fixed else -1.5)

    def test_tall_cell_and_strict_elevation_gate(self):
        p = np.array([
            [0.1, 0, -1.75, 0], [0.2, 0, -1.625, 0],
            [0.3, 0, -1.5625, 0], [0.4, 0, -1.25, 0],
            [1.0, 0, -1.0, 0],
        ])
        for fixed in (True, False):
            r = segment(prepare_frame(p, fixed=fixed))
            np.testing.assert_array_equal(r.festa, [1, 1, 0, 0, 0])
            np.testing.assert_array_equal(r.modified, r.festa)

    def test_zero_range_and_singletons(self):
        p = np.array([[0, 0, -1.75, 0], [1, 0, 0.5, 0]])
        r = segment(prepare_frame(p))
        np.testing.assert_array_equal(r.festa, [0, 0])
        np.testing.assert_array_equal(r.modified, [1, 0])

    def test_empty_frame(self):
        r = segment(prepare_frame(np.empty((0, 4))))
        self.assertEqual(r.counts.sum(), 0)
        self.assertEqual(r.modified.size, 0)

    def test_roi_and_order(self):
        p = np.array([
            [-0.1, 0, -1.5, 0], [49.99, 24.99, -1.5, 0],
            [50, 0, -1.5, 0], [0, -25, -3, 0],
            [0, 0, 2.0, 0], [np.nan, 0, -1.5, 0],
        ])
        f = prepare_frame(p)
        np.testing.assert_array_equal(f.indices, [1, 3])
        np.testing.assert_array_equal(f.gx, [99, 0])
        np.testing.assert_array_equal(f.gy, [99, 0])
        self.assertEqual(f.source_count, 6)

    def test_order_independent_statistics(self):
        p = np.array([[0, 0, -1.5, 0], [0.1, 0, -1.75, 0],
                      [0.2, 0, -1, 0], [1, 0, -1.5, 0]])
        a = segment(prepare_frame(p))
        b = segment(prepare_frame(p[::-1]))
        np.testing.assert_array_equal(a.z_min, b.z_min)
        np.testing.assert_array_equal(a.z_max, b.z_max)
        np.testing.assert_array_equal(a.modified, b.modified[::-1])

    def test_existing_fixed_baseline_equivalence(self):
        rng = np.random.default_rng(5)
        points = rng.uniform([0, -25, -3, 0], [50, 25, 2, 1], size=(20000, 4))
        f = prepare_frame(points)
        r = segment(f)
        # Independently mirror the original exporter loop.
        z_grid = np.full((100, 100), 32767, dtype=np.int16)
        for x, y, z in zip(f.gx, f.gy, f.heights):
            if z < z_grid[x, y]:
                z_grid[x, y] = z
        expected = f.heights - z_grid[f.gx, f.gy] <= round(0.2 * 16)
        np.testing.assert_array_equal(r.baseline, expected)

    def test_hex_and_bin_input(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            p = np.array([[0, -25, -1.75, 0.5], [49.99, 24.99, -1.5, 0]],
                         dtype="<f4")
            bin_path = root / "sample.bin"
            p.tofile(bin_path)
            f = prepare_frame(load_bin(bin_path))
            hex_path = root / "sample.hex"
            coords = np.rint(p[:, :3] * 16).astype(np.int16)
            with hex_path.open("w") as handle:
                for x, y, z in coords:
                    handle.write(f"{int(x)&65535:04X}{int(y)&65535:04X}{int(z)&65535:04X}0000\n")
            hf = prepare_hex(hex_path)
            np.testing.assert_array_equal(hf.heights, f.heights)
            np.testing.assert_array_equal(hf.gx, f.gx)
            np.testing.assert_array_equal(hf.gy, f.gy)
            np.testing.assert_array_equal(segment(hf).modified, segment(f).modified)
            bin_path.write_bytes(b"x")
            with self.assertRaises(ValueError):
                load_bin(bin_path)

    def test_invalid_hex(self):
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "invalid.hex"
            p.write_text("ffff\n")
            with self.assertRaises(ValueError):
                prepare_hex(p)


if __name__ == "__main__":
    unittest.main()
