import tempfile
import unittest
from pathlib import Path

import numpy as np

from evaluate_semantickitti import evaluate_scan
from festa_model import prepare_frame, segment


def classify(rows, fixed=True):
    raw = np.array([(*row, 0) for row in rows], dtype=np.float32).reshape(-1, 4)
    return segment(prepare_frame(raw, fixed=fixed))


class NeighbourTests(unittest.TestCase):
    def test_two_lower_neighbours_reject_whole_cell_in_input_order(self):
        rows = [(1, 0, -1.25), (0.5, 0, -1.75), (1, 0.5, -1.75), (1, 0, -1.1875)]
        for fixed in (True, False):
            result = classify(rows, fixed)
            self.assertEqual(result.neighbour.tolist(), [False, True, True, False])
            self.assertTrue(result.modified.all())

    def test_exact_threshold_diagonals_and_empty_cells(self):
        rows = [(1, 0, -1.25), (1.5, 0, -1.5), (1, -0.5, -1.75),
                (0.5, 0.5, -1.75), (8, 8, -1.75)]
        for fixed in (True, False):
            self.assertTrue(classify(rows, fixed).neighbour.all())
            self.assertEqual(classify([], fixed).neighbour.size, 0)

    def test_no_wrap_at_grid_corner(self):
        rows = [(0, -25, -1.25), (49.5, -25, -1.75), (0, 24.5, -1.75)]
        self.assertTrue(classify(rows).neighbour.all())
        self.assertFalse(classify(rows + [(0.5, -25, -1.75), (0, -24.5, -1.75)]).neighbour[0])

    def test_labelled_comparison(self):
        with tempfile.TemporaryDirectory() as folder:
            scan, label = Path(folder)/"scan.bin", Path(folder)/"scan.label"
            np.array([[1,0,-1.25,0], [1.5,0,-1.75,0], [1,-0.5,-1.75,0],
                      [3,0,0,0]], dtype="<f4").tofile(scan)
            np.array([10, 40, 40, 10], dtype="<u4").tofile(label)
            counts, *_ = evaluate_scan(scan, label)
            self.assertEqual(counts["modified"].tolist(), [2, 1, 0, 1])
            self.assertEqual(counts["neighbour"].tolist(), [2, 0, 0, 2])
