import tempfile
import unittest
from pathlib import Path

import numpy as np

from evaluate_semantickitti import confusion, metrics, evaluate_scan


class EvaluationTests(unittest.TestCase):
    def test_metrics(self):
        counts = confusion(np.array([True, True, False, False]),
                           np.array([True, False, True, False]))
        np.testing.assert_array_equal(counts, [1, 1, 1, 1])
        self.assertAlmostEqual(metrics(counts)["iou"], 1/3)
        self.assertEqual(metrics(counts)["precision"], 0.5)

    def test_label_alignment_and_instance_bits(self):
        with tempfile.TemporaryDirectory() as root:
            scan, label = Path(root)/"000.bin", Path(root)/"000.label"
            np.array([[-1,0,-2,0], [0.1,0,-1.75,0],
                      [1.1,0,0.5,0], [2,0,-1.75,0]], dtype="<f4").tofile(scan)
            np.array([10, (7<<16)|40, 10, 0], dtype="<u4").tofile(label)
            counts, raw, roi, valid = evaluate_scan(scan, label)
            self.assertEqual((raw, roi, valid), (4, 3, 2))
            np.testing.assert_array_equal(counts["modified"], [1,0,0,1])
            np.array([40], dtype="<u4").tofile(label)
            with self.assertRaises(ValueError):
                evaluate_scan(scan, label)


if __name__ == "__main__":
    unittest.main()
