import unittest
from pathlib import Path

import numpy as np

from export_vectors import pack_vectors
from festa_model import prepare_frame, prepare_hex


class ExportTests(unittest.TestCase):
    def test_packed_signed_coordinates(self):
        raw = np.array([[1, -1, -1.5, 1], [1, -1, -1.25, 0]], dtype=np.float32)
        stimulus, expected = pack_vectors(prepare_frame(raw))
        self.assertEqual(stimulus.tolist(), [0x0010FFF0FFE8FFFF, 0x0010FFF0FFEC0000])
        self.assertEqual(expected.tolist(), [0x82600001, 0x02600001])

    def test_committed_baseline_fixture(self):
        root = Path(__file__).resolve().parents[1]
        input_path = root / "input_stimulus.hex"
        output_path = root / "expected_output.hex"
        stimulus, expected = pack_vectors(prepare_hex(input_path))
        for words, path in ((stimulus, input_path), (expected, output_path)):
            with path.open() as handle:
                reference = np.array([int(line, 16) for line in handle], dtype=words.dtype)
            np.testing.assert_array_equal(words, reference)


if __name__ == "__main__":
    unittest.main()
