"""Synthetic, host-only regression coverage for paired alignment analysis."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import analyze_alignment as alignment


class AlignmentAnalysisTests(unittest.TestCase):
    def test_opposite_pair_half_difference_cancels_static_offset(self):
        # Each column has a distinct response plus a fixed channel offset.
        response = ((12.0, 1.0, 0.0), (0.5, 10.0, 1.0), (0.0, 0.5, 8.0))
        bias = (7.0, -3.0, 2.0)
        vectors = [None] * 6
        for positive, negative, axis in alignment.PAIRS:
            vectors[positive] = tuple(bias[r] + response[r][axis] for r in range(3))
            vectors[negative] = tuple(bias[r] - response[r][axis] for r in range(3))
        matrix, offsets = alignment.paired_matrix(vectors)
        self.assertEqual(matrix, [list(row) for row in response])
        self.assertEqual(offsets, [[bias[r]] * 3 for r in range(3)])
        result = alignment.classify(matrix)
        self.assertEqual(result["dominant"], [0, 1, 2])
        self.assertEqual(result["reversed"], [])
        self.assertEqual(result["weak"], [])

    def test_detects_swapped_channel_inversion_and_weak_axis(self):
        matrix = [[-12.0, 1.0, 0.0], [0.0, 2.5, 0.0], [0.0, 10.0, 0.1]]
        result = alignment.classify(matrix)
        self.assertEqual(result["dominant"], [0, 2, 2])
        self.assertEqual(result["reversed"], ["U"])
        self.assertEqual(result["weak"], ["W"])
        self.assertFalse(result["mapping_ok"])
        self.assertIsNone(result["gain_ratio"])


if __name__ == "__main__":
    unittest.main()
