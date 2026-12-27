"""Binary log reader checks, synthetic inputs only."""
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from check_step import trace_rows, compute_projection


def fixture(n):
    raw = bytearray(1812)
    trace = bytearray(240)
    struct.pack_into("<4I", trace, 0, 500, 1, n, n)
    struct.pack_into("<I", raw, 8, n)
    struct.pack_into("<3I", raw, 1788, *([2048*16]*3))
    for i in range(16):
        struct.pack_into("<3H", trace, 16+6*i, 2048, 2048, 2048)
        struct.pack_into("<H", trace, 112+2*i, 501+8*i)
    for i in range(n):
        s = i % 6
        struct.pack_into("<3H", raw, 96+6*i, 2060, 2042, 2042)
        struct.pack_into("<3H", trace, 144+6*s, 2048, 2048, 2048)
        struct.pack_into("<3H", trace, 180+6*s, 2060, 2042, 2042)
        struct.pack_into("<H", trace, 216+2*s, 700+160*i)
        struct.pack_into("<H", trace, 228+2*s, 741+160*i)
    return trace, raw


class StepLogTests(unittest.TestCase):
    def test_ring_and_projection(self):
        for n in (6, 24, 200, 250):
            trace, raw = fixture(n)
            rows = trace_rows(trace, raw, 1)
            self.assertEqual([r["index"] for r in rows[16::2]], list(range(n-6, n)))
            self.assertEqual(rows[-1]["at_us"], 741+160*(n-1))
            self.assertEqual(compute_projection(raw, 0, n, 1), (576*n, 0))

    def test_corruption(self):
        for offset in (4, 8, 16, 180, 229):
            trace, raw = fixture(6)
            trace[offset] ^= 1
            with self.assertRaises(ValueError):
                trace_rows(trace, raw, 1)


if __name__ == "__main__":
    unittest.main()
