"""Anonymous host-only coverage for offline step diagnostics."""
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import diagnose_step
import check_step


def trace_fixture():
    count = 6
    last = bytearray(360)
    trace = bytearray(240)
    struct.pack_into("<I", last, 8, count)
    struct.pack_into("<3I", last, len(last) - 24, 2048 * 16, 2048 * 16, 2048 * 16)
    struct.pack_into("<4I", trace, 0, 50, 1, count, count)
    for i in range(16):
        struct.pack_into("<3H", trace, 16 + i * 6, 2048, 2048, 2048)
        struct.pack_into("<H", trace, 112 + i * 2, 100 + i * 8)
    for i in range(count):
        slot = i
        post = (2060, 2042, 2042)
        struct.pack_into("<3H", last, 96 + i * 6, *post)
        struct.pack_into("<3H", trace, 144 + slot * 6, 2048, 2048, 2048)
        struct.pack_into("<3H", trace, 180 + slot * 6, *post)
        struct.pack_into("<H", trace, 216 + slot * 2, 300 + i * 160)
        struct.pack_into("<H", trace, 228 + slot * 2, 341 + i * 160)
    return bytes(trace), bytes(last)


class DiagnoseStepTests(unittest.TestCase):
    def test_trace_contains_six_pre_post_pairs_and_metrics(self):
        trace, last = trace_fixture()
        rows = check_step.trace_rows(trace, last, 1)
        self.assertEqual(len(rows), 28)
        self.assertEqual([row["kind"] for row in rows[-12:]], ["pre", "post"] * 6)
        pre = tuple(rows[-12][p] - 2048 for p in "UVW")
        post = tuple(rows[-11][p] - 2048 for p in "UVW")
        self.assertLess(abs(diagnose_step.metrics(pre, 1)[1]), 0.01)
        self.assertEqual(diagnose_step.metrics(post, 1), (12, 0))

    def test_diagnose_runs_validator_and_reports_trip(self):
        trace, last = trace_fixture()
        rows = [{"state": "response_trip", "pulses": 6, "high_mask": 1}]
        with tempfile.TemporaryDirectory() as temp:
            p = Path(temp) / "anonymous.log"
            p.write_text("placeholder", encoding="utf-8")
            with patch.object(check_step, "read_log", return_value={"last": last, "test": last, "trace": trace}) as read, \
                    patch.object(check_step, "decode", return_value=(1, rows)) as decode:
                report, failed = diagnose_step.diagnose(p, "1")
        read.assert_called_once_with(p)
        decode.assert_called_once()
        self.assertTrue(failed)
        self.assertIn("同脉冲横向差", report)
        self.assertIn("STOP", report)
        self.assertNotIn(str(p), report)


if __name__ == "__main__":
    unittest.main()
