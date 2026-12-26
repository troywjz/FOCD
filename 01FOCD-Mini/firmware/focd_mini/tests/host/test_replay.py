"""Offline CLI integration. No imported scores or hardware."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_midi_events import smf, tempo, track

EXE = Path(sys.argv.pop(1)).resolve()
TOOLS = Path(__file__).resolve().parents[2] / "tools"


def cli(tool, *args, success=True):
    result = subprocess.run([sys.executable, "-B", TOOLS / tool, *args],
                            capture_output=True, text=True, timeout=30)
    if success != (result.returncode == 0):
        raise AssertionError((result.returncode, result.stderr))
    return result


class ReplayTests(unittest.TestCase):
    def replay(self, *args, success=True):
        return cli("replay.py", "--exe", EXE, *args, success=success)

    def test_midi_and_csv_identical(self):
        # Independent sustained test frequencies crossing a tempo boundary.
        raw = smf(track([(0, tempo(500000)), (240, tempo(250000))]),
                  track([(0, b"\x90\x45\x64"), (120, b"\x91\x51\x40"),
                         (120, b"\x80\x45\x00"), (240, b"\x81\x51\x00")]))
        with tempfile.TemporaryDirectory() as d:
            source = Path(d) / "stimulus.mid"
            source.write_bytes(raw)
            csv = Path(d) / "events.csv"
            report = Path(d) / "model.html"
            cli("midi_events.py", source, csv)
            a = json.loads(self.replay("--input", source, "--report", report).stdout)
            b = json.loads(self.replay("--input", csv).stdout)
            self.assertEqual(a, b)
            self.assertEqual((a["score_ticks"], a["ticks"], a["max_voices"]), (7500, 7700, 2))
            self.assertLessEqual(a["peak_ref_ma"], 300)
            self.assertLess(a["iq_rms_ma"], 5)
            self.assertGreater(a["peak_id_ma"], 50)
            self.assertTrue(600 <= a["ccr_min"] <= a["ccr_max"] <= 1200)
            page = report.read_text(encoding="utf-8")
            self.assertEqual(page.count("<svg "), 2)
            self.replay("--input", source, "--report", report, success=False)
            self.assertEqual(report.read_text(encoding="utf-8"), page)
            self.assertEqual(source.read_bytes(), raw)

    def test_overlap_opt_in(self):
        with tempfile.TemporaryDirectory() as d:
            csv = Path(d) / "events.csv"
            csv.write_text("start_tick,duration_ticks,freq_mhz,velocity\n" +
                           "0,2000,440000,80\n"*5, encoding="ascii")
            self.assertIn("more than 4 voices", self.replay("--input", csv, success=False).stderr)
            out = json.loads(self.replay("--input", csv, "--reduce").stdout)
            self.assertEqual((out["events"], out["omitted"], out["max_voices"]), (4, 1, 4))

    def test_load_variation_and_stops(self):
        for r, l, v in [(600, 300, 10000), (800, 400, 12000), (1100, 600, 16000)]:
            stats = json.loads(self.replay("--demo", "--compare", "--r-mohm", str(r),
                               "--l-uh", str(l), "--bus-mv", str(v)).stdout)
            self.assertEqual(stats["ticks"], 27200)
            self.assertEqual(stats["max_voices"], 4)
            self.assertLess(stats["iq_rms_ma"], 5)
            self.assertLess(stats["error_rms_ma"], stats["pi_only_error_rms_ma"])
        self.replay("--demo", "--bus-mv", "7000", success=False)
        self.replay("--demo", "--peak-ma", "1201", success=False)

    def test_invalid_raw_event_input(self):
        header = "start_tick,duration_ticks,freq_mhz,velocity\n"
        for row in ["", "-1,20,123,10", "0,2,3,500", "0,2,440000,90,5",
                    "0,4294967296,123,10", "0,200,123,10\n0,0,100,2"]:
            p = subprocess.run([EXE], input=header+row+"\n", text=True, capture_output=True)
            self.assertNotEqual(p.returncode, 0)

    def test_clipping_requires_opt_in_to_reduce(self):
        with tempfile.TemporaryDirectory() as d:
            csv = Path(d) / "high.csv"
            csv.write_text("start_tick,duration_ticks,freq_mhz,velocity\n0,20000,3520000,127\n",
                           encoding="ascii")
            first = json.loads(self.replay("--input", csv, "--compare").stdout)
            fitted = json.loads(self.replay("--input", csv, "--compare", "--fit").stdout)
            self.assertGreater(first["saturated_ticks"], 0)
            self.assertEqual(first["saturated_ticks"], fitted["initial_clips"])
            self.assertLess(fitted["budget_ma"], first["budget_ma"])
            self.assertEqual(fitted["saturated_ticks"], 0)
            self.assertEqual(fitted["ticks"], first["ticks"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
