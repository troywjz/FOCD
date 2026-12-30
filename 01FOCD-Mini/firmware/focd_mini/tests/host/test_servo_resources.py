"""No probe access. Negative cases must fail before a timing claim can be made."""

import json
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from verify_resources import POLICY, enforce, timing, check_releases


class ResourceTests(unittest.TestCase):
    def test_release_identity(self):
        check_releases()

    def test_limits_and_missing_frames(self):
        metrics = {
            "sram_bytes": POLICY["sram_max_bytes"],
            "flash_bytes": 46000,
            "ram_code_bytes": 10400,
            "stack_bytes": POLICY["stack_bytes"],
            "heap_bytes": 512,
            "gcc_frames": POLICY["max_function_stack_bytes"],
        }
        enforce(metrics)
        for key, value in (
            ("sram_bytes", metrics["sram_bytes"] + 1),
            ("flash_bytes", 65537),
            ("ram_code_bytes", 11111),
            ("stack_bytes", 1024),
            ("heap_bytes", 0),
            ("gcc_frames", {}),
        ):
            with self.subTest(key=key), self.assertRaises(ValueError):
                enforce(dict(metrics, **{key: value}))

    def test_board_timing(self):
        digest = "0" * 64
        board = [1, 0, 4, 0, 60000, 3000000, 2880, 900, 1500, 3300, 9800, 0, 5, 3598, 3602, 0]
        log = dict(
            IMAGE_SHA256=digest,
            BOARD=board,
            HIGHZ=True,
            SERVO=dict(slot_cycles=[2880] * 20, reserve=1536, observed_used=1132, untouched=404),
            FINAL={"motion": {"mode": 0, "motion_fault": 0, "runtime_fault": 0}},
            START={"index": 0, "duration_ms": 1000},
            SAMPLE={"index": 0, "crc_ok": True},
            DONE={"index": 0, "trial_ms": 1005, "mode": 0, "motion_fault": 0, "runtime_fault": 0},
            motion_board_first_fault=[0] * 16,
            motion_adc_trip=[0] * 16,
            motion_pwm_callback_fault=[0],
        )

        def encode(row):
            return "\n".join(k + "=" + json.dumps(v) for k, v in row.items())

        self.assertEqual(timing(encode(log), digest)["peak_cycles"], 2880)
        for key, value in (
            ("HIGHZ", False),
            ("SERVO", dict(log["SERVO"], slot_cycles=[2850] * 20)),
            ("SERVO", dict(log["SERVO"], observed_used=1352, untouched=184)),
            ("IMAGE_SHA256", "old"),
            ("motion_pwm_callback_fault", [1]),
            ("DONE", dict(log["DONE"], trial_ms=50)),
            ("STOP_FILE_SEEN", {}),
            ("DONE", dict(log["DONE"], runtime_fault=12)),
            ("SAMPLE", {"index": 1, "crc_ok": True}),
        ):
            with self.subTest(key=key), self.assertRaises(ValueError):
                timing(encode(dict(log, **{key: value})), digest)
        for key in ("BOARD", "IMAGE_SHA256", "HIGHZ", "SAMPLE", "START", "DONE"):
            with self.subTest(key=key), self.assertRaises(ValueError):
                timing(encode({k: v for k, v in log.items() if k != key}), digest)
        for index, value in ((3, 17), (4, 5), (6, 0), (6, 2881), (13, 3400), (15, 9)):
            changed = board.copy()
            changed[index] = value
            with self.subTest(index=index, value=value), self.assertRaises(ValueError):
                timing(encode(dict(log, BOARD=changed)), digest)
        with self.assertRaises(ValueError):
            timing(encode(log) + "\n" + encode(log), digest)


if __name__ == "__main__":
    unittest.main()
