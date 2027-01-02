"""No probe access. Negative cases must fail before a timing claim can be made."""

import json
import math
import re
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from verify_resources import POLICY, enforce, timing, check_releases
from analyze_velocity import metrics


class ResourceTests(unittest.TestCase):
    def test_fresh_idle_temperature_pair(self):
        from unittest.mock import MagicMock, patch
        import encoder_idle as idle
        import struct

        t = MagicMock()
        t.layout = {"board_report": 32, "supply_report": 48}
        t.word.return_value = 5
        board = [1] + [0] * 7 + [1510, 3254, 11757] + [0] * 5
        supply = [1, 3, 11757, 10350, 12800, 11757, 0, 0]
        t.read.side_effect = lambda addr, _: (
            struct.pack("<16I", *board) if addr == 32 else struct.pack("<8I", *supply)
        )
        with patch.object(idle, "idle"), patch.object(idle.time, "sleep"):
            t._read.return_value = struct.pack("<3I", 6, 1719, 1510)
            self.assertEqual(idle.power_sample(t, 80)["mcu_ts_mv"], 1366.09)
            t.write.assert_called_once_with(36, b"MVP1")
            for gen, ts, ref in ((5, 1719, 1510), (6, 4095, 1510), (6, 1719, 1509)):
                t._read.return_value = struct.pack("<3I", gen, ts, ref)
                with self.assertRaisesRegex(RuntimeError, "stale"):
                    idle.power_sample(t, 80)
            supply[6] = 1
            with self.assertRaisesRegex(RuntimeError, "supply"):
                idle.power_sample(t, 80)

    def test_weak_recovery_only_from_inhibited_latch(self):
        import encoder_idle as idle
        from unittest.mock import MagicMock, patch
        import struct

        report = dict(mode=0, capabilities=0, motion_fault=0, runtime_fault=3, snapshot_seq=12)
        board = [1, 0, 6, 13, 400] + [0] * 11
        sensor = [0x31534E45, 1, 12, 0, 2, 12, 0, 0]
        transport = MagicMock()
        transport.layout = {"board_report": 1, "sensor_report": 2, "upload": 3}
        listing = MagicMock()
        listing.read_text.return_value = "20002ee4 00000003 b cached_ssi"
        transport._read.return_value = (6947968).to_bytes(3, "big") + b"\xff"  # archived Mg=2
        regs = {0x4001080C: 32}
        transport.word.side_effect = lambda a: regs.get(a, 0)
        transport.read.side_effect = lambda a, n: (
            struct.pack("<16I", *board) if a == 1 else struct.pack("<8I", *sensor)
        )
        with patch("builtins.print"):
            self.assertTrue(idle.weak_reset_required(transport, report, listing))
            transport._read.assert_called_once_with(0x20002EE4, 4)
            transport._read.return_value = (6947969).to_bytes(3, "big") + b"\xff"
            with self.assertRaisesRegex(ValueError, "CRC"):
                idle.weak_reset_required(transport, report, listing)
            transport._read.return_value = (4914221).to_bytes(3, "big") + b"\xff"  # healthy
            with self.assertRaisesRegex(RuntimeError, "disagrees"):
                idle.weak_reset_required(transport, report, listing)
            transport._read.return_value = (6947968).to_bytes(3, "big") + b"\xff"
            regs[3] = 0x504F5453
            self.assertTrue(idle.weak_reset_required(transport, report, listing))
            regs[3] = 0
        for index, value in ((4, 10), (4, 1), (4, 0), (5, 11), (2, 10)):
            old = sensor[index]
            sensor[index] = value
            with self.assertRaises(RuntimeError):
                idle.weak_reset_required(transport, report)
            sensor[index] = old
        for address, value in (
            (3, 0x314F544D),
            (0x40012C20, 0x111),
            (0x40012C44, 32768),
            (0x40012C34, 900),
            (0x4001080C, 0),
        ):
            regs[address] = value
            with self.assertRaises(RuntimeError):
                idle.weak_reset_required(transport, report)
            regs[address] = 32 if address == 0x4001080C else 0
        with self.assertRaises(RuntimeError):
            idle.weak_reset_required(transport, dict(report, runtime_fault=4))
        board[2:5] = [0, 0, 0]
        self.assertFalse(idle.weak_reset_required(transport, dict(report, runtime_fault=0)))
        with (
            patch.object(idle.motor_lab, "connect"),
            patch.object(idle, "latched_word", return_value=6947968),
            patch.object(idle.motor_lab, "cube") as cube,
            patch.object(idle.motion_stlink, "StlinkMotionTransport", return_value=transport),
            patch.object(idle.time, "sleep"),
            patch("builtins.print"),
        ):
            transport.verify.return_value = dict(report, runtime_fault=0)
            idle.reset_weak_latch(None, None, lambda: False)
            cube.assert_not_called()
            board[2:5] = [6, 13, 400]
            transport.verify.return_value = report
            with self.assertRaises(InterruptedError):
                idle.reset_weak_latch(None, None, lambda: True)
            cube.assert_not_called()
            idle.reset_weak_latch(None, None, lambda: False)
            cube.assert_called_once_with("reset", Path.cwd())

    def test_cached_ssi_uses_aligned_swd(self):
        from unittest.mock import MagicMock
        import encoder_idle as idle
        from motion_stlink import StlinkMotionTransport

        for offset in range(4):
            probe, listing = MagicMock(), MagicMock()
            listing.read_text.return_value = f"2000000{offset} 00000003 b cached_ssi"
            buf = bytearray([255] * 8)
            buf[offset:offset+3] = (6947968).to_bytes(3, "big")
            probe.read_mem32.side_effect = lambda a, n, *_: buf[:n]
            t = StlinkMotionTransport(probe, b"", dict(upload=0, report=0))
            self.assertEqual(idle.latched_word(t, listing), 6947968)
            probe.read_mem32.assert_called_once_with(0x20000000, 4 if offset < 2 else 8, 0, 0)

    def test_inhibited_watch_and_recovery(self):
        import encoder_idle as idle
        from unittest.mock import patch
        from contextlib import redirect_stdout
        from io import StringIO

        def frame(angle, mg):
            data = (angle << 10) | (mg << 6)
            rem = data
            for bit in range(23, 5, -1):
                if rem & (1 << bit):
                    rem ^= 0x43 << (bit - 6)
            return [data | rem] * 16

        now = [0]

        def wait(seconds):
            now[0] += seconds

        ok = frame(897, 0)
        weak = frame(897, 2)

        def attempt(batches, stop=False):
            with (
                patch.object(idle, "idle"),
                patch.object(idle, "address", return_value=16),
                patch.object(idle, "environment_address", return_value=None),
                patch.object(idle, "power_sample", return_value={"cells": 3}),
                patch.object(idle, "capture", side_effect=batches),
                redirect_stdout(StringIO()),
            ):
                return idle.watch(None, None, 2, lambda: stop, clock=lambda: now[0], sleep=wait)

        observed = attempt([weak, weak, ok, ok] + [ok] * 8)
        self.assertEqual(observed["clean_frames"], 128)
        self.assertTrue(observed["watch"]["weak_seen"])
        self.assertEqual(observed["watch"]["batches_by_mhz"][9]["weak"], 1)
        with self.assertRaisesRegex(ValueError, "persistent weak"):
            attempt([ok, ok, weak, ok] + [ok] * 8)
        with self.assertRaisesRegex(ValueError, "recurred"):
            attempt([ok] * 4 + [weak] + [ok] * 8)
        with self.assertRaisesRegex(ValueError, "persistent weak"):
            attempt([weak] * 4)
        with self.assertRaisesRegex(ValueError, "lost"):
            attempt([frame(897, 10)])
        with self.assertRaisesRegex(ValueError, "CRC"):
            attempt([[ok[0] ^ 1] * 16])
        with self.assertRaisesRegex(ValueError, "drift"):
            attempt([ok, ok, ok, frame(906, 0)])
        # Both windows can be individually steady while their centers jump.
        with self.assertRaisesRegex(ValueError, "drift between"):
            attempt([ok] * 4 + [frame(906, 0)] * 8)
        self.assertEqual(attempt([frame(16383, 0)] * 4 + [frame(1, 0)] * 8)["combined_span_counts"], 2)
        self.assertEqual(attempt([ok] * 4 + [frame(905, 0)] * 8)["combined_span_counts"], 8)
        with self.assertRaises(InterruptedError):
            attempt([], True)

    def test_paired_trip(self):
        from servo_evidence import paired_trip
        import struct

        def record(flags, ranks, limit=227):
            return struct.pack("<4I16H", 0x31544650, 2, 281, flags, *ranks, *([2070]*7), 1116, limit)

        self.assertIsNone(paired_trip(bytes(48)))
        sample = [2070, 2297, 1843, 2070, 2298, 1842, 2070]
        fault = paired_trip(record(2, sample))
        self.assertEqual(fault["outside_guard"], ["adc2_w", "adc2_u"])
        self.assertEqual(fault["adc1"] + fault["adc2"], sample)
        for flags, status in ((3, "missing_adc2"), (6, "late_conversion")):
            fault = paired_trip(record(flags, sample))
            self.assertEqual(fault["status"], status)
            self.assertNotIn("adc1", fault)
            self.assertNotIn("adc2", fault)
        with self.assertRaisesRegex(ValueError, "guard"):
            paired_trip(record(2, sample, 0))

    def test_paired_residual_wrap(self):
        import struct
        from servo_evidence import attach_paired_ranks

        raw = bytearray(280)
        struct.pack_into("<4h", raw, 0, -2, 1, -3, 4)
        log = {"total": 25, "events": []}
        for n in [1] + list(range(10, 26)):
            slot = 0 if n == 1 else 1 + (n - 2) % 16
            u = 2000 + n
            struct.pack_into("<8H", raw, 8 + slot * 16, 2030, 2048, 2045, u, 2048, u + 2, 2047, 1)
            log["events"].append({"raw": [u, 2048, 2045, 1100]})
        attach_paired_ranks(log, raw)
        self.assertEqual(log["events"][-1]["adc1"][-1], 2025)
        self.assertEqual(log["events"][1]["adc2"][1], 2012)
        with self.assertRaisesRegex(ValueError, "inconsistent"):
            attach_paired_ranks({"total": 1, "events": [{"raw": [0, 1, 2, 3]}]}, raw)

    def test_residual_decoder(self):
        from servo_evidence import residual_log
        import struct

        buf = bytearray(276)
        zero = (2072, 2072, 2074, 2074, 2064, 2060, 3, 5)
        trip = (0x4D415452, 3, 382329)
        self.assertIsNone(residual_log(buf, zero, 3254, 0, trip))
        struct.pack_into("<I", buf, 0, 0x33434441)
        struct.pack_into("<I6H", buf, 4, 382328, 2083, 2062, 2101, 1134, 7325, 63193)
        event = residual_log(buf, zero, 3254, 1, trip)["events"][0]
        self.assertEqual(event["ma"], [6, -1, 27])
        self.assertEqual(event["residual_ma"], 32)
        self.assertTrue(event["consecutive_trip"])
        self.assertFalse(residual_log(buf, zero, 3254, 1, (0, 0, 0))["events"][0]["consecutive_trip"])
        with self.assertRaises(ValueError):
            residual_log(buf, zero, 3254, 2, trip)

    def test_field_calibration_binding(self):
        from electrical_travel import REMOUNT_SHA256, FieldTravel, field_profile

        old = field_profile(POLICY["accepted_bins"]["release/servo_field_3s_20261231"])
        new = field_profile(REMOUNT_SHA256)
        self.assertEqual((old["electrical_zero"], new["electrical_zero"]), (398, 14649))
        for x in (0, 398, 7004, 16383):
            phase = ((x - 398) * 28) % 65536
            anchor = dict(raw_angle=(x - 2133) % 16384, phase=phase)
            FieldTravel(new, anchor, 2, 3000, 3)
            with self.assertRaisesRegex(ValueError, "calibration"):
                FieldTravel(old, anchor, 2, 3000, 3)

    def test_field_cruise(self):
        from electrical_travel import require_continuous_field
        samples = [dict(index=i, elapsed_ms=4000*i+t,
                        position=16380+sign*round(t*16384/3500))
                   for i,sign in enumerate((1,-1)) for t in range(0,3000,60)]
        rows = dict(START=[dict(ehz=hz,duration_ms=3000) for hz in (2,-2)],
                    PREPARED=[dict(supply=dict(cells=3))], SAMPLE=samples)
        result = require_continuous_field(rows)
        for i,sign in enumerate((1,-1)):
            self.assertAlmostEqual(result[i]["rpm"],sign*120/7,places=2)
        for delta in (0,-1):
            bad = [dict(s) for s in samples]
            bad[30]["position"] = bad[29]["position"] + delta
            with self.assertRaisesRegex(ValueError, "stationary or reversed"):
                require_continuous_field(dict(rows,SAMPLE=bad))
        with self.assertRaisesRegex(ValueError, "coverage"):
            require_continuous_field(dict(rows,SAMPLE=samples[:-5]))
        with self.assertRaisesRegex(ValueError, "direction"):
            require_continuous_field(dict(rows,START=rows["START"][:1]))

    def test_idle_encoder(self):
        from unittest.mock import patch
        import encoder_idle as idle

        self.assertEqual(idle.decode(6947968), (6785, 2))
        for bad in (0, 0xFFFFFF, 6947969):
            with self.assertRaises(ValueError):
                idle.decode(bad)
        with (
            patch.object(idle, "address", return_value=16),
            patch.object(idle, "idle"),
            patch.object(idle, "capture", return_value=[6947968] * 16),
            patch.object(idle, "decode") as decoded,
        ):

            def verify(stop=False):
                return idle.qualify(None, None, lambda: stop, sleep=lambda _: None, clock=lambda: 0)

            decoded.side_effect = [(6785, 2)] * 16 + [(16383, 0), (0, 0)] * 64
            self.assertEqual(verify(), dict(clean_frames=128, weak_batches=1, span_counts=1))
            decoded.side_effect = None
            for mg in (1, 2, 3, 8, 10):
                decoded.return_value = (6785, mg)
                with self.assertRaises(ValueError):
                    verify()
            with self.assertRaises(InterruptedError):
                verify(True)
            decoded.side_effect = [(6785, 0), (6812, 0)] * 8
            with self.assertRaisesRegex(ValueError, "jitter"):
                verify()

    def test_current_shutdown(self):
        from servo_trial import check_shutdown

        final = dict(mode=0, motion_fault=0, runtime_fault=0)
        board = [0] * 16
        board[2] = 4
        check_shutdown(final, board, [[0]])
        for key in final:
            with self.assertRaises(ValueError):
                check_shutdown(dict(final, **{key: 1}), board, [[0]])
        with self.assertRaises(ValueError):
            check_shutdown(final, board, [[1]])
        board[3] = 13
        with self.assertRaises(ValueError):
            check_shutdown(final, board, [[0]])

    def test_electrical_turns_and_slip(self):
        from electrical_travel import FieldTravel

        profile = dict(pole_pairs=7, encoder_direction=1, electrical_zero=398)
        anchor = dict(raw_angle=16200, phase=((16200 - 398) * 28) % 65536)
        for sign in (-1, 1):
            tracker = FieldTravel(profile, anchor, 2 * sign, 3000, 3)
            for i in range(47):
                turns = sign * min(i / 10, 4.55)
                pos = 16200 + round(turns * 16384 / 7)
                tracker.update(
                    dict(
                        elapsed_ms=50 * i,
                        position=pos,
                        raw_angle=pos % 16384,
                        crc_ok=True,
                        mg=0,
                        phase16=(anchor["phase"] + round(turns * 65536)) % 65536,
                    )
                )
            self.assertAlmostEqual(tracker.finish()["rotor_turns"], sign * 0.65, places=4)
            held = FieldTravel(profile, anchor, 2 * sign, 3000, 3)
            with self.assertRaisesRegex(ValueError, "tracking error"):
                for i in range(11):
                    held.update(
                        dict(
                            elapsed_ms=50 * i,
                            position=16200,
                            raw_angle=16200,
                            crc_ok=True,
                            mg=0,
                            phase16=(anchor["phase"] + round(sign * i * 65536 / 10)) % 65536,
                        )
                    )
            partial = FieldTravel(profile, anchor, 2 * sign, 3000, 3)
            with self.assertRaisesRegex(ValueError, "travel"):
                partial.finish()
            sample = dict(
                elapsed_ms=1, position=16200, raw_angle=16200, crc_ok=True, mg=0, phase16=anchor["phase"]
            )
            for changes in (dict(mg=2), dict(crc_ok=False), dict(raw_angle=0)):
                with self.assertRaisesRegex(ValueError, "encoder"):
                    partial.update(dict(sample, **changes))
            partial.update(sample)
            with self.assertRaisesRegex(ValueError, "interval"):
                partial.update(dict(sample, elapsed_ms=202))

    def test_unloaded_current_limits(self):
        from test_motion_profile import good_profile
        from servo_trial import check_command

        profile = good_profile()
        for sign in (-1, 1):
            check_command(profile, "current", sign * 20, 20)
            for ma, ms in [(40, 300), (21, 20), (20, 21), (20, 9)]:
                with self.assertRaises(ValueError):
                    check_command(profile, "current", sign * ma, ms)
        profile["outer"]["max_current"] = 15
        with self.assertRaises(ValueError):
            check_command(profile, "current", 16, 20)

    def test_board_pulse_duration(self):
        from servo_trial import current_pulse

        history = [[16380 + i, 1000, 20, 18] for i in range(20)]
        pulse = current_pulse(history, 20, 20)
        self.assertEqual(pulse["peak_travel_counts"], 19)
        self.assertEqual(pulse["peak_tracking_error_ma"], 2)
        history = [[(32760 + i + 32768) % 65536 - 32768, 1000, 20, 18] for i in range(20)]
        self.assertEqual(current_pulse(history, 20, 20)["peak_travel_counts"], 19)
        for count in (0, 19, 21, 34):
            with self.assertRaises(ValueError):
                current_pulse(history[:count], count, 20)

    def test_full_turn_map(self):
        # Measured Q-current fit, with DC and direction-dependent friction removed.
        harmonics = [
            (12, 9.6, -1.6),
            (14, 24.4, -0.9),
            (24, -13.9, 11.4),
            (28, -3.1, -5.8),
            (36, 14.9, 11.2),
            (48, 0.1, -2.9),
            (82, -2.0, 6.5),
            (84, -37.5, -0.1),
            (168, -0.6, 3.0),
        ]

        def torque(count):
            t = count * math.pi / 8192
            u = t + (-30 - 37 * math.sin(t) - 8 * math.cos(t) - 7 * math.sin(2 * t)) * math.pi / 8192
            return round(sum(c * math.cos(n * u) + s * math.sin(n * u) for n, c, s in harmonics))

        header = Path(__file__).resolve().parents[2] / "Core/Inc/servo_config.h"
        body = header.read_text(encoding="utf-8").split("servo_ripple_table[1024]={")[1].split("};")[0]
        table = [int(x) for x in re.findall(r"-?\d+", body)]
        self.assertEqual(table, [torque(i * 16) for i in range(1024)])
        self.assertTrue(all(abs(x) <= 96 for x in table))
        self.assertEqual(torque(16384), table[0])

    def test_release_identity(self):
        check_releases()

    def test_field_release_rejects_modified_inputs(self):
        from tempfile import TemporaryDirectory
        from unittest.mock import patch
        import shutil
        import verify_servo_baseline as baseline

        with TemporaryDirectory() as tmp:
            copy = Path(tmp) / "kit"
            copy.mkdir()
            for name in baseline.FIELD_LOCK:
                shutil.copyfile(baseline.FIELD_PACKAGE / name, copy / name)
            with patch.object(baseline, "FIELD_PACKAGE", copy):
                baseline.verify_package(field=True)
                for name in baseline.FIELD_LOCK:
                    with self.subTest(name=name):
                        p = copy / name
                        data = p.read_bytes()
                        p.write_bytes(data + b"!")
                        with self.assertRaisesRegex(ValueError, "frozen servo file changed"):
                            baseline.verify_package(field=True)
                        p.write_bytes(data)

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
        # A fully timed electrical command can still miss a field revolution.
        phase = ((16000 - 398) * 28) % 65536
        electrical = dict(
            log,
            START=dict(log["START"], ehz=2, duration_ms=3000),
            DONE=dict(log["DONE"], trial_ms=3100),
            ANCHOR=dict(index=0, raw_angle=16000, phase=phase),
            PREPARED=dict(supply=dict(cells=3)),
        )
        del electrical["SAMPLE"]

        def trial(follows):
            records = [encode(electrical)]
            for i in range(47):
                turns = min(i / 10, 4.55)
                pos = 16000 + (round(turns * 16384 / 7) if follows else 0)
                records.append(
                    encode(
                        dict(
                            SAMPLE=dict(
                                index=0,
                                crc_ok=True,
                                mg=0,
                                raw_angle=pos % 16384,
                                position=pos,
                                elapsed_ms=i * 50,
                                phase16=(phase + round(turns * 65536)) % 65536,
                            )
                        )
                    )
                )
            return "\n".join(records)

        self.assertEqual(timing(trial(True), digest)["peak_cycles"], 2880)
        with self.assertRaisesRegex(ValueError, "tracking error"):
            timing(trial(False), digest)
        with self.assertRaisesRegex(ValueError, "inconsistent travel"):
            timing(trial(True) + '\nTRAVEL={"index":0}', digest)
        for key, value in (
            ("HIGHZ", False),
            ("SERVO", dict(log["SERVO"], slot_cycles=[2850] * 20)),
            ("SERVO", dict(log["SERVO"], observed_used=1352, untouched=184)),
            ("IMAGE_SHA256", "old"),
            ("motion_pwm_callback_fault", [1]),
            ("DONE", dict(log["DONE"], trial_ms=50)),
            ("STOP_FILE_SEEN", {}),
            ("STOP_REQUESTED", True),
            ("TRIAL_REJECTED", "lost synchronism"),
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

    def test_velocity_and_travel(self):
        # Start 700 ms after boot. Motion before the 400 ms settling point
        # must not bias the steady-state fit. Target units are counts/s.
        def trace(sign, step, stall=False, count=16):
            target = sign * 1500
            common = dict(session=8, seq=1, target=target, index=0, motion_fault=0, runtime_fault=0)
            data = dict(
                IMAGE_SHA256="0" * 64,
                BOARD=[1, 0, 4, 0, 40000, 0, 2800, 0, 0, 0, 0, 0, 5, 3594, 3606, 0],
                HIGHZ=True,
                FINAL={"motion": dict(common, mode=0)},
                motion_board_first_fault=[0] * 16,
                motion_adc_trip=[0] * 16,
                motion_pwm_callback_fault=[0],
                START=dict(mode="velocity", index=0, target=target, duration_ms=count * 100),
                DONE=dict(common, mode=0, accepted=1, rejected=0, trial_ms=count * 100 + 50),
            )
            lines = [k + "=" + json.dumps(v) for k, v in data.items()]
            for i in range(count):
                pos = sign * step * (i if count > 16 else max(0, (min(i, 11) if stall else i) - 4))
                row = dict(
                    common,
                    position=pos,
                    raw_angle=pos % 16384,
                    elapsed_ms=700 + i * 100,
                    held=True,
                    crc_ok=True,
                    mode=2,
                    iq=10,
                    iq_ma=8,
                    snapshot_seq=2 * i + 2,
                )
                lines.append("SAMPLE=" + json.dumps(row))
            return "\n".join(lines)

        for sign in (-1, 1):
            run = trace(sign, 150)
            result = metrics(run, "0" * 64)
            self.assertAlmostEqual(result["measured_rpm"], sign * 5.4932, places=4)
            self.assertEqual(result["failures"], [])
            self.assertIn("incomplete mechanical turn", metrics(run, "0" * 64, full_turn=True)["failures"])
            full = trace(sign, 150, count=125)
            self.assertEqual(metrics(full, "0" * 64, full_turn=True)["failures"], [])
            bad = full.replace('"raw_angle": 0,', '"raw_angle": 19,', 1)
            self.assertIn("encoder wrap mismatch", metrics(bad, "0" * 64, full_turn=True)["failures"])
            self.assertEqual(metrics(trace(sign, 120), "0" * 64)["error_pct"], 20)
            self.assertIn("stationary window", metrics(trace(sign, 150, True), "0" * 64)["failures"])
            self.assertIn("wrong direction or no travel", metrics(trace(sign, -150), "0" * 64)["failures"])
            with self.assertRaises(ValueError):
                metrics(run, "1" * 64)
            with self.assertRaises(ValueError):
                metrics(run.replace('"crc_ok": true', '"crc_ok": false'), "0" * 64)


if __name__ == "__main__":
    unittest.main()
