"""Pure host tests for sensored calibration math and evidence rejection."""
import math
import json
import struct
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import sensored_calibration as calibration


def sweep(trace, sign, *, zero=16340, poles=7, count=32, turns=2.25):
    records = []
    n = count
    for i in range(n):
        phase_u = round(sign * turns * 65536 * i / (n - 1))
        phase = phase_u % 65536
        # phase = (raw-zero)*direction*poles*4. Simulated direction is +1.
        raw = round(zero + phase_u / (poles * 4)) % 16384
        records.append({"trace": trace, "time_s": i * 0.02, "phase16": phase,
                        "raw_angle": raw, "crc_ok": True, "mg": 0, "stage": "sweep"})
    return records


def hold(*, zero=16382, count=12):
    return [{"time_s": i * 0.03, "phase16": 0, "raw_angle": (zero + (i % 3 == 0)) % 16384,
             "crc_ok": True, "mg": "ok", "stage": "hold"} for i in range(count)]


class SensoredCalibrationTests(unittest.TestCase):
    def test_circular_unwrap_crosses_zero_both_ways(self):
        self.assertEqual(calibration.unwrap_circular([16380, 2, 10], 16384), [16380, 16386, 16394])
        self.assertEqual(calibration.unwrap_circular([4, 16380, 16370], 16384), [4, -4, -14])

    def test_forward_reverse_and_phase_zero_hold_are_accepted(self):
        result = calibration.analyze(sweep("fwd", 1) + sweep("rev", -1) + hold(), direction=1, poles=7)
        self.assertEqual(result.direction, 1)
        self.assertEqual(result.poles, 7)
        self.assertTrue(result.stable)
        self.assertEqual(len(result.fits), 2)
        self.assertGreater(result.electrical_coverage_turns, 2.2)
        self.assertIn(result.zero_count, (16381, 16382, 16383))

    def test_reverse_direction_mapping_accepted(self):
        records = []
        for name, sweep_sign in (("forward", 1), ("reverse", -1)):
            group = []
            for i in range(32):
                phase_u = round(sweep_sign * 2.25 * 65536 * i / 31)
                raw = round(3000 - phase_u / (5 * 4)) % 16384
                group.append({"trace": name, "time_s": i*.02, "phase16": phase_u % 65536,
                              "raw_angle": raw, "crc_ok": True, "mg": 0, "stage": "sweep"})
            records += group
        # The trace formula's anchor is supplied by a fixed phase-zero hold.
        records += hold(zero=3000)
        result = calibration.analyze(records, direction=-1, poles=5)
        self.assertEqual(result.direction, -1)

    def test_rejects_too_little_motion_and_discontinuous_counts(self):
        tiny = sweep("tiny", 1, count=32, turns=.25)
        with self.assertRaises(calibration.CalibrationError):
            calibration.fit_trace(tiny, direction=1, poles=7)
        bad = sweep("bad", 1)
        bad[15]["raw_angle"] = (bad[14]["raw_angle"] + 9000) % 16384
        with self.assertRaises(calibration.CalibrationError):
            calibration.fit_trace(bad, direction=1, poles=7)

    def test_rejects_phase_lag_reversal_and_direction_mismatch(self):
        bad = sweep("lag", 1)
        bad[17:] = list(reversed(bad[17:]))
        with self.assertRaises(calibration.CalibrationError):
            calibration.fit_trace(bad, direction=1, poles=7)
        with self.assertRaises(calibration.CalibrationError):
            calibration.fit_trace(sweep("wrong", 1), direction=-1, poles=7, sweep_direction=-1)

    def test_rejects_sensor_faults_missing_crc_and_invalid_counts(self):
        for field, value in (("mg", "weak"), ("mg", "strong"), ("mg", "lost"), ("crc_ok", False)):
            records = sweep("fault", 1)
            records[5][field] = value
            with self.assertRaises(calibration.CalibrationError):
                calibration.fit_trace(records, direction=1, poles=7)
        for raw in (-1, 16384, 999999):
            records = sweep("range", 1)
            records[5]["raw_angle"] = raw
            with self.assertRaises(calibration.CalibrationError):
                calibration.fit_trace(records, direction=1, poles=7)

    def test_no_fabricated_success_for_single_sweep_or_missing_hold(self):
        with self.assertRaises(calibration.CalibrationError):
            calibration.analyze(sweep("only", 1) + hold(), direction=1, poles=7)
        with self.assertRaises(calibration.CalibrationError):
            calibration.analyze(sweep("fwd", 1) + sweep("rev", -1), direction=1, poles=7)

    def test_invalid_configuration_is_rejected(self):
        with self.assertRaises(calibration.CalibrationError):
            calibration.fit_trace(sweep("fwd", 1), direction=0, poles=7)
        with self.assertRaises(calibration.CalibrationError):
            calibration.fit_trace(sweep("fwd", 1), direction=1, poles=0)


    def test_sweep_direction_survives_more_than_half_turn_remainder(self):
        records = sweep("forward", 1, turns=2.75) + sweep("reverse", -1, turns=2.75) + hold()
        result = calibration.analyze(records, direction=1, poles=7)
        self.assertTrue(result.stable)

    def test_adjacent_pole_counts_are_rejected(self):
        for actual in (6, 8):
            with self.subTest(actual=actual), self.assertRaises(calibration.CalibrationError):
                calibration.fit_trace(sweep("forward", 1, poles=actual), direction=1, poles=7)

    def test_half_electrical_turn_anchor_mismatch_is_rejected(self):
        zero = 4000
        records = sweep("forward", 1, zero=zero) + sweep("reverse", -1, zero=zero)
        half_electrical_turn = round(16384 / (2 * 7))
        records += hold(zero=zero + half_electrical_turn)
        with self.assertRaisesRegex(calibration.CalibrationError, "zero anchor"):
            calibration.analyze(records, direction=1, poles=7)

    def test_missing_phase_is_rejected_as_invalid_evidence(self):
        records = sweep("forward", 1) + sweep("reverse", -1) + hold()
        del records[0]["phase16"]
        with self.assertRaisesRegex(calibration.CalibrationError, "phase16"):
            calibration.analyze(records, direction=1, poles=7)

    def test_hold_jitter_uses_electrical_not_mechanical_angle(self):
        records = hold(zero=4000)
        for i, record in enumerate(records):
            record["raw_angle"] = 4000 + (73 if i % 2 else 0)
        calibration.estimate_zero_count(records, direction=1, poles=7)
        records[-1]["raw_angle"] = 4074
        with self.assertRaisesRegex(calibration.CalibrationError, "rotor moved"):
            calibration.estimate_zero_count(records, direction=1, poles=7)

    def test_small_opposite_sweep_lags_are_recorded(self):
        zero = 4000
        records = []
        for name, sign in (("forward", 1), ("reverse", -1)):
            trace = sweep(name, sign, zero=zero)
            for record in trace:
                record["raw_angle"] = (record["raw_angle"] - sign * 50) % 16384
            records += trace
        result = calibration.analyze(records + hold(zero=zero), direction=1, poles=7)
        self.assertGreater(result.fits[0].anchor_bias_phase, 0)
        self.assertLess(result.fits[1].anchor_bias_phase, 0)

    def test_raw_status_bit_two_is_preserved_without_masking_fault_bits(self):
        records = sweep("forward", 1)
        for record in records:
            record["mg"] = 4
        self.assertGreater(calibration.fit_trace(records, direction=1, poles=7).inlier_count, 0)
        for fault in (5, 6, 12):
            records[0]["mg"] = fault
            with self.subTest(mg=fault), self.assertRaises(calibration.CalibrationError):
                calibration.fit_trace(records, direction=1, poles=7)

    def test_capture_jsonl_reanalysis_uses_samples_not_logged_result(self):
        records = sweep("forward", 1) + sweep("reverse", -1) + hold()
        events = [{"event": "start", "schema": calibration.CAPTURE_SCHEMA}]
        events += [{"event": "sample", "record": row} for row in records]
        events += [{"event": "result", "result": {"direction": -1, "zero_count": 999}}]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.jsonl"
            path.write_text("\n".join(map(json.dumps, events)), encoding="utf-8-sig")
            decoded = calibration.load_records(path)
            result = calibration.analyze(decoded, direction=1, poles=7).as_dict()
            self.assertEqual(result["direction"], 1)
            self.assertNotEqual(result["zero_count"], 999)
            self.assertTrue(result["provisional"])
            self.assertFalse(result["installed"])
            path.write_text(json.dumps(records), encoding="utf-8")
            self.assertEqual(calibration.load_records(path), records)

    def test_mixed_truncated_and_schema_less_captures_are_rejected(self):
        start = {"event": "start", "schema": calibration.CAPTURE_SCHEMA}
        sample = {"event": "sample", "record": hold()[0]}
        cases = [[sample], [start, sample, start], [dict(start, schema="other"), sample], [start]]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.jsonl"
            for case in cases:
                path.write_text("\n".join(map(json.dumps, case)), encoding="utf-8")
                with self.subTest(case=case), self.assertRaises(calibration.CalibrationError):
                    calibration.load_records(path)
            path.write_text(json.dumps(start) + '\n{"event":', encoding="utf-8")
            with self.assertRaisesRegex(calibration.CalibrationError, "line 2"):
                calibration.load_records(path)


class FakeClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        self.now += 0.05
        return self.now

    def sleep(self, amount):
        self.now += amount


class FakeTransport:
    verified = True

    def __init__(self, *, sensor_abi=True, generation_offset=0, status=0, mg=0):
        self.layout = {"board_report": 0x20000100, "sensor_report": 0x20000200,
                       "sensor_abi": 1 if sensor_abi else 2}
        self.board_state = 0
        self.generation_offset = generation_offset
        self.status = status
        self.mg = mg
        self.phase = 0
        self.angle = 1234
        self.stopped = 0

    def read(self, address, size):
        if address == self.layout["board_report"] and size == 64:
            words = [1, 0, self.board_state, 0] + [0] * 11 + [0]
            return struct.pack("<16I", *words)
        if address == self.layout["sensor_report"] and size == 32:
            generation = getattr(self, "generation", 2) + self.generation_offset
            return struct.pack("<8I", calibration.SENSOR_MAGIC, 1, generation,
                               self.angle, self.mg, self.status, self.phase, 17)
        raise AssertionError("unexpected fake transport read")

    def write(self, address, data):
        if address == self.layout["board_report"] + 4:
            self.assert_moc = struct.unpack("<I", data)[0]
            self.board_state = 4
        else:
            raise AssertionError("unexpected fake transport write")


class FakeQualified:
    def read_report(self):
        return {"encoderless": {"qualified": 1, "fault": 0}}


class FakeMotion:
    def __init__(self, transport, clock):
        self.transport, self.clock = transport, clock
        self.stop_count = 0
        self.mode_name = None
        self.target = None

    def report(self):
        return {"mode": 0, "motion_fault": 0, "runtime_fault": 0,
                "capabilities": 12, "snapshot_seq": getattr(self.transport, "generation", 2)}

    def stop(self):
        self.stop_count += 1

    def execute(self, mode, target, duration_ms, *, session, seq, drive, on_report, cancelled=None):
        self.mode_name, self.target = mode, target
        for index in range(18):
            generation = 2 + index * 2
            self.transport.generation = generation
            self.transport.phase = ((target & 0xffff) if mode == "align" else (index * 5000) % 65536)
            self.transport.angle = (1234 + index * 300) % 16384
            on_report({"mode": 9 if mode == "align" else 6, "snapshot_seq": generation,
                       "motion_fault": 0, "runtime_fault": 0, "capabilities": 12})
            self.clock.sleep(0.05)
        return self.report()


class SensorClientTests(unittest.TestCase):
    def make_client(self, **transport_options):
        clock = FakeClock()
        transport = FakeTransport(**transport_options)
        motion = FakeMotion(transport, clock)
        client = calibration.SensorCalibrationClient(transport, transport.layout, motion,
                                                      encoderless=FakeQualified(),
                                                      clock=clock, sleep=clock.sleep)
        return client, transport, motion

    def test_prepare_and_fixed_d_axis_hold_read_coherent_sensor_snapshot(self):
        client, transport, motion = self.make_client()
        prepared = client.prepare_sensor()
        self.assertEqual(prepared["capabilities"], 12)
        self.assertEqual(transport.assert_moc, calibration.MOC1)
        records = client.align(session=1, seq=1, ma=20, phase16=0, duration_ms=1000)
        self.assertGreaterEqual(len(records), 3)
        self.assertTrue(all(row["stage"] == "hold" and row["phase16"] == 0 for row in records))
        self.assertEqual(motion.mode_name, "align")
        self.assertEqual(motion.target, 20 << 16)

    def test_capture_jog_filters_initial_repeated_phase_and_labels_trace(self):
        client, _transport, motion = self.make_client()
        records = client.capture_jog(ehz=0.5, ma=20, duration_ms=1000,
                                     session=1, seq=1, trace="forward")
        self.assertGreaterEqual(len(records), 12)
        self.assertTrue(all(row["stage"] == "sweep" and row["trace"] == "forward" for row in records))
        self.assertEqual(len({row["phase16"] for row in records}), len(records))
        self.assertEqual(motion.mode_name, "openloop")

    def test_alignment_discards_idle_and_ramp_down_snapshots(self):
        client, transport, motion = self.make_client()
        execute = motion.execute
        def with_idle(*args, on_report, **kwargs):
            transport.status = 2
            on_report(motion.report())  # Invalid idle SSI must never enter a hold trace.
            transport.status = 0
            result = execute(*args, on_report=on_report, **kwargs)
            transport.status = 2
            on_report(motion.report())
            return result
        motion.execute = with_idle
        records = client.align(session=1, seq=1, duration_ms=1000)
        self.assertGreater(len(records), 0)
        self.assertGreaterEqual(records[0]["time_s"], calibration.ALIGN_SETTLE_S)
        # The fake clock advances once per read as well as between reports.
        self.assertLess(records[-1]["time_s"], 1.0)

    def test_sensor_snapshot_missing_abi_or_generation_mismatch_is_rejected(self):
        client, _transport, _motion = self.make_client(sensor_abi=False)
        with self.assertRaises(calibration.CalibrationError):
            client.align(session=1, seq=1)
        client, _transport, _motion = self.make_client(generation_offset=2)
        with self.assertRaisesRegex(calibration.CalibrationError, "generations differ"):
            client.align(session=1, seq=1)

    def test_bad_sensor_status_or_mg_is_rejected_and_prepare_error_stops(self):
        for options in ({"status": 2}, {"mg": 1}, {"mg": 2}, {"mg": 8}):
            client, _transport, _motion = self.make_client(**options)
            with self.assertRaises(calibration.CalibrationError):
                client.align(session=1, seq=1)
        client, transport, motion = self.make_client()
        transport.board_state = 6
        with self.assertRaises(calibration.CalibrationError):
            client.prepare_sensor()
        self.assertEqual(motion.stop_count, 1)


if __name__ == "__main__":
    unittest.main()
