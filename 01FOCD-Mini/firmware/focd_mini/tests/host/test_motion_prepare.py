"""Offline protocol tests for motion_prepare; no USB or Tk initialization."""
import hashlib
import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import motion_prepare as mp
from test_motion_profile import good_profile


LAYOUT = {"upload": 0x20000000, "report": 0x20000100,
          "installation": 0x20000200, "board_report": 0x20000300,
          "installation_size": 120, "board_abi": 1}


def board(state=0, *, version=1, request=0, fault=0, guard_fault=0):
    words = [version, request, state, fault, *([0] * 12)]
    words[15] = guard_fault
    return struct.pack("<16I", *words)


class Clock:
    def __init__(self): self.now = 0.0
    def clock(self): return self.now
    def sleep(self, delta): self.now += delta


class Client:
    def __init__(self, reports=None):
        self.reports = list(reports or [{"mode": 0, "motion_fault": 0,
                     "runtime_fault": 0, "capabilities": 0}])
        self.stops = 0
    def report(self):
        if len(self.reports) > 1: return self.reports.pop(0)
        return self.reports[0]
    def stop(self): self.stops += 1


class FakeTransport:
    def __init__(self, states, *, client=None, corrupt_readback=False):
        self.layout = dict(LAYOUT)
        self.verified = True
        self.states = list(states)
        self.read_count = 0
        self.installation = bytes(120)
        self.writes = []
        self.client_instance = client or Client()
        self.corrupt_readback = corrupt_readback
    def read(self, address, size):
        if address == self.layout["installation"] and size == 120:
            if self.corrupt_readback: return self.installation[:-1] + b"x"
            return self.installation
        if address == self.layout["board_report"] and size == 64:
            if self.read_count == 0:
                raw = board()
            else:
                index = min(self.read_count - 1, len(self.states) - 1)
                raw = self.states[index]
            self.read_count += 1
            return raw
        raise AssertionError("unexpected read region")
    def write(self, address, data):
        self.writes.append((address, bytes(data)))
        if address == self.layout["installation"]:
            self.installation = bytes(data)
    def client(self): return self.client_instance


class MotionPrepareTests(unittest.TestCase):
    def setUp(self): self.payload = __import__("motion_profile").pack_profile(good_profile())

    def test_raw_profile_and_frozen_clock_are_bounded(self):
        t=FakeTransport([board(1)])
        with self.assertRaises(ValueError):mp.prepare_verified(t,bytes(120))
        self.assertFalse(t.writes)
        with self.assertRaisesRegex(mp.PrepareError,"2 seconds"):
            mp.prepare_verified(t,self.payload,clock=lambda:0,sleep=lambda _:None)
        self.assertLessEqual(t.read_count,203)
        self.assertEqual(t.client_instance.stops,1)

    def test_success_requires_active_then_idle_fault_free_real_capability(self):
        client = Client([{"mode": 0, "motion_fault": 0, "runtime_fault": 0, "capabilities": 0},
                         {"mode": 0, "motion_fault": 0, "runtime_fault": 0, "capabilities": 1}])
        t = FakeTransport([board(1), board(2), board(3), board(4)], client=client)
        clock = Clock()
        result = mp.prepare_verified(t, self.payload, clock=clock.clock, sleep=clock.sleep)
        self.assertEqual(result["state"], 4)
        self.assertEqual(t.writes[0], (LAYOUT["installation"], self.payload))
        self.assertEqual(t.writes[1], (LAYOUT["board_report"] + 4, struct.pack("<I", mp.MOTION_BOARD_REQUEST)))
        self.assertEqual(client.stops, 0)

    def test_corrupt_readback_never_commits_request(self):
        t = FakeTransport([], corrupt_readback=True)
        with self.assertRaisesRegex(mp.PrepareError, "readback"):
            mp.prepare_verified(t, self.payload)
        self.assertEqual(len(t.writes), 1)
        self.assertNotEqual(t.writes[0][0], LAYOUT["board_report"] + 4)

    def test_initial_active_or_faulted_state_is_rejected_before_write(self):
        for initial in (board(4), board(0, fault=7), board(0, guard_fault=1), board(0, version=2)):
            t = FakeTransport([])
            with patch.object(t, "read", side_effect=lambda a, n, raw=initial: raw):
                with self.assertRaises(mp.PrepareError): mp.prepare_verified(t, self.payload)
            self.assertFalse(t.writes)

    def test_active_motion_report_rejected_before_profile_write(self):
        client = Client([{"mode": 1, "motion_fault": 0, "runtime_fault": 0, "capabilities": 0}])
        t = FakeTransport([], client=client)
        with self.assertRaisesRegex(mp.PrepareError, "idle"):
            mp.prepare_verified(t, self.payload)
        self.assertFalse(t.writes)

    def test_timeout_attempts_one_stop_and_active_capability_failure_stops_once(self):
        client = Client()
        t = FakeTransport([board(1)], client=client)
        clock = Clock()
        with self.assertRaisesRegex(mp.PrepareError, "2 seconds"):
            mp.prepare_verified(t, self.payload, clock=clock.clock, sleep=clock.sleep)
        self.assertEqual(client.stops, 1)

        bad_client = Client([{"mode": 0, "motion_fault": 0, "runtime_fault": 0, "capabilities": 0}])
        t = FakeTransport([board(4)], client=bad_client)
        with self.assertRaisesRegex(mp.PrepareError, "CAP_REAL"):
            mp.prepare_verified(t, self.payload, clock=Clock().clock, sleep=lambda _: None)
        self.assertEqual(bad_client.stops, 1)

    def test_output_manifest_is_pure_and_exclusive(self):
        original = {"target": "STM32F103TBU6", "motion": {"commissioned": False}}
        content = mp.approved_manifest_bytes(original, self.payload)
        self.assertFalse(original["motion"]["commissioned"])
        doc = json.loads(content)
        self.assertTrue(doc["motion"]["commissioned"])
        self.assertEqual(doc["motion"]["profile_sha256"], hashlib.sha256(self.payload).hexdigest())
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "approved.json"
            mp.write_exclusive(path, content)
            with self.assertRaises(FileExistsError): mp.write_exclusive(path, content)

    def test_check_files_does_not_connect(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest = root / "manifest.json"
            profile = root / "profile.json"
            image = root / "motion.bin"
            output = root / "approved.json"
            image.write_bytes(b"image")
            manifest.write_text(json.dumps({"image": image.name}), encoding="utf-8")
            profile.write_text(json.dumps(good_profile()), encoding="utf-8")
            with patch.object(mp.motion_stlink, "load_manifest", return_value=(b"image", LAYOUT)), \
                 patch.object(mp.motor_lab, "connect", side_effect=AssertionError("USB access")) as connect:
                self.assertEqual(mp.main([str(manifest), str(profile), "--output", str(output), "--check-files"]), 0)
                connect.assert_not_called()
            self.assertFalse(output.exists())

    def test_existing_output_is_rejected_before_connect(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            manifest, profile, output = root / "manifest.json", root / "profile.json", root / "approved.json"
            manifest.write_text(json.dumps({"image": "motion.bin"}), encoding="utf-8")
            profile.write_text(json.dumps(good_profile()), encoding="utf-8")
            output.write_text("keep", encoding="utf-8")
            with patch.object(mp.motion_stlink, "load_manifest", return_value=(b"image", LAYOUT)), \
                 patch.object(mp.motor_lab, "connect", side_effect=AssertionError("must not connect")) as connect:
                self.assertEqual(mp.main([str(manifest), str(profile), "--output", str(output), "--prepare"]), 1)
                connect.assert_not_called()
            self.assertEqual(output.read_text(encoding="utf-8"), "keep")


if __name__ == "__main__": unittest.main()
