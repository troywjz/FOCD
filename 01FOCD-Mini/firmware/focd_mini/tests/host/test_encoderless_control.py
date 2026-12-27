from __future__ import annotations
import struct
import unittest
from pathlib import Path
import sys

TOOLS = Path(__file__).resolve().parents[2] / "tools"
sys.path.insert(0, str(TOOLS))
import encoderless_control as ec

class Clock:
    def __init__(self): self.t = 0.0
    def now(self): return self.t
    def sleep(self, dt): self.t += dt

class FakeMotion:
    def __init__(self, caps=0):
        self.state = {"mode": 0, "motion_fault": 0, "runtime_fault": 0,
                      "capabilities": caps, "snapshot_seq": 2,
                      "session": 0, "seq": 0, "accepted": 0}
        self.stops = 0
        self.calls = []
    def report(self): return dict(self.state)
    def stop(self): self.stops += 1; self.state["mode"] = 0
    def execute(self, *args, **kwargs): self.calls.append((args, kwargs)); return {"mode": 0}

class FakeTransport:
    verified = True
    def __init__(self, board_state=0, caps=ec.CAP_ENCODERLESS, enc_state=0, qualified=0, fault=0, generation=2):
        self.layout = {"board_report": 0x20000200, "encoderless_report": 0x20000300,
                       "encoderless_matrix": 0x20000340}
        self.motion = FakeMotion(0 if board_state == 0 else caps)
        self.board = [1, 0, board_state, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]
        self.enc = [ec.MAGIC, ec.ABI, generation, enc_state, fault, qualified,
                    1, 0x00020100, 1440, 0x1234, 500, 80, 6, 40, 12, 18]
        self.matrix = list(range(-9, 9))
        self.writes = []
    def client(self): return self.motion
    def read(self, addr, n):
        if addr == self.layout["board_report"]: return struct.pack("<16I", *self.board)
        if addr == self.layout["encoderless_report"]:
            raw = struct.pack("<16I", *[x & 0xffffffff for x in self.enc])
            return raw[:n]
        if addr == self.layout["encoderless_matrix"]: return struct.pack("<18i", *self.matrix)[:n]
        raise AssertionError((hex(addr), n))
    def write(self, addr, data):
        self.writes.append((addr, data))
        if addr == self.layout["board_report"] + 4 and struct.unpack("<I", data)[0] == ec.MOL1:
            self.board[2] = 4
            self.motion.state["capabilities"] = ec.CAP_ENCODERLESS

class EncoderlessControlTests(unittest.TestCase):
    def test_jog_encode_sign_limits(self):
        self.assertEqual(ec.encode_jog(.5, 80, 1500), (80 << 16) | 500)
        self.assertEqual(ec.encode_jog(-.5, 80, 1500), -((80 << 16) | 500))
        for args in ((0, 80, 1500), (2.01, 80, 1500), (.5, 101, 1500), (.5, 80, 499), (.0001, 80, 1500)):
            with self.assertRaises(ValueError): ec.encode_jog(*args)

    def test_report_schema_signed_fields(self):
        words = [ec.MAGIC, 1, 2, 4, 0, 1, 0xffffffff, 0x020100, 12, 0xffff, 0xfffffffe, 80, 6, 50, 10, 20]
        result = ec.unpack_report(struct.pack("<16I", *words))
        self.assertEqual(result["phase"], 65535)
        self.assertEqual(result['polarity'],-1)
        self.assertEqual(result["electrical_mhz"], -2)
        for invalid in (struct.pack("<15I", *words[:15]), struct.pack("<16I", *(words[:1] + [9] + words[2:]))):
            with self.assertRaises(ec.EncoderlessError): ec.unpack_report(invalid)

    def test_snapshot_generation_and_matrix(self):
        t = FakeTransport()
        report = ec.EncoderlessClient(t, t.layout).read_report()
        self.assertEqual(report["matrix"], list(range(-9, 9)))
        self.assertFalse(report["mechanical_feedback"])
        t.enc[2] = 4
        with self.assertRaisesRegex(ec.EncoderlessError, "generations"):
            ec.EncoderlessClient(t, t.layout).read_report()

    def test_prepare_mol1_and_high_z_only(self):
        t = FakeTransport(board_state=0)
        clock = Clock()
        c = ec.EncoderlessClient(t, t.layout, clock=clock.now, sleep=clock.sleep)
        result = c.prepare()
        self.assertEqual(t.writes, [(t.layout["board_report"] + 4, struct.pack("<I", ec.MOL1))])
        self.assertEqual(result["motion"]["capabilities"], ec.CAP_ENCODERLESS)
        self.assertFalse(result["mechanical_feedback"])

    def test_prepare_rejects_bad_start_and_stops_after_request_failure(self):
        t = FakeTransport(board_state=1)
        c = ec.EncoderlessClient(t, t.layout)
        with self.assertRaises(ec.EncoderlessError): c.prepare()
        self.assertEqual(t.writes, [])
        t = FakeTransport(board_state=0)
        original = t.read
        def fail_after_request(addr, n):
            if addr == t.layout["board_report"] and t.writes: raise OSError("read failed")
            return original(addr, n)
        t.read = fail_after_request
        with self.assertRaises(OSError): ec.EncoderlessClient(t, t.layout).prepare()
        self.assertEqual(t.motion.stops, 1)

    def test_probe_qualifies_or_errors_and_uses_short_voltage_command(self):
        t = FakeTransport(enc_state=2, qualified=1)
        c = ec.EncoderlessClient(t, t.layout)
        c.probe(session=7, seq=1, voltage_mv=150)
        args, kwargs = t.motion.calls[-1]
        self.assertEqual(args, ("current_probe", 150, 200))
        self.assertTrue(kwargs["drive"])
        t.enc[5] = 0
        with self.assertRaisesRegex(ec.EncoderlessError, "did not qualify"):
            c.probe(session=7, seq=2, voltage_mv=200)
        with self.assertRaises(ValueError): c.probe(session=7, seq=3, voltage_mv=99)

    def test_stop_acknowledgement(self):
        t = FakeTransport()
        result = ec.EncoderlessClient(t, t.layout).stop()
        self.assertEqual(t.motion.stops, 1)
        self.assertEqual(result["motion"]["mode"], 0)

    def test_check_files_never_connects(self):
        import hashlib, json, tempfile
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            image = bytearray(1024)
            struct.pack_into("<II", image, 0, 0x20005000, 0x08000009)
            (root / "motion.bin").write_bytes(image)
            layout = {"abi": 1, "upload": 0x20000000, "report": 0x20000100,
                      "commissioned": False, "board_report": 0x20000200,
                      "installation": 0x20000400, "installation_size": 120, "board_abi": 1,
                      "snapshot":0x20000500,"snapshot_size":8,
                      "encoderless_report": 0x20000300, "encoderless_matrix": 0x20000340,
                      "encoderless_abi": 1}
            manifest = {"target": "STM32F103TBU6", "abi": 1, "image": "motion.bin",
                        "sha256": {"motion.bin": hashlib.sha256(image).hexdigest()}, "motion": layout}
            mpath = root / "manifest.json"
            mpath.write_text(json.dumps(manifest), encoding="utf-8")
            with patch.object(ec.motor_lab, "connect", side_effect=AssertionError("USB opened")):
                self.assertEqual(ec.main([str(mpath), "jog", "--drive", "--check-files"]), 0)


if __name__=='__main__':unittest.main()


