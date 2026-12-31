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
        if addr == self.layout["board_report"] + 4 and struct.unpack("<I", data)[0] in (ec.MOL1,ec.MOL3):
            self.board[2] = 4
            self.motion.state["capabilities"] = ec.CAP_ENCODERLESS

class EncoderlessControlTests(unittest.TestCase):
    def test_sensor_calibration_success_order_and_provisional_tag(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        class Client:
            def __init__(self):
                self.calls=[]
                self.motion=type("Motion", (), {"report":lambda _: {"mode":0,"motion_fault":0,"runtime_fault":0,"capabilities":ec.CAP_ENCODERLESS|8}})()
            def read_report(self):
                self.calls.append(("read_report", {})); return {"matrix": list(range(18)), "encoderless": {"qualified": 1, "fault":0}}
            def stop(self): self.calls.append(("stop", {})); return {"motion": {"mode": 0}}
        class Sensor:
            def align(self, **kw):
                self.calls.append(("align", kw)); kw["on_record"]({"stage":"hold", "phase16":0})
            def capture_jog(self, **kw):
                self.calls.append(("sweep", kw)); kw["on_record"]({"stage":"sweep", "trace":kw["trace"], "phase16":1})
            def __init__(self): self.calls=[]
        client, sensor, log = Client(), Sensor(), []
        def one_direction(records, *, direction, poles):
            if direction != 1: raise ValueError("reject opposite direction")
            return SimpleNamespace(as_dict=lambda: {"stable": True})
        with patch("sensored_calibration.analyze", side_effect=one_direction):
            result = ec.run_sensor_calibration(client, sensor, log.append, session=8, seq=3)
        self.assertTrue(result["provisional"])
        self.assertFalse(result["installed"])
        self.assertEqual([x[0] for x in sensor.calls], ["align", "sweep", "sweep"])
        self.assertEqual([x[1]["seq"] for x in sensor.calls], [3, 4, 5])
        self.assertEqual([x[1]["session"] for x in sensor.calls], [8, 8, 8])
        self.assertEqual([x[1]["duration_ms"] for x in sensor.calls], [2000, 3000, 3000])
        self.assertEqual([x[1]["ehz"] for x in sensor.calls[1:]], [2.0, -2.0])
        self.assertEqual([x[0] for x in client.calls], ["read_report", "stop"])
        self.assertEqual(log[0]["event"], "phase_qualification")
        self.assertEqual(sum(x["event"] == "sample" for x in log), 3)
        self.assertEqual(log[-1]["event"], "stop_readback")

    def test_sensor_calibration_failure_stops_chain_and_logs_error(self):
        class Client:
            def __init__(self):
                self.calls=[]
                self.motion=type("Motion", (), {"report":lambda _: {"mode":0,"motion_fault":0,"runtime_fault":0,"capabilities":ec.CAP_ENCODERLESS|8}})()
            def read_report(self): raise RuntimeError("qualification failed")
            def stop(self): self.calls.append("stop"); return {"motion":{"mode":0}}
        class Sensor:
            def __init__(self): self.calls=[]
            def align(self, **kw): self.calls.append("align")
            def capture_jog(self, **kw): self.calls.append("sweep")
        client, sensor, log = Client(), Sensor(), []
        with self.assertRaisesRegex(RuntimeError, "qualification"):
            ec.run_sensor_calibration(client, sensor, log.append, session=8, seq=1)
        self.assertEqual(client.calls, ["stop"])
        self.assertEqual(sensor.calls, [])
        self.assertEqual([x["event"] for x in log], ["error", "stop_readback"])

    def test_complete_synthetic_capture_reaches_real_fit_without_installing(self):
        from types import SimpleNamespace
        client = SimpleNamespace(
            motion=SimpleNamespace(report=lambda: {"mode": 0, "capabilities": 12}),
            read_report=lambda: {"encoderless": {"qualified": 1, "fault": 0}, "matrix": list(range(18))},
            stop=lambda: {"motion": {"mode": 0}})
        class Sensor:
            def align(self, **kw):
                for index in range(16):
                    kw["on_record"]({"stage": "hold", "time_s": index * .03,
                                     "phase16": 0, "raw_angle": 4000, "crc_ok": True, "mg": 0})
            def capture_jog(self, **kw):
                sign = 1 if kw["ehz"] > 0 else -1
                for index in range(64):
                    phase = round(sign * 2.75 * 65536 * index / 63)
                    kw["on_record"]({"stage": "sweep", "trace": kw["trace"], "time_s": index * .03,
                                     "phase16": phase % 65536,
                                     "raw_angle": round(4000 + phase / 28) % 16384,
                                     "crc_ok": True, "mg": 0})
        log = []
        result = ec.run_sensor_calibration(client, Sensor(), log.append, session=8, seq=1)
        self.assertEqual((result["fit"]["direction"], result["fit"]["zero_count"]), (1, 4000))
        self.assertFalse(result["installed"])
        self.assertFalse(result["commissioned"])
        self.assertEqual(sum(row["event"] == "sample" for row in log), 144)
        self.assertTrue(log[-1]["healthy"])

    def test_sensor_calibration_requires_existing_qualification_without_drive_retry(self):
        class Client:
            motion=type("Motion", (), {"report":lambda _: {"mode":0,"motion_fault":0,"runtime_fault":0,"capabilities":ec.CAP_ENCODERLESS|8}})()
            def __init__(self): self.drives=[]
            def read_report(self): return {"matrix":[], "encoderless":{"qualified":0,"fault":0}}
            def probe(self, **kw): self.drives.append("probe")
            def stop(self): self.drives.append("stop"); return {"motion":{"mode":0}}
        class Sensor:
            def align(self, **kw): self.fail("calibration hold must not start")
            def capture_jog(self, **kw): self.fail("calibration sweep must not start")
        client=Client(); log=[]
        with self.assertRaisesRegex(ec.EncoderlessError, "already be qualified"):
            ec.run_sensor_calibration(client, Sensor(), log.append, session=4, seq=7)
        self.assertEqual(client.drives, ["stop"])
        self.assertEqual([x["event"] for x in log], ["error", "stop_readback"])

    def test_sensor_calibration_stop_failure_is_reported_and_logged(self):
        class Client:
            motion=type("Motion", (), {"report":lambda _: {"mode":0,"motion_fault":0,"runtime_fault":0,"capabilities":ec.CAP_ENCODERLESS|8}})()
            def read_report(self): return {"matrix":[], "encoderless":{"qualified":1,"fault":0}}
            def stop(self): raise OSError("stop timeout")
        class Sensor:
            def align(self, **kw): raise RuntimeError("sample failed")
            def capture_jog(self, **kw): self.fail("later sweep must not run")
        log=[]
        with self.assertRaisesRegex(RuntimeError, "sample failed"):
            ec.run_sensor_calibration(Client(), Sensor(), log.append, session=2, seq=1)
        self.assertEqual(log[-1]["event"], "stop_readback")
        self.assertFalse(log[-1]["acknowledged"])

    def test_sensor_calibration_stop_failure_fails_successful_fit(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        class Client:
            motion=type("Motion", (), {"report":lambda _: {"mode":0,"motion_fault":0,"runtime_fault":0,"capabilities":ec.CAP_ENCODERLESS|8}})()
            def read_report(self): return {"matrix":[], "encoderless":{"qualified":1,"fault":0}}
            def stop(self): raise OSError("stop timeout")
        class Sensor:
            def align(self, **kw): kw["on_record"]({"stage":"hold", "phase16":0})
            def capture_jog(self, **kw): kw["on_record"]({"stage":"sweep", "trace":kw["trace"], "phase16":1})
        log=[]
        def one_direction(records, *, direction, poles):
            if direction != 1: raise ValueError("reject opposite direction")
            return SimpleNamespace(as_dict=lambda: {"stable":True})
        with patch("sensored_calibration.analyze", side_effect=one_direction):
            with self.assertRaisesRegex(ec.EncoderlessError, "STOP/readback failed"):
                ec.run_sensor_calibration(Client(), Sensor(), log.append, session=2, seq=1)
        self.assertEqual(log[-1]["event"], "stop_readback")

    def test_idle_stop_with_latched_fault_rejects_the_fit(self):
        from unittest.mock import patch
        from types import SimpleNamespace
        client = SimpleNamespace(
            motion=SimpleNamespace(report=lambda: {"mode": 0, "capabilities": 12}),
            read_report=lambda: {"encoderless": {"qualified": 1, "fault": 0}, "matrix": []},
            stop=lambda: {"motion": {"mode": 0, "runtime_fault": 7}})
        sensor = SimpleNamespace(align=lambda **kw: None, capture_jog=lambda **kw: None)
        log = []
        with patch("sensored_calibration.analyze", return_value=SimpleNamespace(as_dict=lambda: {})):
            with self.assertRaisesRegex(ec.EncoderlessError, "faulted endpoint"):
                ec.run_sensor_calibration(client, sensor, log.append, session=1, seq=1, direction=1)
        self.assertTrue(log[-1]["acknowledged"])
        self.assertFalse(log[-1]["healthy"])

    def test_log_failure_during_hold_stops_before_any_sweep(self):
        from types import SimpleNamespace
        calls = []
        client = SimpleNamespace(
            motion=SimpleNamespace(report=lambda: {"mode": 0, "capabilities": 12}),
            read_report=lambda: {"encoderless": {"qualified": 1, "fault": 0}, "matrix": []},
            stop=lambda: calls.append("stop") or {"motion": {"mode": 0}})
        def hold(**kw):
            calls.append("hold")
            kw["on_record"]({"stage": "hold"})
        def logger(row):
            if row["event"] == "sample":
                raise OSError("log storage full")
        sensor = SimpleNamespace(align=hold, capture_jog=lambda **kw: calls.append("sweep"))
        with self.assertRaisesRegex(OSError, "storage full"):
            ec.run_sensor_calibration(client, sensor, logger, session=1, seq=1)
        self.assertEqual(calls, ["hold", "stop"])

    def test_cli_metadata_is_saved_before_connect_and_preserves_connection_error(self):
        import hashlib, json, tempfile
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "calibration.jsonl"
            image = b"exact-verified-image"
            layout = {"encoderless_report": 0x20000100, "encoderless_matrix": 0x20000200,
                      "encoderless_abi": 1, "sensor_report": 0x20000300, "sensor_abi": 1}
            def connect():
                start = json.loads(output.read_text().splitlines()[0])
                self.assertEqual(start["image_sha256"], hashlib.sha256(image).hexdigest())
                self.assertEqual(start["parameters"]["sweep_hz"], 2.0)
                raise OSError("offline connection failure")
            with patch.object(ec.motion_stlink, "load_manifest", return_value=(image, layout)), \
                    patch.object(ec.motor_lab, "connect", side_effect=connect) as probe:
                result = ec.main(["unused.json", "calibrate", "--drive", "--output", str(output)])
            self.assertEqual(result, 1)
            probe.assert_called_once()
            rows = [json.loads(line) for line in output.read_text().splitlines()]
            self.assertEqual([row["event"] for row in rows], ["start", "error"])
            self.assertEqual(rows[-1]["message"], "offline connection failure")

    def test_jog_encode_sign_limits(self):
        self.assertEqual(ec.encode_jog(.5, 80, 1500), (80 << 16) | 500)
        self.assertEqual(ec.encode_jog(-.5, 80, 1500), -((80 << 16) | 500))
        for args in ((0, 80, 1500), (2.01, 80, 1500), (.5, 181, 1500), (.5, 80, 499), (.0001, 80, 1500)):
            with self.assertRaises(ValueError): ec.encode_jog(*args)

    def test_voltage_jog_has_distinct_units_and_qualification(self):
        self.assertEqual(ec.encode_voltage_jog(.5,150,1000),(150<<16)|500)
        self.assertEqual(ec.encode_voltage_jog(-2,400,3000),-((400<<16)|2000))
        for args in ((0,150,1000),(.5,99,1000),(.5,401,1000),(.5,150,499),(.5,True,1000)):
            with self.assertRaises(ValueError):ec.encode_voltage_jog(*args)
        t=FakeTransport(board_state=4,enc_state=2,qualified=1)
        c=ec.EncoderlessClient(t,t.layout)
        result=c.voltage_jog(session=8,seq=2,ehz=1,voltage_mv=150,duration_ms=1000)
        args,kwargs=t.motion.calls[0]
        self.assertEqual(args,('voltage_openloop',(150<<16)|1000,1000))
        self.assertTrue(kwargs['drive'])
        self.assertEqual(result['command']['voltage_mv'],150)
        t.enc[5]=0
        with self.assertRaises(ec.EncoderlessError):c.voltage_jog(session=8,seq=3)

    def test_operating_prepare_has_distinct_explicit_request(self):
        t=FakeTransport()
        c=ec.EncoderlessClient(t,t.layout)
        c.prepare_operating()
        self.assertIn((t.layout['board_report']+4,struct.pack('<I',ec.MOL3)),t.writes)

    def test_cancel_across_operating_prepare_and_probe(self):
        t=FakeTransport()
        c=ec.EncoderlessClient(t,t.layout)
        with self.assertRaises(InterruptedError):
            c.prepare_operating(cancelled=lambda:True)
        self.assertEqual(t.writes,[])
        with self.assertRaises(InterruptedError):
            c.prepare_operating(cancelled=lambda:bool(t.writes))
        self.assertEqual(t.motion.stops,1)
        self.assertEqual(len(t.writes),1)
        with self.assertRaises(InterruptedError):
            c.probe(session=1,seq=1,cancelled=lambda:True)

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

    def test_neutral_only_requires_complete_inhibited_stop(self):
        for state, frames, caps in ((5,800,0),(4,800,4),(5,799,0),(5,800,4)):
            t = FakeTransport()
            def issue(addr, data):
                self.assertEqual(data, b"MOL2")
                t.board[2],t.board[4] = state,frames
                t.motion.state["capabilities"] = caps
            t.write = issue
            c = ec.EncoderlessClient(t,t.layout)
            if state==5 and frames==800 and not caps:
                self.assertFalse(c.neutral_only()["motion"]["capabilities"])
            else:
                with self.assertRaises(ec.EncoderlessError):
                    c.neutral_only()
                self.assertEqual(t.motion.stops,1)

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

    def test_calibrate_preflight_never_connects_or_creates_output(self):
        import tempfile
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as td:
            output = Path(td) / "calibration.jsonl"
            with patch.object(ec.motion_stlink, "load_manifest", return_value=(b"image", {
                    "encoderless_report": 1, "encoderless_matrix": 2, "encoderless_abi": 1,
                    "sensor_report": 3, "sensor_abi": 1})), \
                 patch.object(ec.motor_lab, "connect", side_effect=AssertionError("USB opened")):
                self.assertEqual(ec.main(["manifest.json", "calibrate", "--drive", "--check-files",
                                          "--output", str(output)]), 0)
                self.assertFalse(output.exists())
                self.assertEqual(ec.main(["manifest.json", "calibrate", "--drive", "--output",
                                          str(output), "--cal-ma", "101"]), 1)
                self.assertFalse(output.exists())
                output.write_text("existing", encoding="utf-8")
                self.assertEqual(ec.main(["manifest.json", "calibrate", "--drive", "--output",
                                          str(output)]), 1)
                self.assertEqual(output.read_text(encoding="utf-8"), "existing")


if __name__=='__main__':unittest.main()


