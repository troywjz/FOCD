"""End-to-end RAM protocol test. Uses a local C model, never a debug probe."""
import ctypes
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib
from unittest.mock import patch

HOST = Path(__file__).resolve().parent
TOOLS = HOST.parents[1] / "tools"
sys.path.insert(0, str(TOOLS))
import motor_lab as lab
from motor_score import compile_score

IMAGE = b"model" * 256
SYMS = {name: 0x20000100 + i*0xa00 for i, name in enumerate(lab.SIZES)}
LIB = TRACE = None


class ProbeModel:
    def __init__(self, mode=0):
        self.time = 0
        self.writes = []
        self.values = {
            0xE0042000: 0x20036410, 0x1FFFF7E0: 0xffff0080, 0x4002201C: 0x03fffffc,
            0x40022020: 0xffffffff, 0x40010808: 0xd830, 0x4001080c: 0xa030,
            0x40003004: 4, 0x40003008: 624,
        }
        self.lib = LIB
        self.lib.model_reset(mode)
        self.memory = {}
        for i, name in enumerate(("player_report", "player_input", "player_last")):
            self.memory[name] = (ctypes.c_ubyte * lab.SIZES[name]).from_address(self.lib.model_buffer(i))
        self.sync = [0]*75
        self.brake = [0]*16
        self.audit = [0]*21
        self.bad_image = self.no_progress = self.disconnect = False

    def tick(self, duration):
        self.time += duration
        self.lib.model_tick(round(duration*1000))

    def read_mem32(self, addr, size, *_):
        if 0x08000000 <= addr < 0x08000000+len(IMAGE):
            a = addr-0x08000000
            return bytes(size) if self.bad_image else IMAGE[a:a+size]
        for name, base in SYMS.items():
            if not base <= addr < base+lab.SIZES[name]:
                continue
            if name in self.memory:
                raw = bytes(self.memory[name])
            elif name == "sync_report":
                raw = struct.pack("<75I", *self.sync)
            elif name == "brake_report":
                raw = struct.pack("<16I", *self.brake)
            elif name == "encoder_audit":
                raw = struct.pack("<18Ii2I", *self.audit)
            elif name == "bench_status":
                feeds = 10 if self.no_progress else 10+int(self.time*20)
                raw = struct.pack("<6I", 0,1,0,feeds,0,1)
            else:
                raw = bytes(lab.SIZES[name])
            return raw[addr-base:addr-base+size]
        return b"".join(struct.pack("<I", self.values.get(addr+i,0)) for i in range(0,size,4))

    def write_mem32(self, addr, data, *_):
        self.writes.append((addr,len(data)))
        if addr == SYMS["encoder_audit"]:
            word = struct.unpack("<I",bytes(data))[0]
            assert word in (0,0x454e4331)
            self.audit[0] = word
            if word:
                self.audit[1:5] = [2,8000,1600,1600]
                self.audit[16:] = [1,0,-17200,0xffffffff,3]
            return
        if addr == SYMS["sync_report"]:
            assert bytes(data) == struct.pack("<I", lab.SYNC)
            self.sync[1:3] = [5,400]
            self.sync[10:12] = [3250,7583]
            self.sync[22:31] = self.sync[31:40] = [9,0,0,6,100,70,16,1,0]
            self.sync[50:53] = [2073,2071,2074]
            self.sync[65:69] = [50,50,19950,400]
            self.brake[0] = 3
            self.brake[4] = 0x9000
            self.brake[6:8] = [0x1000,128]
            self.brake[11] = 1
            return
        off = addr-SYMS["player_input"]
        assert 0 <= off <= lab.SIZES["player_input"]-len(data)
        if self.disconnect and off == 16:
            raise OSError("simulated unplug")
        self.memory["player_input"][off:off+len(data)] = data


class LabTest(unittest.TestCase):
    def test_encoder_owns_boot_without_calibration_or_drive(self):
        r = self.b.audit_encoder()
        self.assertEqual(r["displacement"],-17200)
        self.assertEqual(self.p.writes,[(SYMS["encoder_audit"],4)]*2)
        with self.assertRaises(lab.LabError):
            self.b.execute("play",self.score,1,1,True)
        self.assertEqual(len(self.p.writes),2)
        self.assertEqual(self.p.lib.model_powered(),0)

    def setUp(self):
        self.score = compile_score(HOST / "recital.csv")[0]
        self.new()

    def new(self, mode=0):
        self.p = ProbeModel(mode)
        self.b = lab.Board(self.p, SYMS, IMAGE, lambda: self.p.time, self.p.tick)

    def test_every_profile(self):
        for axis in (1, 2, 4):
            for level in (1, 2):
                self.new()
                r = self.b.execute("play", self.score, axis, level, True)
                self.assertEqual(r["stage"], "done")
                self.assertEqual(r["pulses"], r["preview_pulses"])
                self.assertEqual(r["note"], 6)
                self.assertEqual(r["windows"], 19)
                self.assertEqual(self.p.lib.model_powered(), 20)
                self.assertEqual(self.p.lib.model_previewed(), 19)
                self.assertEqual(self.b.snapshot()["brake"], 3)
                with self.assertRaises(lab.LabError):
                    self.b.execute("play", self.score, axis, level, True)
                self.assertEqual(self.p.lib.model_powered(), 20)

    def test_separate_stages_reject_changed_selection(self):
        self.assertEqual(self.b.execute("prepare", self.score, 1, 1)["stage"], "ready")
        self.assertEqual(self.p.lib.model_powered(), 0)
        with self.assertRaises(lab.LabError):
            self.b.execute("play", self.score, 2, 1, True)
        self.assertEqual(self.p.lib.model_powered(), 0)
        self.assertEqual(self.b.execute("pilot", self.score, 1, 1, True)["stage"], "qualified")
        self.assertEqual(self.b.execute("pilot", self.score, 1, 1, True)["stage"], "qualified")
        self.assertEqual(self.p.lib.model_powered(), 1)
        self.assertEqual(self.b.execute("play", self.score, 1, 1, True)["stage"], "done")

    def test_cancel_during_post_preview_countdown(self):
        def delay(seconds):
            if seconds == 1:
                self.assertEqual(self.b.report()["stage"], "ready")
                raise KeyboardInterrupt
            self.p.tick(seconds)
        self.b.sleep = delay
        with self.assertRaises(KeyboardInterrupt):
            self.b.execute("play", self.score, 1, 1, True)
        self.assertGreater(self.p.lib.model_previewed(),0)
        self.assertEqual(self.p.lib.model_powered(),0)

    def test_max_upload_and_lease(self):
        payload = b"".join(struct.pack("<4I", 2000*i, 1200, 250000 if i%2 else 1000000, 127)
                           for i in range(128))
        score = struct.pack("<4I", 0x3143534d, 128, 255200, zlib.crc32(payload))+payload
        r = self.b.execute("play", score, 4, 2, True)
        self.assertEqual((r["stage"],r["note"]), ("done",128))
        self.assertTrue(all(size <= 256 for _,size in self.p.writes))
        self.new()
        self.b.execute("prepare", self.score, 1, 1)
        self.p.tick(61)
        with self.assertRaises(lab.LabError):
            self.b.execute("play", self.score, 1, 1, True)
        self.assertEqual(self.p.lib.model_powered(), 0)

    def test_interlocks(self):
        for fault in ("image", "id", "rdp", "gpio", "clock", "tim", "drive", "unverified"):
            self.new()
            if fault == "image": self.p.bad_image = True
            if fault == "id": self.p.values[0xe0042000] = 0
            if fault == "rdp": self.p.values[0x4002201c] |= 2
            if fault == "gpio": self.p.values[0x40010808] = 0
            if fault == "clock": self.p.no_progress = True
            if fault == "tim": self.p.values[0x40012c44] = 0x8000
            with self.subTest(fault=fault), self.assertRaises(lab.LabError):
                if fault == "unverified":
                    self.b._input(0, bytes(4))
                else:
                    self.b.execute("play", self.score, 1, 1, fault != "drive")
            self.assertFalse(self.p.writes)

    def test_exact_legacy_handoff_checks_pending_work(self):
        with patch.object(lab,"PRIOR_BYTES",len(IMAGE)), patch.object(lab,"PRIOR_SHA",hashlib.sha256(IMAGE).hexdigest()):
            self.assertTrue(self.b.prior_idle())
            for addr in (0x200008B0,0x200008B4,0x20000C6C,0x20001380,0x20002A74):
                self.p.values[addr] = 1
                with self.assertRaises(lab.LabError):
                    self.b.prior_idle()
                del self.p.values[addr]
            self.p.bad_image = True
            self.assertFalse(self.b.prior_idle())
        self.assertFalse(self.p.writes)

    def test_programmer_is_mocked_and_has_no_unprotect(self):
        reply = subprocess.CompletedProcess([],0,b"Download verified successfully")
        with patch.object(lab,"programmer",return_value="mock-cli"), patch.object(
                lab.subprocess,"run",return_value=reply) as call:
            lab.cube("program", Path("fixture"))
            args = call.call_args.args[0]
            self.assertIn("-v",args)
            self.assertIn("reset=SWrst",args)
            self.assertIn("0x08000000",args)
            self.assertFalse(set(args).intersection({"-e","-rdu","-ob","-hardRst"}))
            reply.stdout = b"unrecognized output"
            with self.assertRaises(lab.LabError):
                lab.cube("program",Path("fixture"))
            self.assertEqual(call.call_count,2)

    def test_hardware_rejection(self):
        for mode in (1,2):
            self.new(mode)
            with self.assertRaises(lab.LabError):
                self.b.execute("play", self.score, 1, 1, True)
            self.assertEqual(self.b.report()["stage"], "fault")
            self.assertEqual(self.p.lib.model_powered(), 1)

    def test_disconnect_and_no_cli_side_effects(self):
        self.p.disconnect = True
        with self.assertRaises(OSError):
            self.b.execute("prepare", self.score, 1, 1)
        self.p.tick(1)
        self.assertEqual(self.b.report()["stage"], "fault")
        self.assertEqual(self.p.lib.model_powered(), 0)
        with tempfile.TemporaryDirectory() as temp, patch.object(lab, "connect") as connection:
            for action in ("program", "play", "pilot", "reset"):
                code = lab.main([action, "--log", str(Path(temp)/(action+".json"))])
                self.assertNotEqual(code,0)
            connection.assert_not_called()

    def test_doctor_never_enumerates_probes_or_launches_programmer(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            fake = root / "programmer.exe"
            (root/"version").write_text("2.23.0\n", encoding="ascii")
            with patch.object(lab, "load_kit", return_value=(SYMS, IMAGE)), \
                    patch.object(lab.metadata,"version", return_value="0.45.1"), \
                    patch.object(lab, "programmer", return_value=fake), \
                    patch.object(lab, "probe_context") as probes, \
                    patch.object(lab.subprocess, "run") as launched:
                self.assertEqual(lab.main(["doctor"]),0)
                probes.assert_not_called()
                launched.assert_not_called()
            with patch.object(lab, "load_kit", return_value=(SYMS, IMAGE)), \
                    patch.object(lab.metadata,"version",side_effect=lab.metadata.PackageNotFoundError), \
                    patch.object(lab, "programmer", side_effect=lab.LabError("absent")), \
                    patch.object(lab, "probe_context") as probes:
                self.assertEqual(lab.main(["doctor"]),2)
                probes.assert_not_called()

    def test_programmer_discovery_uses_file_metadata_only(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(lab.subprocess, "run") as launched:
            root = Path(tmp)
            versions = {}
            for version in ("2.22.0+st.1", "2.23.0", "2.24.0+st.1"):
                folder = root / "stm32cube/bundles/programmer" / version / "bin"
                folder.mkdir(parents=True)
                exe = folder / "STM32_Programmer_CLI.exe"
                exe.touch()
                versions[version] = exe
                (folder/"version").write_text(version.split("+")[0],encoding="ascii")
            with patch.dict(lab.os.environ, {"FOCD_CUBE_CLI": "", "LOCALAPPDATA":tmp}), \
                    patch.object(Path,"is_file",lambda p: p.is_relative_to(root) and p.exists()), \
                    patch.object(lab.shutil,"which",return_value=None):
                self.assertEqual(lab.programmer(),versions["2.23.0"].resolve())
                lab.os.environ["FOCD_CUBE_CLI"] = str(root/"missing.exe")
                with self.assertRaises(lab.LabError):
                    lab.programmer()
                lab.os.environ["FOCD_CUBE_CLI"] = str(versions["2.24.0+st.1"])
                self.assertEqual(lab.programmer(),versions["2.24.0+st.1"].resolve())
            launched.assert_not_called()

    def test_simulated_recital_and_recording(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            (root/"test.bin").write_bytes(self.score)
            for level in ("1", "2"):
                run = subprocess.run([sys.executable,"-B",TOOLS/"simulate_motor.py",root/"test.bin",
                    "--exe",TRACE,"--level",level,"--wav",root/"trace.wav","--json",root/"trace.json"],
                    capture_output=True)
                self.assertEqual(run.returncode,0,run.stderr)
                r = json.loads((root/"trace.json").read_text(encoding="utf-8"))
                self.assertEqual(r["windows_passed"],19)
                self.assertEqual(r["note_count"],6)
                verify = subprocess.run([sys.executable,"-B",TOOLS/"check_recording.py",
                    root/"trace.wav",HOST/"recital.csv","--offset-ms","200"], capture_output=True)
                self.assertEqual(verify.returncode,0,verify.stderr or verify.stdout)


if __name__ == "__main__":
    LIB = ctypes.CDLL(str(Path(sys.argv.pop(1)).resolve()))
    LIB.model_buffer.restype = ctypes.c_void_p
    TRACE = sys.argv.pop(1)
    unittest.main(verbosity=2)
