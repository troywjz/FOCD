import importlib.util
import json
import struct
import tempfile
import unittest
import subprocess
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
CHECKER = None
if "--checker" in sys.argv:
    index=sys.argv.index("--checker")
    CHECKER=Path(sys.argv[index+1]).resolve()
    del sys.argv[index:index+2]
MODULE_PATH = ROOT / "tools" / "motion_profile.py"
SPEC = importlib.util.spec_from_file_location("motion_profile", MODULE_PATH)
motion_profile = importlib.util.module_from_spec(SPEC)
assert SPEC and SPEC.loader
SPEC.loader.exec_module(motion_profile)


def good_profile():
    profile = {
        "version": 1, "verified": 127, "vdda_mv": 3300, "gain_mv_a": 300,
        "zero_u": 2048, "zero_v": 2049, "zero_w": 2050, "pole_pairs": 7,
        "electrical_zero": 1200, "encoder_direction": 1, "current_direction": 2,
        "bus_min_mv": 7000, "bus_max_mv": 8200, "phase_limit_ma": 120,
        "residual_limit_ma": 25, "voltage_limit_mv": 280, "max_delta": 128,
        "guard_ticks": 120, "kp_q12": 4096, "ki_q12": 256,
        "outer": {
            "lease_ms": 100, "max_duration_ms": 1000, "max_speed": 12000,
            "accel": 200000, "current_slew": 50000,
            "min_position": -100000, "max_position": 100000,
            "max_current": 100, "max_error": 250, "position_kp_q12": 2048,
            "speed_kp_q12": 1024, "speed_ki_q12": 128,
        },
    }
    return profile


class MotionProfileTests(unittest.TestCase):
    def test_shared_supply_windows(self):
        from motion_supply import classify_supply,profile_range_allowed
        for value,cells in ((3300,None),(6899,None),(6900,2),(8500,2),(8501,None),
                            (10349,None),(10350,3),(12600,3),(12800,3),(12801,None),(13001,None)):
            self.assertEqual(classify_supply(value),cells)
        self.assertTrue(profile_range_allowed(6900,13000))
        self.assertFalse(profile_range_allowed(6900,13001))
        self.assertFalse(profile_range_allowed(7000,7000))
    def test_supported_gain_values(self):
        for gain in (150, 300, 600, 1200):
            p = good_profile()
            p["gain_mv_a"] = gain
            self.assertEqual(struct.unpack_from("<I", motion_profile.pack_profile(p), 12)[0], gain)
        p["gain_mv_a"] = 301
        with self.assertRaises(motion_profile.ProfileError):
            motion_profile.pack_profile(p)

    def test_layout_and_offsets(self):
        profile = good_profile()
        data = motion_profile.pack_profile(profile)
        self.assertEqual(len(data), 120)
        self.assertEqual(struct.unpack_from("<20I", data, 0), tuple(
            profile[name] for name in motion_profile.TOP_FIELDS))
        self.assertEqual(struct.unpack_from("<5I", data, 80), tuple(
            profile["outer"][name] for name in motion_profile.OUTER_FIELDS[:5]))
        self.assertEqual(struct.unpack_from("<2i", data, 100), (-100000, 100000))
        self.assertEqual(struct.unpack_from("<5H", data, 108), (100, 250, 2048, 1024, 128))
        self.assertEqual(data[118:120], b"\0\0")

    def test_boundary_valid_values(self):
        p = good_profile()
        p.update(vdda_mv=3000, zero_u=1920, zero_v=2176, zero_w=1920,
                 electrical_zero=16383, bus_min_mv=6900, bus_max_mv=8400,
                 residual_limit_ma=0, voltage_limit_mv=1, max_delta=1,
                 guard_ticks=90, kp_q12=1, ki_q12=1)
        p["outer"].update(lease_ms=1, max_duration_ms=1, max_speed=1, accel=1,
                          current_slew=1, min_position=-16777216,
                          max_position=16777216, max_current=1, max_error=1,
                          position_kp_q12=1, speed_kp_q12=1, speed_ki_q12=1)
        self.assertEqual(len(motion_profile.pack_profile(p)), 120)

    def test_rejects_bool_negative_oversize_and_wrong_keys(self):
        for field, value in (("vdda_mv", True), ("vdda_mv", -1),
                             ("vdda_mv", 0x100000000), ("verified", 126),
                             ("unknown", 1)):
            p = good_profile()
            if field == "unknown":
                p[field] = value
            else:
                p[field] = value
            with self.subTest(field=field, value=value):
                with self.assertRaises(motion_profile.ProfileError):
                    motion_profile.pack_profile(p)

        p = good_profile()
        p["outer"]["max_current"] = True
        with self.assertRaises(motion_profile.ProfileError):
            motion_profile.pack_profile(p)
        p = good_profile()
        del p["outer"]["max_error"]
        with self.assertRaises(motion_profile.ProfileError):
            motion_profile.pack_profile(p)

    def test_missing_or_incomplete_verification_rejected(self):
        template = motion_profile.template_profile()
        self.assertEqual(template["version"], 1)
        self.assertEqual(template["verified"], 0)
        with self.assertRaises(motion_profile.ProfileError):
            motion_profile.pack_profile(template)
        p = good_profile()
        del p["verified"]
        with self.assertRaises(motion_profile.ProfileError):
            motion_profile.pack_profile(p)

    def test_cli_exclusive_output_and_template(self):
        with tempfile.TemporaryDirectory(dir=ROOT / "build") as temp_dir:
            root = Path(temp_dir)
            src = root / "profile.json"
            dst = root / "profile.bin"
            src.write_text(json.dumps(good_profile()), encoding="utf-8")
            self.assertEqual(motion_profile.main([str(src), "--output", str(dst)]), 0)
            self.assertEqual(len(dst.read_bytes()), 120)
            with self.assertRaises(FileExistsError):
                motion_profile._write_exclusive(dst, b"replace")
        self.assertEqual(motion_profile.main(["--template"]), 0)

    @unittest.skipUnless(CHECKER, "provide --checker for the production C consumer")
    def test_packed_bytes_consumed_by_actual_firmware_validator(self):
        with tempfile.TemporaryDirectory(dir=ROOT/"build") as tmp:
            path=Path(tmp)/"profile.bin"
            for direction in (1,2):
                profile=good_profile();profile["encoder_direction"]=direction
                profile['bus_min_mv']=6900;profile['bus_max_mv']=13000
                payload=motion_profile.pack_profile(profile);path.write_bytes(payload)
                result=subprocess.run([str(CHECKER),str(path)],capture_output=True,text=True)
                self.assertEqual(result.returncode,0,result.stderr)
                for offset in (0,4,8,12,28,72,76):
                    broken=bytearray(payload);struct.pack_into("<I",broken,offset,0)
                    path.write_bytes(broken)
                    self.assertNotEqual(subprocess.run([str(CHECKER),str(path)],capture_output=True).returncode,0)
            profile=good_profile();profile["kp_q12"]=0
            with self.assertRaises(motion_profile.ProfileError):motion_profile.pack_profile(profile)


if __name__ == "__main__":
    unittest.main()
