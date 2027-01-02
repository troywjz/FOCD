"""Offline verification of the separate 3S velocity and synchronized field baselines."""

import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
REPO = ROOT.parents[2]
PACKAGE = ROOT.parents[1] / "release/servo_3s_20261231"
SOURCE = "cf4406f126755e8a9b8044db15158904724822c4"
LOCK = {
    "focd_mini_motion.bin": "30af855cf827dde8d4cac35f81a7e85949c47bd7cd771ae595cc1e305f4a92c7",
    "manifest.json": "dc5b5c7ce1ebb9636164b553a5b0fa1160545085e78ce053463b093e8c2ccba2",
    "symbols.txt": "38d0a14e01a043f70095083b10bf0b92b86310b37013794f1bb8c4d92cf1fb52",
    "acceptance.json": "2114be752e09f10f053259222730178983678d45f17f2863ea1db606b9c4099c",
    "observation.csv": "35f0e64e01394d0da027d25d91277dad0957dc97682c853aa7f33b938916fb55",
}


FIELD_PACKAGE = ROOT.parents[1] / "release/servo_field_3s_20261231"
FIELD_SOURCE = "0c18c4f66e20314429381f9951f1f417d4552b85"
FIELD_LOCK = {
    "focd_mini_motion.bin": "ac9a98f5bae9039654951b57177f517d56e3bdfd22f712667fac43c523f8ddb2",
    "manifest.json": "cbd6bf8f683a04535b5c5114872992e7ae5b9d3bd0dcf852f455df68e28f5268",
    "symbols.txt": "c54eaa155ac484b6e0ce3e9357bbad70939f15e6c89758402dbee5ca3ab6aed0",
    "sensor_profile.json": "4e68137f81a078773b84e7927aaf0924d814e167da6b30b76f181762718b5b73",
    "acceptance.json": "5bf3b7694db3e629d193a6f96631858750dad4cd045f0209f55ef5e6a1578fc7",
}


REMOUNT_PACKAGE = ROOT.parents[1] / "release/servo_field_remount_20270102"
REMOUNT_SOURCE = "55041ac137dab0af5e9aa2820a79d77f8ecdc323"
REMOUNT_LOCK = {
    "acceptance.json": "fddbb29a2933eb988afe17161a3c9ab2415d32585bff522e17eaaa8615f86951",
    "focd_mini_motion.bin": "5fb4566c4ac46c490c53437adfbc65712b912a1e69bb4c37138d58cf5fe29349",
    "manifest.json": "6310d2d1863b08fa3b214ff5d44118cd65ea9cfd390e2e0befcdf456ab4ec9a9",
    "sensor_profile.json": "599404ba6846a4a4039234eb3cd163091df79394cc45b4fc6f370cbdbdd7c8f6",
    "symbols.txt": "77455661d7858d508f74ded3add55fef851bf85013e54cdb1b18eb040501ecb1"
}


def check_files(directory, hashes):
    for name, expected in hashes.items():
        data = (directory / name).read_bytes()
        if not name.endswith(".bin"):
            data = data.replace(b"\r\n", b"\n")
        if hashlib.sha256(data).hexdigest() != expected:
            raise ValueError(f"frozen servo file changed: {directory.name}/{name}")


def verify_package(field=False, *, remount=False):
    if remount:
        from electrical_travel import REMOUNT_SHA256, field_profile

        check_files(REMOUNT_PACKAGE, REMOUNT_LOCK)
        record = json.loads((REMOUNT_PACKAGE / "acceptance.json").read_text(encoding="utf-8"))
        profile = json.loads((REMOUNT_PACKAGE / "sensor_profile.json").read_text(encoding="utf-8"))
        if (record["source"] != REMOUNT_SOURCE or record["sha256"] != REMOUNT_SHA256
                or REMOUNT_LOCK["focd_mini_motion.bin"] != REMOUNT_SHA256
                or profile != field_profile(REMOUNT_SHA256)):
            raise ValueError("remounted field identity mismatch")
        check_files(ROOT.parents[1] / "docs/evidence", record["evidence_sha256"])
        return
    if not field:
        check_files(PACKAGE, LOCK)
        return
    check_files(FIELD_PACKAGE, FIELD_LOCK)
    record = json.loads((FIELD_PACKAGE / "acceptance.json").read_text(encoding="utf-8"))
    if record["source"] != FIELD_SOURCE or record["sha256"] != FIELD_LOCK["focd_mini_motion.bin"]:
        raise ValueError("K acceptance identity mismatch")
    check_files(ROOT.parents[1] / "docs/evidence", record["evidence_sha256"])


def rebuild(field=False, *, remount=False):
    source, package, preset, folder = (
        (FIELD_SOURCE, FIELD_PACKAGE, "MotionServoField", "motion_servo_field")
        if field else (SOURCE, PACKAGE, "MotionServoRipple", "motion_servo_ripple")
    )
    if remount:
        source, package, preset, folder = REMOUNT_SOURCE, REMOUNT_PACKAGE, "MotionServoField", "motion_servo_field"
    # Build an isolated Git export. Neither the active tree nor its CMake cache is used.
    (ROOT / "build").mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=ROOT / "build") as directory:
        zip_path = Path(directory) / "source.zip"
        subprocess.run(
            [
                "git",
                "archive",
                "--format=zip",
                "-o",
                str(zip_path),
                source,
                "01FOCD-Mini/firmware/focd_mini",
                "01FOCD-Mini/firmware/motor_recital",
                "01FOCD-Mini/release",
                *(["01FOCD-Mini/docs/evidence"] if remount else []),
            ],
            cwd=REPO,
            check=True,
        )
        with zipfile.ZipFile(zip_path) as archive:
            archive.extractall(directory)
        fw = Path(directory) / ROOT.relative_to(REPO)
        subprocess.run(
            ["cmake", "--preset", preset, f"-DPython3_EXECUTABLE={sys.executable}",
             *(["-DFOCD_SERVO_REMOUNT=ON"] if remount else [])],
            cwd=fw,
            check=True,
        )
        subprocess.run(["cmake", "--build", "--preset", preset], cwd=fw, check=True)
        if (fw / "build" / folder / "focd_mini_motion.bin").read_bytes() != (
            package / "focd_mini_motion.bin"
        ).read_bytes():
            raise ValueError("rebuilt servo image differs from baseline")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--remount", action="store_true", help="verify the 2027-01-02 ring installation")
    mode.add_argument("--field", action="store_true", help="verify the 3S K field baseline")
    parser.add_argument("--build", action="store_true")
    parser.add_argument(
        "--profile", type=Path, help="check a local installation record without loading a probe"
    )
    args = parser.parse_args()
    if (args.field or args.remount) and args.profile:
        parser.error("--profile is for the mechanical velocity baseline only")
    verify_package(args.field, remount=args.remount)
    if args.profile:
        from motion_profile import pack_profile

        payload = pack_profile(json.loads(args.profile.read_text(encoding="utf-8-sig")))
        record = json.loads((PACKAGE / "acceptance.json").read_text(encoding="utf-8"))
        if hashlib.sha256(payload).hexdigest() != record["profile_payload_sha256"]:
            raise ValueError("installation does not match accepted setup")
    if args.build:
        rebuild(args.field, remount=args.remount)
    print("PASS 3S servo baseline", REMOUNT_SOURCE if args.remount else FIELD_SOURCE if args.field else SOURCE,
          "rebuilt" if args.build else "package checked")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        sys.exit(f"servo baseline check failed: {exc}")
