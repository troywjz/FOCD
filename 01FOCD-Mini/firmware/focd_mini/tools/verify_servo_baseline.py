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


def check_files(directory, hashes):
    for name, expected in hashes.items():
        data = (directory / name).read_bytes()
        if not name.endswith(".bin"):
            data = data.replace(b"\r\n", b"\n")
        if hashlib.sha256(data).hexdigest() != expected:
            raise ValueError(f"frozen servo file changed: {directory.name}/{name}")


def verify_package(field=False):
    if not field:
        check_files(PACKAGE, LOCK)
        return
    check_files(FIELD_PACKAGE, FIELD_LOCK)
    record = json.loads((FIELD_PACKAGE / "acceptance.json").read_text(encoding="utf-8"))
    if record["source"] != FIELD_SOURCE or record["sha256"] != FIELD_LOCK["focd_mini_motion.bin"]:
        raise ValueError("K acceptance identity mismatch")
    check_files(ROOT.parents[1] / "docs/evidence", record["evidence_sha256"])


def rebuild(field=False):
    source, package, preset, folder = (
        (FIELD_SOURCE, FIELD_PACKAGE, "MotionServoField", "motion_servo_field")
        if field else (SOURCE, PACKAGE, "MotionServoRipple", "motion_servo_ripple")
    )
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
            ],
            cwd=REPO,
            check=True,
        )
        with zipfile.ZipFile(zip_path) as archive:
            archive.extractall(directory)
        fw = Path(directory) / ROOT.relative_to(REPO)
        subprocess.run(
            ["cmake", "--preset", preset, f"-DPython3_EXECUTABLE={sys.executable}"],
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
    parser.add_argument("--field", action="store_true", help="verify the 3S K field baseline")
    parser.add_argument("--build", action="store_true")
    parser.add_argument(
        "--profile", type=Path, help="check a local installation record without loading a probe"
    )
    args = parser.parse_args()
    if args.field and args.profile:
        parser.error("--profile is for the mechanical velocity baseline only")
    verify_package(args.field)
    if args.profile:
        from motion_profile import pack_profile

        payload = pack_profile(json.loads(args.profile.read_text(encoding="utf-8-sig")))
        record = json.loads((PACKAGE / "acceptance.json").read_text(encoding="utf-8"))
        if hashlib.sha256(payload).hexdigest() != record["profile_payload_sha256"]:
            raise ValueError("installation does not match accepted setup")
    if args.build:
        rebuild(args.field)
    print("PASS 3S servo baseline", FIELD_SOURCE if args.field else SOURCE,
          "rebuilt" if args.build else "package checked")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        sys.exit(f"servo baseline check failed: {exc}")
