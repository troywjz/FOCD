"""Offline verification of the operator-accepted 3S velocity image and evidence."""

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


def verify_package():
    for name, expected in LOCK.items():
        data = (PACKAGE / name).read_bytes()
        if not name.endswith(".bin"):
            data = data.replace(b"\r\n", b"\n")
        if hashlib.sha256(data).hexdigest() != expected:
            raise ValueError(f"frozen servo file changed: {name}")


def rebuild():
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
                SOURCE,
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
            ["cmake", "--preset", "MotionServoRipple", f"-DPython3_EXECUTABLE={sys.executable}"],
            cwd=fw,
            check=True,
        )
        subprocess.run(["cmake", "--build", "--preset", "MotionServoRipple"], cwd=fw, check=True)
        if (fw / "build/motion_servo_ripple/focd_mini_motion.bin").read_bytes() != (
            PACKAGE / "focd_mini_motion.bin"
        ).read_bytes():
            raise ValueError("rebuilt servo image differs from baseline")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", action="store_true")
    parser.add_argument(
        "--profile", type=Path, help="check a local installation record without loading a probe"
    )
    args = parser.parse_args()
    verify_package()
    if args.profile:
        from motion_profile import pack_profile

        payload = pack_profile(json.loads(args.profile.read_text(encoding="utf-8-sig")))
        record = json.loads((PACKAGE / "acceptance.json").read_text(encoding="utf-8"))
        if hashlib.sha256(payload).hexdigest() != record["profile_payload_sha256"]:
            raise ValueError("installation does not match accepted setup")
    if args.build:
        rebuild()
    print("PASS 3S servo baseline", SOURCE, "rebuilt" if args.build else "package checked")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        sys.exit(f"servo baseline check failed: {exc}")
