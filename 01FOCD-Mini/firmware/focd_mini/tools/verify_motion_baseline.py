"""Verify the frozen FOCD-Mini motion baseline; optional local ARM build only."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

FIRMWARE = Path(__file__).resolve().parents[1]
REPO = FIRMWARE.parents[2]
BASELINE = REPO / "01FOCD-Mini/release/continuous_rotation_20261228/baseline.json"
EXPECTED_BIN_SHA256 = "831a78b1aa169c6773d36d0bbfe6df58aaf38aaddd148ba738c84be203d597c7"


def fail(message: str) -> None:
    raise ValueError(message)


def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def load_baseline() -> tuple[dict, Path]:
    try:
        data = json.loads(BASELINE.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        fail(f"cannot read baseline metadata {BASELINE}: {exc}")
    image = data.get("image")
    if not isinstance(image, dict) or not all(k in image for k in ("file", "sha256", "size")):
        fail("baseline metadata needs image.file, image.sha256 and image.size")
    sources = data.get("source_sha256")
    if not isinstance(sources, dict) or not sources:
        fail("baseline metadata needs a non-empty source_sha256 object")
    configuration = data.get("configuration_sha256")
    if not isinstance(configuration, dict) or not configuration:
        fail("baseline metadata needs configuration_sha256")
    return data, BASELINE.parent / image["file"]


def normalized_source_hash(path: Path) -> str:
    # Hash UTF-8 text after converting CRLF/CR line endings to LF.
    text = path.read_text(encoding="utf-8")
    return sha256(text.replace("\r\n", "\n").replace("\r", "\n").encode("utf-8"))


def verify_sources(data: dict) -> None:
    for relative, expected in data["source_sha256"].items():
        path = FIRMWARE / relative
        try:
            actual = normalized_source_hash(path)
        except (OSError, UnicodeError) as exc:
            fail(f"cannot read source {relative}: {exc}")
        if actual.lower() != str(expected).lower():
            fail(f"source hash mismatch: {relative} expected={expected} actual={actual}")


def verify_image(data: dict, image_path: Path) -> None:
    try:
        payload = image_path.read_bytes()
    except OSError as exc:
        fail(f"cannot read baseline image {image_path}: {exc}")
    digest = sha256(payload)
    if len(payload) != data["image"]["size"]:
        fail(f"image size mismatch: expected={data['image']['size']} actual={len(payload)}")
    if digest.lower() != str(data["image"]["sha256"]).lower():
        fail(f"image hash mismatch: expected={data['image']['sha256']} actual={digest}")
    if digest.lower() != EXPECTED_BIN_SHA256:
        fail(f"frozen baseline hash mismatch: expected={EXPECTED_BIN_SHA256} actual={digest}")


def verify_configuration(data: dict) -> None:
    """Pin the manifest and start-angle data consumed by the accepted host flow."""
    for relative, expected in data["configuration_sha256"].items():
        path = BASELINE.parent / relative
        if path.parent.resolve() != BASELINE.parent.resolve():
            fail(f"configuration must remain in the baseline directory: {relative}")
        actual = normalized_source_hash(path)
        if actual != expected:
            fail(f"baseline configuration hash mismatch: {relative}")


def run(args: list[str], cwd: Path) -> str:
    exe = shutil.which(args[0])
    if not exe:
        fail(f"required tool not found on PATH: {args[0]}")
    command = [exe, *args[1:]]
    result = subprocess.run(command, cwd=cwd, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                            errors="replace", check=False)
    if result.returncode:
        fail(f"command failed ({result.returncode}): {' '.join(args)}\n{result.stdout[-3000:]}")
    return result.stdout


def build_and_verify(build_dir: Path, data: dict) -> None:
    build_dir = build_dir.resolve()
    run(["cmake", "--preset", "MotionBaseline", "-B", str(build_dir)], FIRMWARE)
    run(["cmake", "--build", str(build_dir)], FIRMWARE)
    elf = build_dir / "focd_mini_motion.elf"
    if not elf.is_file():
        fail(f"expected ARM ELF not found: {elf}")
    sections = run(["arm-none-eabi-objdump", "-h", str(elf)], FIRMWARE)
    symbols = run(["arm-none-eabi-nm", "--defined-only", str(elf)], FIRMWARE)
    try:
        # Import the project's existing SRAM VMA/LMA and critical-symbol check.
        sys.path.insert(0, str(FIRMWARE / "tools"))
        from verify_offline import verify_ram_layout
        verify_ram_layout(sections, symbols)
    except (ImportError, ValueError) as exc:
        fail(f"RAM layout verification failed: {exc}")
    image = build_dir / data["image"]["file"]
    run(["arm-none-eabi-objcopy", "-O", "binary", str(elf), str(image)], FIRMWARE)
    verify_image(data, image)
    print(f"PASS build: {image} sha256={EXPECTED_BIN_SHA256}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", action="store_true", help="build the MotionBaseline preset and verify its ARM image")
    parser.add_argument("--build-dir", type=Path,
                        help="build output directory; defaults to build/motion_baseline_verify with --build")
    args = parser.parse_args()
    if args.build_dir and not args.build:
        parser.error("--build-dir requires --build")
    data, baseline_image = load_baseline()
    verify_sources(data)
    verify_image(data, baseline_image)
    verify_configuration(data)
    print(f"PASS offline: {len(data['source_sha256'])} source hashes, locked configuration, and baseline image")
    if args.build:
        out = args.build_dir or (FIRMWARE / "build/motion_baseline_verify")
        build_and_verify(out, data)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as exc:
        sys.exit(f"motion baseline verification failed: {exc}")
