"""Check the accepted FOCD-Mini baseline independently of the active worktree."""
from __future__ import annotations

import argparse
import hashlib
import io
import json
from pathlib import Path, PurePosixPath
import shutil
import stat
import subprocess
import sys
import zipfile

FROZEN_REF = "715ba06286a43857ab692215721d6ff22412af73"
FIRMWARE = Path(__file__).resolve().parents[1]
REPO = FIRMWARE.parents[2]
RELEASE = REPO / "01FOCD-Mini/release/continuous_rotation_20261228"
BASELINE = RELEASE / "baseline.json"
EXPECTED_BIN_SHA256 = "831a78b1aa169c6773d36d0bbfe6df58aaf38aaddd148ba738c84be203d597c7"
ARCHIVE_PREFIXES = (
    "01FOCD-Mini/firmware/focd_mini/",
    "01FOCD-Mini/release/continuous_rotation_20261228/",
)


def fail(message: str) -> None:
    raise ValueError(message)

def sha256(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()

def normalized_hash(data: bytes, label: str) -> str:
    try:
        text = data.decode("utf-8")
    except UnicodeError as exc:
        fail(f"source is not UTF-8 ({label}): {exc}")
    return sha256(text.replace("\r\n", "\n").replace("\r", "\n").encode("utf-8"))

def archive_bytes() -> bytes:
    git = shutil.which("git")
    if not git:
        fail("required tool not found on PATH: git")
    result = subprocess.run([git, "archive", "--format=zip", FROZEN_REF], cwd=REPO,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=False)
    if result.returncode:
        detail = result.stderr.decode("utf-8", errors="replace")[-2000:]
        fail(f"git archive failed for frozen ref {FROZEN_REF}: {detail}")
    return result.stdout
def safe_member(name: str) -> PurePosixPath:
    if "\\" in name or name.startswith("/") or (len(name) > 1 and name[1] == ":"):
        fail(f"unsafe Git archive path: {name!r}")
    path = PurePosixPath(name.rstrip("/"))
    if not path.parts or any(part in ("", ".", "..") for part in path.parts):
        fail(f"unsafe Git archive path: {name!r}")
    return path
def archive_files(payload: bytes) -> dict[str, bytes]:
    files: dict[str, bytes] = {}
    try:
        with zipfile.ZipFile(io.BytesIO(payload)) as archive:
            for item in archive.infolist():
                path = safe_member(item.filename)
                name = path.as_posix()
                if not name.startswith(ARCHIVE_PREFIXES):
                    continue
                mode = item.external_attr >> 16
                if stat.S_ISLNK(mode):
                    fail(f"symlink in frozen source export: {name}")
                if item.is_dir():
                    continue
                if name in files:
                    fail(f"duplicate Git archive path: {name}")
                files[name] = archive.read(item)
    except (OSError, zipfile.BadZipFile, RuntimeError) as exc:
        fail(f"cannot read frozen Git archive: {exc}")
    return files
def load_local_baseline() -> tuple[dict, Path]:
    try:
        data = json.loads(BASELINE.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        fail(f"cannot read baseline metadata {BASELINE}: {exc}")
    image = data.get("image")
    sources = data.get("source_sha256")
    configuration = data.get("configuration_sha256")
    if not isinstance(image, dict) or not all(k in image for k in ("file", "sha256", "size")):
        fail("baseline metadata needs image.file, image.sha256 and image.size")
    if not isinstance(sources, dict) or not sources or not isinstance(configuration, dict) or not configuration:
        fail("baseline metadata needs source_sha256 and configuration_sha256")
    return data, RELEASE / image["file"]

def verify_release(data: dict, image_path: Path) -> None:
    image = image_path.read_bytes()
    for relative, expected in data["configuration_sha256"].items():
        path = RELEASE / relative
        if path.parent.resolve() != RELEASE.resolve():
            fail(f"configuration must remain in the release directory: {relative}")
        if normalized_hash(path.read_bytes(), relative).lower() != str(expected).lower():
            fail(f"baseline configuration hash mismatch: {relative}")
    digest = sha256(image)
    if len(image) != data["image"]["size"] or digest.lower() != str(data["image"]["sha256"]).lower():
        fail(f"baseline image metadata mismatch: size={len(image)} sha256={digest}")
    if digest.lower() != EXPECTED_BIN_SHA256:
        fail(f"frozen baseline hash mismatch: expected={EXPECTED_BIN_SHA256} actual={digest}")

def verify_archive_sources(files: dict[str, bytes], data: dict) -> None:
    prefix = "01FOCD-Mini/firmware/focd_mini/"
    for relative, expected in data["source_sha256"].items():
        rel = PurePosixPath(str(relative))
        if rel.is_absolute() or any(part in ("", ".", "..") for part in rel.parts) or "\\" in str(relative):
            fail(f"unsafe source path in baseline metadata: {relative}")
        name = prefix + rel.as_posix()
        if name not in files:
            fail(f"frozen source missing from Git archive: {relative}")
        actual = normalized_hash(files[name], relative)
        if actual.lower() != str(expected).lower():
            fail(f"frozen source hash mismatch: {relative} expected={expected} actual={actual}")

def verify_worktree_sources(data: dict) -> None:
    for relative, expected in data["source_sha256"].items():
        rel = PurePosixPath(str(relative))
        if rel.is_absolute() or any(part in ("", ".", "..") for part in rel.parts) or "\\" in str(relative):
            fail(f"unsafe source path in baseline metadata: {relative}")
        path = FIRMWARE.joinpath(*rel.parts)
        try:
            actual = normalized_hash(path.read_bytes(), relative)
        except OSError as exc:
            fail(f"cannot read source {relative}: {exc}")
        if actual.lower() != str(expected).lower():
            fail(f"working-tree source hash mismatch: {relative} expected={expected} actual={actual}")

def export_frozen_source(files: dict[str, bytes]) -> Path:
    source = FIRMWARE / "build/frozen_motion_baseline/source"
    marker = source / ".frozen_ref"
    if source.exists():
        if source.is_symlink() or marker.is_symlink():
            fail(f"refusing to replace symlinked frozen source directory: {source}")
        try:
            existing_ref = marker.read_text(encoding="ascii").strip()
        except OSError:
            fail(f"refusing to replace unmarked frozen source directory: {source}")
        if existing_ref != FROZEN_REF:
            fail(f"refusing to replace source export for another ref: {source}")
        # Immutable source cache: the frozen validator checks every source
        # before building. Preserve a damaged cache for diagnosis.
        return source / "01FOCD-Mini/firmware/focd_mini"
    source.mkdir(parents=True)
    for name, contents in files.items():
        target = source.joinpath(*PurePosixPath(name).parts)
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(contents)
    marker.write_text(FROZEN_REF + "\n", encoding="ascii")
    return source / "01FOCD-Mini/firmware/focd_mini"

def build_frozen(files: dict[str, bytes], build_dir: Path) -> None:
    frozen_firmware = export_frozen_source(files)
    validator = frozen_firmware / "tools/verify_motion_baseline.py"
    if not validator.is_file():
        fail(f"frozen validator missing from source export: {validator}")
    command = [sys.executable, "-B", str(validator), "--build", "--build-dir", str(build_dir.resolve())]
    result = subprocess.run(command, cwd=frozen_firmware, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True, encoding="utf-8",
                            errors="replace", check=False)
    if result.returncode:
        fail(f"frozen baseline build failed ({result.returncode}):\n{result.stdout[-4000:]}")
    print(result.stdout.rstrip())

def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--working-tree", action="store_true", help="check worktree source hashes for cleanup-only verification")
    parser.add_argument("--build", action="store_true", help="build the frozen Git source export")
    parser.add_argument("--build-dir", type=Path, help="frozen build output; defaults to build/frozen_motion_baseline/build")
    args = parser.parse_args()
    if args.build_dir and not args.build:
        parser.error("--build-dir requires --build")
    if args.working_tree and args.build:
        parser.error("--working-tree cannot be combined with --build; builds always use the frozen ref")
    data, image_path = load_local_baseline()
    verify_release(data, image_path)
    files = archive_files(archive_bytes())
    frozen_data_path = "01FOCD-Mini/release/continuous_rotation_20261228/baseline.json"
    try:
        frozen_data = json.loads(files[frozen_data_path].decode("utf-8"))
    except (KeyError, UnicodeError, json.JSONDecodeError) as exc:
        fail(f"cannot read frozen baseline metadata from {FROZEN_REF}: {exc}")
    if data != frozen_data:
        fail(f"working release metadata differs from frozen ref {FROZEN_REF}")
    if args.working_tree:
        verify_worktree_sources(data)
        print(f"PASS working tree: {len(data['source_sha256'])} source hashes; release image/config locked")
    else:
        verify_archive_sources(files, frozen_data)
        print(f"PASS frozen source: {FROZEN_REF} ({len(frozen_data['source_sha256'])} source hashes); release image/config locked")
    if args.build:
        out = args.build_dir or (FIRMWARE / "build/frozen_motion_baseline/build")
        build_frozen(files, out)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as exc:
        sys.exit(f"motion baseline verification failed: {exc}")
