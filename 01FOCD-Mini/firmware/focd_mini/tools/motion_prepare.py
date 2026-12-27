"""Offline-check or explicitly prepare the Mini board's high-Z calibration path."""
from __future__ import annotations

import argparse
import hashlib
import json
import struct
import sys
import time
from pathlib import Path

import motion_profile
import motion_stlink
import motor_lab
from motion_console import CAP_REAL


MOTION_BOARD_REQUEST = 0x31544F4D
BOARD_ABI = 1
BOARD_SIZE = 64
INSTALLATION_SIZE = 120
BOARD_STATES = {0: "IDLE", 1: "PRECHECK", 2: "ZERO_CAPTURE", 3: "ZERO_ANALYZE",
                4: "ACTIVE", 5: "STOPPED", 6: "FAULT"}


class PrepareError(RuntimeError):
    pass


def unpack_board_report(raw: bytes) -> dict:
    if len(raw) != BOARD_SIZE:
        raise PrepareError("board report must be exactly 64 bytes")
    words = struct.unpack("<16I", raw)
    return dict(zip(("version", "request", "state", "fault", "frames", "last_frame_us",
                     "max_cycles", "vbat_raw", "vref_raw", "vdda_mv", "vbat_mv",
                     "spi_result", "calibration_state", "cadence_min", "cadence_max",
                     "guard_fault"), words))


def validate_layout(layout: dict) -> None:
    expected = (type(layout.get("installation")) is int and
                type(layout.get("board_report")) is int and
                layout.get("installation_size") == INSTALLATION_SIZE and
                layout.get("board_abi") == BOARD_ABI)
    if not expected:
        raise PrepareError("manifest lacks supported installation and board-report ABI fields")
    spans = [(layout.get("upload"), 32, "upload"),
             (layout.get("report"), 64, "motion report"),
             (layout["installation"], INSTALLATION_SIZE, "installation"),
             (layout["board_report"], BOARD_SIZE, "board report")]
    for addr, size, name in spans:
        if type(addr) is not int or addr % 4 or not 0x20000000 <= addr <= 0x20005000-size:
            raise PrepareError(f"invalid {name} SRAM region")
    for i, (a, n, name) in enumerate(spans):
        for b, m, other in spans[i+1:]:
            if not (a+n <= b or b+m <= a):
                raise PrepareError(f"overlapping {name} and {other} SRAM regions")


def approved_manifest_bytes(original: dict, profile_payload: bytes) -> bytes:
    """Return deterministic approved manifest contents; never mutates its input."""
    doc = json.loads(json.dumps(original))
    layout = doc.get("motion")
    if not isinstance(layout, dict):
        raise PrepareError("manifest motion section is missing")
    layout["commissioned"] = True
    layout["profile_sha256"] = hashlib.sha256(profile_payload).hexdigest()
    return (json.dumps(doc, indent=2, ensure_ascii=False) + "\n").encode("utf-8")


def write_exclusive(path: Path, content: bytes) -> None:
    with path.open("xb") as stream:
        stream.write(content)


def prepare_verified(transport, profile_payload: bytes, *, clock=time.monotonic,
                     sleep=time.sleep, timeout=2.0) -> dict:
    """Install a validated profile and request board-side high-Z preparation."""
    if not getattr(transport, "verified", False):
        raise PrepareError("ST-LINK image verification is required")
    layout = transport.layout
    validate_layout(layout)
    if len(profile_payload) != INSTALLATION_SIZE:
        raise PrepareError("installation payload must be exactly 120 bytes")
    motion_profile.unpack_profile(profile_payload)
    if isinstance(timeout,bool) or not isinstance(timeout,(int,float)) or not 0<timeout<=2:
        raise PrepareError("preparation timeout must be greater than zero and at most 2 seconds")
    initial = unpack_board_report(transport.read(layout["board_report"], BOARD_SIZE))
    if initial["version"] != BOARD_ABI or initial["state"] != 0 or initial["request"] != 0:
        raise PrepareError("board must start at ABI 1 IDLE with no pending request")
    if initial["fault"] or initial["guard_fault"]:
        raise PrepareError("board starts with a fault")
    client = transport.client()
    motion = client.report()
    if motion.get("mode") != 0 or motion.get("motion_fault") or motion.get("runtime_fault"):
        raise PrepareError("motion endpoint must be idle and fault-free before preparation")
    if motion.get("capabilities", 0) != 0:
        raise PrepareError("motion endpoint must have output capability disabled before preparation")

    transport.write(layout["installation"], profile_payload)
    if transport.read(layout["installation"], INSTALLATION_SIZE) != profile_payload:
        raise PrepareError("installation profile readback mismatch; request was not committed")

    started = False
    try:
        # This exact word is the only board-side activation request.
        started = True
        transport.write(layout["board_report"] + 4, struct.pack("<I", MOTION_BOARD_REQUEST))
        deadline = clock() + timeout
        for _ in range(201):
            if clock()>=deadline:
                break
            board = unpack_board_report(transport.read(layout["board_report"], BOARD_SIZE))
            if board["version"] != BOARD_ABI:
                raise PrepareError("board report ABI changed during preparation")
            if board["state"] not in BOARD_STATES:
                raise PrepareError("board reported an unknown preparation state")
            if board["fault"] or board["guard_fault"] or board["state"] == 6:
                raise PrepareError(f"board preparation fault {board['fault']}/{board['guard_fault']}")
            if board["state"] == 5:
                raise PrepareError("board stopped before reaching ACTIVE")
            if board["state"] == 4:
                motion = client.report()
                if (motion.get("mode") != 0 or motion.get("motion_fault") or
                        motion.get("runtime_fault") or
                        not (motion.get("capabilities", 0) & CAP_REAL)):
                    raise PrepareError("ACTIVE board lacks idle, fault-free CAP_REAL motion report")
                return board
            sleep(min(0.010, max(0.0, deadline-clock())))
        raise PrepareError("board did not reach ACTIVE within 2 seconds")
    except BaseException:
        if started:
            try:
                client.stop()
            except BaseException:
                pass
        raise


def load_inputs(manifest_path: Path, profile_path: Path):
    image, layout = motion_stlink.load_manifest(manifest_path)
    validate_layout(layout)
    profile = json.loads(profile_path.read_text(encoding="utf-8"))
    payload = motion_profile.pack_profile(profile)
    original = json.loads(manifest_path.read_text(encoding="utf-8"))
    return image, layout, payload, original


def validate_output_path(manifest_path: Path, output_path: Path, original: dict) -> None:
    image_name = original.get("image", "motion.bin")
    image_path = manifest_path.resolve().parent / image_name
    if output_path.resolve().parent != image_path.resolve().parent:
        raise PrepareError("approved manifest must be written beside the verified image")
    if output_path.exists():
        raise FileExistsError(f"approved manifest already exists: {output_path}")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("profile", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--check-files", action="store_true", help="validate image, layout, and complete installation profile offline")
    action.add_argument("--prepare", action="store_true", help="connect and request bounded high-Z board preparation")
    args = parser.parse_args(argv)
    try:
        image, layout, payload, original = load_inputs(args.manifest, args.profile)
        validate_output_path(args.manifest, args.output, original)
        if args.check_files:
            print(f"Offline checks passed: verified image files, board ABI, and {len(payload)}-byte profile. No hardware accessed.")
            return 0
        with motor_lab.connect() as probe:
            transport = motion_stlink.StlinkMotionTransport(probe, image, layout)
            transport.verify()
            result = prepare_verified(transport, payload)
        write_exclusive(args.output, approved_manifest_bytes(original, payload))
        print(f"Board reached ACTIVE with high-Z sampling. Approved manifest written: {args.output}")
        return 0
    except KeyboardInterrupt:
        print("Preparation interrupted. Read target status before another operation.", file=sys.stderr)
        return 130
    except (OSError, ValueError, PrepareError, motion_stlink.MotionError,
            motor_lab.LabError) as exc:
        print(f"motion_prepare: {exc}", file=sys.stderr)
        return 1
    except Exception as exc:
        print(f"motion_prepare: {type(exc).__name__}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
