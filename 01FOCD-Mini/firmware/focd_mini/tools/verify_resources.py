"""Offline MotionServo release budgets. An external trace is required for timing acceptance."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
from tempfile import TemporaryDirectory

from verify_offline import ROOT, verify_ram_layout, verify_symbols

POLICY = json.loads((ROOT / "config/servo_resources.json").read_text(encoding="utf-8"))
SRAM = 0x20000000


def check(condition, detail):
    if not condition:
        raise ValueError(detail)


def check_releases():
    from verify_servo_baseline import verify_package
    verify_package()
    verify_package(field=True)
    for directory, expected in POLICY["accepted_bins"].items():
        root = ROOT.parents[1] / directory
        image = root / "focd_mini_motion.bin"
        manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
        digest = hashlib.sha256(image.read_bytes()).hexdigest()
        check(
            manifest["image"] == image.name and manifest["sha256"][image.name] == digest == expected,
            f"accepted image or manifest changed: {directory}",
        )


def stack_frames(elf):
    """Individual GCC LTO frames. They are not a stack high-water measurement."""
    frames = {}
    for path in elf.parent.glob(elf.name + "*.su"):
        for line in path.read_text(encoding="utf-8").splitlines():
            label, size, kind = line.split("\t")
            name = label.rsplit(":", 1)[-1].split(".")[0]
            if name in POLICY["max_function_stack_bytes"]:
                check(kind.startswith("static"), f"unbounded stack frame: {name}")
                frames[name] = max(frames.get(name, 0), int(size))
    return frames


def enforce(metrics):
    for name in ("sram", "flash", "ram_code"):
        used = metrics[name + "_bytes"]
        limit = POLICY[name + "_max_bytes"]
        check(0 < used <= limit, f"{name}: {used} bytes exceeds {limit} or is invalid")
    check(metrics["stack_bytes"] >= POLICY["stack_bytes"], "stack reserve reduced")
    check(metrics["heap_bytes"] >= POLICY["heap_min_bytes"], "heap reserve reduced")
    for name, limit in POLICY["max_function_stack_bytes"].items():
        size = metrics["gcc_frames"].get(name)
        check(size is not None and 0 <= size <= limit, f"{name}: stack frame {size}, limit {limit}")


def complete_trial(log, digest):
    """Validate shared motion and shutdown evidence before assessing speed or timing."""
    rows = {}
    for line in log.splitlines():
        key, sep, value = line.partition("=")
        check(key not in ("STOP_FILE_SEEN", "STOP_REQUESTED", "TRIAL_REJECTED"),
              "aborted motion, use a complete run for timing")
        if sep and key in (
            "IMAGE_SHA256",
            "START",
            "SAMPLE",
            "PREPARED",
            "ANCHOR",
            "TRAVEL",
            "DONE",
            "FINAL",
            "BOARD",
            "HIGHZ",
            "SERVO",
            "motion_board_first_fault",
            "motion_pwm_callback_fault",
            "motion_adc_trip",
        ):
            rows.setdefault(key, []).append(json.loads(value))

    def one(key):
        check(len(rows.get(key, [])) == 1, f"missing or duplicate {key}")
        return rows[key][0]

    check(one("IMAGE_SHA256") == digest, "timing trace does not match this image")
    board = one("BOARD")
    check(
        isinstance(board, list) and len(board) == 16 and all(type(v) is int and v >= 0 for v in board),
        "invalid BOARD",
    )
    check(
        board[0] == 1
        and board[2] == 4
        and not board[3]
        and not board[15]
        and 3480 <= board[13] <= board[14] <= 3720,
        "board fault, inactive scheduler or cadence violation",
    )
    final = one("FINAL")["motion"]
    check(
        one("HIGHZ") is True and final["mode"] == final["motion_fault"] == final["runtime_fault"] == 0,
        "missing verified shutdown",
    )
    for key, count in (
        ("motion_board_first_fault", 16),
        ("motion_pwm_callback_fault", 1),
        ("motion_adc_trip", 16),
    ):
        check(one(key) == [0] * count, f"invalid or faulted {key}")
    starts = rows.get("START", [])
    done = rows.get("DONE", [])
    check(starts and len(starts) == len(done), "no completed motion")
    electrical = any("ehz" in s for s in starts)
    if electrical:
        from electrical_travel import FieldTravel
        profile_path = ROOT.parents[1] / "release/rotation_3s_20261229/sensor_profile.json"
        profile = json.loads(profile_path.read_text(encoding="utf-8"))
        cells = one("PREPARED")["supply"]["cells"]
        check(len(rows.get("ANCHOR", [])) == len(starts), "missing electrical anchor")
        check(len(rows.get("TRAVEL", [])) in (0, len(starts)), "partial travel results")
    for i, (start, end) in enumerate(zip(starts, done)):
        samples = [s for s in rows.get("SAMPLE", []) if s["index"] == i]
        check(
            start["index"] == end["index"] == i
            and end["trial_ms"] >= start["duration_ms"] > 0
            and end["mode"] == end["motion_fault"] == end["runtime_fault"] == 0
            and samples
            and all(s["crc_ok"] is True for s in samples),
            "incomplete motion segment",
        )
        if electrical:
            anchor = rows["ANCHOR"][i]
            check(anchor["index"] == i and "ehz" in start, "invalid electrical segment")
            tracker = FieldTravel(profile, anchor, start["ehz"], start["duration_ms"], cells)
            for sample in samples:
                tracker.update(sample)
            result = tracker.finish()
            if "TRAVEL" in rows:
                check(rows["TRAVEL"][i] == dict(result, index=i), "inconsistent travel summary")
    return rows


def timing(log, digest, *, require_field=False):
    """Verify timing and electrical travel. Mechanical speed has a separate acceptance test."""
    rows = complete_trial(log, digest)
    board = rows["BOARD"][0]
    starts = rows["START"]
    peak = board[6]
    check(
        board[4] >= sum(start["duration_ms"] for start in starts) * 20
        and 0 < peak <= POLICY["max_frame_cycles"],
        f"measured peak {peak} cycles outside target 1..{POLICY['max_frame_cycles']}",
    )
    check(len(rows.get("SERVO", [])) == 1, "missing or duplicate SERVO")
    evidence = rows["SERVO"][0]
    slots = evidence["slot_cycles"]
    check(
        len(slots) == 20 and all(type(x) is int and 0 < x <= peak for x in slots) and max(slots) == peak,
        "phase timing is missing or inconsistent",
    )
    check(
        evidence["reserve"] == POLICY["stack_bytes"]
        and evidence["reserve"] == evidence["observed_used"] + evidence["untouched"]
        and evidence["observed_used"] > 0
        and evidence["untouched"] >= POLICY["min_untouched_stack_bytes"],
        "stack watermark is missing or too close to the limit",
    )
    result = {
        "status": "measured",
        "peak_cycles": peak,
        "frames": board[4],
        "segments": len(starts),
        "observed_stack_bytes": evidence["observed_used"],
        "stack_free_bytes": evidence["untouched"],
    }
    if require_field:
        from electrical_travel import require_continuous_field
        result["cruise"] = require_continuous_field(rows)
    return result


def inspect(args):
    elf = args.elf.resolve()

    def run(*cmd):
        return subprocess.check_output(cmd, text=True, encoding="utf-8")

    listing = run(args.nm, "-S", "--defined-only", elf)
    sections = run(args.objdump, "-h", elf)
    verify_symbols(listing, "motion", "Release", servo=True)
    verify_ram_layout(sections, listing)
    symbols = {
        line.split()[-1]: int(line.split()[0], 16) for line in listing.splitlines() if len(line.split()) >= 3
    }
    end = symbols["_estack"]
    stack, heap = symbols["_Min_Stack_Size"], symbols["_Min_Heap_Size"]
    check(
        end == SRAM + POLICY["sram_capacity"] and end - symbols["_sstack"] == stack,
        "RAM or stack layout changed",
    )
    allocated = {}
    # objdump places flags on the next line. Include all SRAM sections, padding and reservations.
    for name, size, addr in re.findall(r"(?m)^\s*\d+\s+(\S+)\s+(\w+)\s+(\w+)[^\n]*\n[^\n]*ALLOC", sections):
        vma = int(addr, 16)
        if SRAM <= vma < end:
            allocated[name] = (vma, int(size, 16))
    check(allocated["._user_heap_stack"][1] >= stack + heap, "missing heap/stack reservation")
    used = max(start + length for start, length in allocated.values()) - SRAM
    # Inspection must never replace a sibling BIN or a frozen release.
    with TemporaryDirectory() as temp:
        binary = Path(temp) / "servo.bin"
        run(args.objcopy, "-O", "binary", elf, binary)
        blob = binary.read_bytes()
    digest = hashlib.sha256(blob).hexdigest()
    metrics = dict(
        profile=("MotionServoMonitor" if "servo_idle_env" in symbols else
                 "MotionServoField" if "servo_field_profile" in symbols else
                 "MotionServoRipple" if "servo_ripple_table" in symbols else "MotionServo"),
        image_sha256=digest,
        flash_bytes=len(blob),
        sram_budget_remaining=POLICY["sram_max_bytes"] - used,
        sram_bytes=used,
        sram_free=end - SRAM - used,
        ram_code_bytes=allocated[".RamFunc"][1],
        bss_bytes=allocated[".bss"][1],
        data_bytes=allocated[".data"][1],
        heap_bytes=heap,
        stack_bytes=stack,
        gcc_frames=stack_frames(elf),
        timing={"status": "unmeasured", "target_cycles": POLICY["max_frame_cycles"]},
    )
    enforce(metrics)
    check_releases()
    if args.timing_log:
        metrics["timing"] = timing(args.timing_log.read_text(encoding="utf-8-sig"), digest,
                                   require_field=args.require_continuous_field)
    elif args.require_timing or args.require_continuous_field:
        raise ValueError("hardware log required, no measured cycle result")
    return metrics


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--elf", type=Path, default=ROOT / "build/motion_servo/focd_mini_motion.elf")
    for tool in ("nm", "objdump", "objcopy"):
        p.add_argument("--" + tool, default="arm-none-eabi-" + tool)
    p.add_argument("--timing-log", type=Path)
    p.add_argument("--require-timing", action="store_true")
    p.add_argument("--require-continuous-field", action="store_true",
                   help="also require continuous 3S ±2 eHz travel in both directions")
    args = p.parse_args()
    data = inspect(args)
    report = args.elf.parent / ("measured_resources.json" if args.timing_log else "resource_report.json")
    report.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    print(
        f"{data['profile']}: SRAM {data['sram_bytes']}/{POLICY['sram_capacity']}, "
        f"free {data['sram_free']} B, flash {data['flash_bytes']} B, timing {data['timing']}"
    )


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, KeyError, TypeError, subprocess.CalledProcessError) as exc:
        sys.exit(f"resource check failed: {exc}")
