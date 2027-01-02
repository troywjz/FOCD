"""Read MT6701 SSI while the PWM timer and bridge remain inhibited."""

import argparse
import hashlib
import json
import struct
import time
from collections import Counter
from pathlib import Path

import motion_stlink
import motor_lab

# Bench policy. Only transient weak-field reports can wait for recovery.
READY_BATCHES = 8
MAX_SPAN_COUNTS = 8  # 0.176 mechanical degrees at 14 bits
WAIT_SECONDS = 3.0


def decode(frame):
    """Check all 18 data bits independently of the MCU lookup table."""
    if not 0 < frame < 0xFFFFFF:
        raise ValueError("ambiguous SSI word")
    rem = frame
    for bit in range(23, 5, -1):
        if rem & (1 << bit):
            rem ^= 0x43 << (bit - 6)
    if rem:
        raise ValueError("SSI CRC error")
    return frame >> 10, (frame >> 6) & 15


def inhibited(t):
    if (
        t.word(0x40012C00) & 1
        or t.word(0x40012C20)
        or t.word(0x40012C44) & 32768
        or any(t.word(a) for a in (0x40012C34, 0x40012C38, 0x40012C3C))
        or t.word(0x4001080C) & 160 != 32
        or t.word(0x40010C0C) & 3
    ):
        raise RuntimeError("bridge is not inhibited")


def idle(t):
    board = struct.unpack("<16I", t.read(t.layout["board_report"], 64))
    if board[0] != 1 or any(board[1:5]) or board[11] or board[15]:
        raise RuntimeError("expected inhibited idle with no control frames")
    inhibited(t)


def latched_word(t, listing):
    """Read the stopped SPI cache, not the previous good angle in the snapshot."""
    for row in listing.read_text(encoding="utf8").splitlines():
        f = row.split()
        if len(f) == 4 and f[-1] == "cached_ssi":
            addr = int(f[0], 16)
            if int(f[1], 16) == 3 and 0x20000000 <= addr <= 0x20005000 - 3:
                # SWD transport is word-aligned. Keep only the three SSI bytes.
                offset = addr % 4
                block = t._read(addr - offset, 4 if offset <= 1 else 8)
                return int.from_bytes(block[offset:offset + 3], "big")
    raise ValueError("missing stopped SSI frame")


def weak_reset_required(t, report, listing=Path("symbols.txt")):
    """Reject unrelated faults. Never clear a fault as a side effect of a motion command."""
    inhibited(t)
    board = struct.unpack("<16I", t.read(t.layout["board_report"], 64))
    commit = t.word(t.layout["upload"])
    if (
        report["mode"]
        or report["capabilities"]
        or report["motion_fault"]
        or board[0] != 1
        or board[1]
        or board[11]
        or board[15]
        or commit not in (0, 0x504F5453)
    ):
        raise RuntimeError("recovery requires disabled output and no pending command")
    if not any(board[2:5]) and not report["runtime_fault"] and not commit:
        return False
    # A faulted endpoint cannot drain the final STOP written by the host.
    # Only after confirmed inhibition may an explicit MCU reset retire it.
    if (board[2], board[3], report["runtime_fault"]) != (6, 13, 3):
        raise RuntimeError("unrelated fault, recovery refused")
    sensor = struct.unpack("<8I", t.read(t.layout["sensor_report"], 32))
    if sensor[:3] != (0x31534E45, 1, report["snapshot_seq"]) or sensor[5] != 12 or sensor[4] not in (2, 6):
        raise RuntimeError("not an isolated weak-field latch")
    raw = latched_word(t, listing)
    print("WEAK_LATCH=" + json.dumps(dict(board=board, motion=report, sensor=sensor, commit=commit,
                                          raw_ssi=raw)), flush=True)
    if decode(raw)[1] != sensor[4]:
        raise RuntimeError("SSI field disagrees with the fault snapshot")
    inhibited(t)
    return True


def reset_weak_latch(image, layout, cancelled):
    """Explicit manual reset of an inhibited MCU. SSI cannot power-cycle the MT6701."""
    if cancelled():
        raise InterruptedError("STOP present, reset refused")
    with motor_lab.connect() as probe:
        t = motion_stlink.StlinkMotionTransport(probe, image, layout)
        reset = weak_reset_required(t, t.verify())
    if reset:
        if cancelled():
            raise InterruptedError("STOP before reset")
        motor_lab.cube("reset", Path.cwd())
        time.sleep(1.2)
    print("MCU_RESET=" + json.dumps(reset), flush=True)
    return reset


def address(listing):
    for line in listing.read_text(encoding="utf8").splitlines():
        fields = line.split()
        if len(fields) == 4 and fields[-1] == "servo_ssi_idle":
            addr = int(fields[0], 16)
            if int(fields[1], 16) == 68 and 0x20000000 <= addr <= 0x20005000 - 68:
                return addr
    raise ValueError("missing SSI diagnostic ABI")


def capture(t, addr, slow):
    seq = t.word(addr)
    t.write(t.layout["board_report"] + 4, b"SSI2" if slow else b"SSI1")
    deadline = time.monotonic() + 0.25
    while time.monotonic() < deadline:
        if t.word(addr) != seq:
            break
        time.sleep(0.002)
    gen, *raw = struct.unpack("<17I", t._read(addr, 68))
    if gen != (seq + 1) & 0xFFFFFFFF:
        board = struct.unpack("<16I", t.read(t.layout["board_report"], 64))
        raise RuntimeError(
            f"stale SSI capture {seq}->{gen}, board state {board[2]}, fault {board[3]}, SPI {board[11]}"
        )
    idle(t)
    return raw


def summarize(words):
    counts = Counter()
    angles = []
    for word in words:
        try:
            angle, mg = decode(word)
        except ValueError as exc:
            counts[str(exc)] += 1
        else:
            counts[str(mg)] += 1
            angles.append(angle)
    span = None
    if angles:
        delta = [(x - angles[0] + 8192) % 16384 - 8192 for x in angles]
        span = max(delta) - min(delta)
    return dict(
        frames=len(words),
        mg=dict(counts),
        span_counts=span,
        first=angles[:1],
        last=angles[-1:],
    )


def environment_address(listing):
    for line in listing.read_text(encoding="utf8").splitlines():
        f = line.split()
        if len(f) == 4 and f[-1] == "servo_idle_env":
            addr = int(f[0], 16)
            if int(f[1], 16) != 12 or not 0x20000000 <= addr <= 0x20005000 - 12:
                raise ValueError("invalid idle ADC report")
            return addr
    return None


def power_sample(t, env_addr=None):
    """MVP1 updates the ADC report only at inhibited idle, never during a run."""
    idle(t)
    seq = t.word(env_addr) if env_addr else None
    t.write(t.layout["board_report"] + 4, b"MVP1")
    time.sleep(0.05)
    idle(t)
    b = struct.unpack("<16I", t.read(t.layout["board_report"], 64))
    s = struct.unpack("<8I", t.read(t.layout["supply_report"], 32))
    if (
        s[0] != 1
        or s[1] not in (2, 3)
        or s[6]
        or b[10] != s[2]
        or not s[3] <= b[10] <= s[4]
        or not 3000 <= b[9] <= 3550
    ):
        raise RuntimeError("inconsistent idle supply sample")
    result = dict(cells=s[1], bus_mv=b[10], vdda_mv=b[9])
    if env_addr:
        gen, ts, ref = struct.unpack("<3I", t._read(env_addr, 12))
        if gen != (seq + 1) & 0xFFFFFFFF or not 0 < ts < 4095 or not ref or ref != b[8]:
            raise RuntimeError("stale or invalid inhibited temperature sample")
        result.update(mcu_ts_raw=ts, vref_raw=ref, mcu_ts_mv=round(1200 * ts / ref, 2))
    return result


def field_state(words):
    """Loss of track takes priority even if the same frame also reports weak."""
    flags = [decode(word)[1] for word in words]
    if any(mg & 8 for mg in flags):
        return "lost"
    if any((mg & 3) in (1, 3) for mg in flags):
        return "strong_or_invalid"
    return "weak" if any(mg & 2 for mg in flags) else "normal"


def watch(t, listing, seconds, cancelled, *, clock=time.monotonic, sleep=time.sleep):
    """Sample one pair per second. Never prepare, issue torque, or clear a fault."""
    addr = address(listing)
    env_addr = environment_address(listing)
    start = clock()
    previous = None
    states = Counter()
    by_clock = {9: Counter(), 4.5: Counter()}
    last_time = {}
    max_gap = 0
    first = None
    low = high = 0
    weak_seen = False
    first_ts = None
    cells = None
    for i in range(seconds):
        while clock() < start + i:
            if cancelled():
                raise InterruptedError("STOP during idle watch")
            sleep(min(0.1, max(0, start + i - clock())))
        if cancelled():
            raise InterruptedError("STOP during idle watch")
        if clock() - start >= seconds:
            raise RuntimeError("incomplete monitoring interval")
        if i % 5 == 0 or i == seconds - 1:
            supply = power_sample(t, env_addr)
            if cells is not None and cells != supply["cells"]:
                raise RuntimeError("supply class changed during observation")
            cells = supply["cells"]
            if env_addr:
                # STM32F103xB typical slope. Relative trend only, no TS offset calibration.
                if first_ts is None:
                    first_ts = supply["mcu_ts_mv"]
                supply["mcu_delta_c"] = round((first_ts - supply["mcu_ts_mv"]) / 4.3, 2)
            print("POWER=" + json.dumps(dict(age_s=round(clock() - start, 3), **supply)), flush=True)
        clean_pair = True
        for slow in (False, True):
            if cancelled():
                raise InterruptedError("STOP during idle watch")
            raw = capture(t, addr, slow)
            age = round(clock() - start, 3)
            hz = 4.5 if slow else 9
            print("BURST=" + json.dumps([age, hz, raw]), flush=True)
            max_gap = max(max_gap, age - last_time.get(hz, 0))
            last_time[hz] = age
            state = field_state(raw)
            states[state] += 1
            by_clock[hz][state] += 1
            clean_pair &= state == "normal"
            if state != previous:
                print("FIELD_STATE=" + json.dumps(dict(age_s=age, mhz=hz, state=state)), flush=True)
                previous = state
            if state in ("strong_or_invalid", "lost"):
                raise ValueError("unsafe field status: " + state)
            weak_seen |= state == "weak"
            for word in raw:
                angle = word >> 10
                if first is None:
                    first = angle
                delta = (angle - first + 8192) % 16384 - 8192
                low, high = min(delta, low), max(delta, high)
    # A span violation on a fixed bench needs investigation even if the
    # final samples look quiet. Never allow a stale pending motion request.
    result = dict(
        samples=2 * seconds * 16,
        states=dict(states),
        batches_by_mhz=by_clock,
        max_gap_s=round(max_gap, 3),
        span_counts=high - low,
        elapsed_s=round(clock() - start, 3),
        weak_seen=weak_seen,
    )
    print("WATCH=" + json.dumps(result), flush=True)
    if not clean_pair:
        raise ValueError("persistent weak field at end of watch")
    if high - low > MAX_SPAN_COUNTS:
        raise ValueError("stationary drift outside preflight limit")
    # The independent batches must be clean in their own right. Also retain
    # the stopped angle across the boundary, including a 16383 -> 0 wrap.
    check = qualify(t, listing, cancelled, clock=clock, sleep=sleep, watched=(first, low, high))
    if check["weak_batches"]:
        raise ValueError("weak field recurred in final qualification")
    return dict(check, watch=result)


def qualify(t, listing, cancelled, *, sleep=time.sleep, clock=time.monotonic, watched=None):
    """Never restart a failed command. Recheck only before preparation at idle."""
    addr = address(listing)
    idle(t)
    deadline = clock() + WAIT_SECONDS
    weak = good = 0
    first = None
    low = high = 0
    if watched is not None:
        origin, watch_low, watch_high = watched
    for _ in range(32):
        if cancelled():
            raise InterruptedError("STOP during inhibited encoder check")
        if clock() >= deadline:
            break
        words = capture(t, addr, False)
        batch = [decode(x) for x in words]
        if any((mg & 0xB) not in (0, 2) for _, mg in batch):
            raise ValueError("encoder lost track, strong or invalid field during preflight")
        if any(mg & 2 for _, mg in batch):
            weak += 1
            good = 0
            first = None
            low = high = 0
        else:
            if first is None:
                first = batch[0][0]
            for raw, _ in batch:
                delta = (raw - first + 8192) % 16384 - 8192
                low, high = min(low, delta), max(high, delta)
                if watched is not None:
                    offset = (raw - origin + 8192) % 16384 - 8192
                    watch_low, watch_high = min(watch_low, offset), max(watch_high, offset)
                    if watch_high - watch_low > MAX_SPAN_COUNTS:
                        raise ValueError("stationary drift between watch and qualification")
            if high - low > MAX_SPAN_COUNTS:
                raise ValueError(f"shaft not stationary or encoder jitter exceeds {MAX_SPAN_COUNTS} counts")
            good += 1
            if good == READY_BATCHES and clock() < deadline:
                if cancelled():
                    raise InterruptedError("STOP during inhibited encoder check")
                result = dict(clean_frames=16 * good, weak_batches=weak, span_counts=high - low)
                if watched is not None:
                    result["combined_span_counts"] = watch_high - watch_low
                return result
        sleep(0.04)
    raise ValueError(
        f"encoder not ready, {weak} weak batches and {good}/{READY_BATCHES} clean batches, stayed inhibited"
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--connect", action="store_true")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument(
        "--recover-weak",
        action="store_true",
        help="explicitly reset only an inhibited weak-field MCU latch, then observe for 30 s. Never drive",
    )
    mode.add_argument(
        "--qualify",
        action="store_true",
        help="exercise the pre-motion check without enabling PWM",
    )
    mode.add_argument(
        "--watch-seconds",
        type=int,
        choices=range(1, 3601),
        metavar="1..3600",
        help="inhibited SSI and supply monitoring, followed by an independent check",
    )
    mode.add_argument("--pairs", type=int, default=24, choices=range(1, 121), metavar="1..120")
    a = p.parse_args()
    image, layout = motion_stlink.load_manifest("manifest.json")
    addr = address(Path("symbols.txt"))
    print("IMAGE_SHA256=" + json.dumps(hashlib.sha256(image).hexdigest()))
    if not a.connect:
        return
    cancelled = Path("stop.request").exists
    reset = False
    if a.recover_weak:
        reset = reset_weak_latch(image, layout, cancelled)
        a.watch_seconds = 30
    with motor_lab.connect() as probe:
        t = motion_stlink.StlinkMotionTransport(probe, image, layout)
        if t.verify()["mode"]:
            raise RuntimeError("motion in progress")
        idle(t)
        if a.qualify or a.watch_seconds:
            try:
                listing = Path("symbols.txt")
                result = (
                    watch(t, listing, a.watch_seconds, cancelled)
                    if a.watch_seconds
                    else qualify(t, listing, cancelled)
                )
                if a.recover_weak:
                    result["mcu_reset"] = reset
                print("QUALIFIED=" + json.dumps(result))
            except (ValueError, RuntimeError, InterruptedError) as error:
                print("REJECTED=" + json.dumps(str(error)))
                raise SystemExit(2)
            finally:
                idle(t)
                print("HIGHZ=true")
            return
        streams = [[], []]
        start = time.monotonic()
        for _ in range(a.pairs):
            for slow in (False, True):
                raw = capture(t, addr, slow)
                streams[slow].extend(raw)
                print("BURST=" + json.dumps([round(time.monotonic() - start, 3), 4.5 if slow else 9, raw]))
                time.sleep(0.025)
        idle(t)
        print("HIGHZ=true")
        for name, stream in zip(("FAST", "SLOW"), streams):
            print(name + "=" + json.dumps(summarize(stream)))


if __name__ == "__main__":
    main()
