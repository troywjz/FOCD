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


def idle(t):
    board = struct.unpack("<16I", t.read(t.layout["board_report"], 64))
    if (
        board[0] != 1
        or any(board[1:5])
        or board[11]
        or t.word(0x40012C00) & 1
        or t.word(0x40012C20)
        or t.word(0x40012C44) & 32768
        or t.word(0x4001080C) & 160 != 32
        or t.word(0x40010C0C) & 3
    ):
        raise RuntimeError("expected inhibited idle with no control frames")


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


def qualify(t, listing, cancelled, *, sleep=time.sleep, clock=time.monotonic):
    """Never restart a failed command. Recheck only before preparation at idle."""
    addr = address(listing)
    idle(t)
    deadline = clock() + WAIT_SECONDS
    weak = good = 0
    first = None
    low = high = 0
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
            if high - low > MAX_SPAN_COUNTS:
                raise ValueError(f"shaft not stationary or encoder jitter exceeds {MAX_SPAN_COUNTS} counts")
            good += 1
            if good == READY_BATCHES and clock() < deadline:
                if cancelled():
                    raise InterruptedError("STOP during inhibited encoder check")
                return dict(clean_frames=16 * good, weak_batches=weak, span_counts=high - low)
        sleep(0.04)
    raise ValueError(
        f"encoder not ready, {weak} weak batches and {good}/{READY_BATCHES} clean batches, stayed inhibited"
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--connect", action="store_true")
    p.add_argument(
        "--qualify",
        action="store_true",
        help="exercise the pre-motion check without enabling PWM",
    )
    p.add_argument("--pairs", type=int, default=24, choices=range(1, 121), metavar="1..120")
    a = p.parse_args()
    image, layout = motion_stlink.load_manifest("manifest.json")
    addr = address(Path("symbols.txt"))
    print("IMAGE_SHA256=" + json.dumps(hashlib.sha256(image).hexdigest()))
    if not a.connect:
        return
    with motor_lab.connect() as probe:
        t = motion_stlink.StlinkMotionTransport(probe, image, layout)
        if t.verify()["mode"]:
            raise RuntimeError("motion in progress")
        idle(t)
        if a.qualify:
            try:
                print("QUALIFIED=" + json.dumps(qualify(t, Path("symbols.txt"), Path("stop.request").exists)))
            except (ValueError, InterruptedError) as error:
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
