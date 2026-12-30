"""Read the MotionServo stack watermark and IRQ slot maxima after STOP."""

import struct
from pathlib import Path


def read_evidence(transport, listing=Path("symbols.txt")):
    if not transport.verified:
        raise ValueError("unverified image")
    symbols = {}
    for row in listing.read_text(encoding="utf-8").splitlines():
        fields = row.split()
        if len(fields) >= 3:
            symbols[fields[-1]] = int(fields[0], 16)
    if "servo_slot_peak" not in symbols:
        return None
    base, end, slots = (symbols[k] for k in ("_sstack", "_estack", "servo_slot_peak"))
    if not (0x20000000 <= slots <= base - 80 and base < end == 0x20005000):
        raise ValueError("invalid stack or timing range")
    peak = struct.unpack("<20I", transport._read(slots, 80))
    zero = struct.unpack("<8I", transport._read(symbols["motion_zero_report"], 32))
    trip = struct.unpack("<4I", transport._read(symbols["servo_zero_trip"], 16))
    # Read only the painted prefix. No stack contents are persisted.
    untouched = 0
    for address in range(base, end, 64):
        raw = transport._read(address, min(64, end - address))
        for (word,) in struct.iter_unpack("<I", raw):
            if word != 0xA55AC33C:
                return dict(
                    slot_cycles=peak,
                    zero=zero,
                    zero_trip=trip,
                    reserve=end - base,
                    untouched=untouched,
                    observed_used=end - base - untouched,
                )
            untouched += 4
    raise ValueError("stack watermark missing active stack")
