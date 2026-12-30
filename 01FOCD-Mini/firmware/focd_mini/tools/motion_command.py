"""Encode a local motion mailbox packet. Does not open ST-LINK or enable output."""
import argparse
from pathlib import Path
import struct

MODES = {"stop": 0, "current": 1, "velocity": 2, "position": 3, "relative": 4, "music": 5,
         "openloop":6,"stator_music":7,"current_probe":8,"align":9,"voltage_openloop":10,
         "rotating_music":11,"haptic":12}


def packet(mode, target, duration, session, seq):
    if mode not in MODES or not 0 < session < 2**32 or not 0 <= seq < 2**32:
        raise ValueError("invalid mode, session or sequence")
    if not -(2**31) <= target < 2**31 or not 1 <= duration <= (600000 if mode in ('music','stator_music','rotating_music') else 60000):
        raise ValueError("invalid target or duration")
    if mode == "stop":
        return struct.pack("<I", 0x504f5453)
    if mode=="haptic" and target!=0:
        raise ValueError("haptic captures the current position and requires target zero")
    words = (session, seq, MODES[mode], target & 0xffffffff, duration)
    data = struct.pack("<5I", *words)
    value = 2166136261
    for byte in data:
        value = ((value ^ byte)*16777619) & 0xffffffff
    # commit is zero throughout upload. Caller must verify the target's exact
    # ELF, permitted mode and hardware readiness before committing separately.
    return struct.pack("<I", 0) + data + struct.pack("<2I", 0, value)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=MODES)
    p.add_argument("target", type=int, nargs="?", default=0)
    p.add_argument("--duration-ms", type=int, default=1000)
    p.add_argument("--session", type=int, required=True)
    p.add_argument("--seq", type=int, required=True)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    try:
        data = packet(a.mode,a.target,a.duration_ms,a.session,a.seq)
        with a.output.open("xb") as f:
            f.write(data)
    except (OSError,ValueError) as e:
        p.error(str(e))
    print(f"Encoded {len(data)} bytes locally. No hardware was accessed.")


if __name__ == "__main__":
    main()
