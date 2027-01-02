"""Read the MotionServo stack watermark and IRQ slot maxima after STOP."""

import struct
from pathlib import Path


def residual_log(raw, zero, vdda, count, trip):
    """Decode only the first and last 16 isolated events, after verified STOP."""
    if len(raw) != 276:
        raise ValueError("invalid residual record size")
    if struct.unpack_from("<I", raw)[0] != 0x33434441:
        return None  # MOL2 diagnostics never publish operating zeros
    events = []
    for i in range(17):
        seq, u, v, w, bus, angle, phase = struct.unpack_from("<I6H", raw, 4 + 16 * i)
        if not seq:
            continue
        # Triggers are physical PWM-active samples. Match the 1200 mV/A
        # integer conversion in ADC order, including symmetric rounding.
        delta = [x - y for x, y in zip((u, v, w), zero[3:6])]
        ma = [(1 if x >= 0 else -1) * ((abs(x) * vdda * 5 + 12285) // 24570) for x in delta]
        events.append(
            dict(
                seq=seq,
                relative_us=seq * 50,
                angle=angle,
                previous_phase=phase,
                pwm=True,
                raw=[u, v, w, bus],
                ma=ma,
                residual_ma=sum(ma),
                consecutive_trip=bool(trip[0] == 0x4D415452 and trip[1] == 3 and trip[2] == seq + 1),
            )
        )
    if len(events) != min(count, 17) or len({e["seq"] for e in events}) != len(events):
        raise ValueError("incomplete residual log")
    return dict(total=count, events=sorted(events, key=lambda e: e["seq"]))


def attach_paired_ranks(log, raw):
    """Raw ADC1 U,V,W,U and ADC2 W,U,V. Do not classify the fused triple as raw."""
    if len(raw) != 280 or log is None:
        raise ValueError("invalid paired log")
    u, v, w, early = struct.unpack_from("<4h", raw)
    log["correction"] = [u, v, w, early]
    for i, e in enumerate(log["events"]):
        # Slot 0 always holds event 1. Later slots retain the latest 16.
        number = 1 if i == 0 else log["total"] - len(log["events"]) + 1 + i
        slot = 0 if number == 1 else 1 + (number - 2) % 16
        ranks = struct.unpack_from("<8H", raw, 8 + slot * 16)
        a, b, c, d, x, y, z, active = ranks
        fused = [sorted((d, y + u, a + early))[1], (b + z + v + 1) // 2, (c + x + w + 1) // 2]
        if active != 1 or fused != e["raw"][:3]:
            raise ValueError("inconsistent paired ADC record")
        e["adc1"] = list(ranks[:4])
        e["adc2"] = list(ranks[4:7])
        e["fused_and_bus"] = e.pop("raw")


def paired_trip(raw):
    """Decode a terminal record. A missing or late conversion has no usable rank set."""
    if len(raw) != 48:
        raise ValueError("invalid paired fault record size")
    magic, stage, index, flags, *words = struct.unpack("<4I16H", raw)
    if magic != 0x31544650:
        return None  # Earlier images only retained the running event ring.
    if stage not in (2, 4) or not index or flags & ~7:
        raise ValueError("invalid paired fault header")
    result = dict(stage=stage, index=index, bus_raw=words[14])
    if flags & 5:
        return dict(result, status="missing_adc2" if flags & 1 else "late_conversion")
    ranks = words[:7]
    result.update(status="captured", adc1=ranks[:4], adc2=ranks[4:])
    if flags & 2:
        zeros, limit = words[7:14], words[15]
        if not 0 < limit < 1024 or any(not 1920 <= x <= 2176 for x in zeros):
            raise ValueError("invalid paired zero or guard")
        names = ("adc1_u_early", "adc1_v", "adc1_w", "adc1_u", "adc2_w", "adc2_u", "adc2_v")
        result.update(zero=zeros, guard_counts=limit,
                      outside_guard=[name for name, x, z in zip(names, ranks, zeros) if abs(x-z) > limit])
    return result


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
    detail = None
    if "servo_neutral_detail" in symbols and trip[3]:
        values = struct.unpack("<9i", transport._read(symbols["servo_neutral_detail"], 36))
        names = ("conversion", "phase_u", "phase_v", "phase_w", "residual", "converted_bus", "reported_bus", "raw_pair")
        detail = dict(
            causes=[n for i, n in enumerate(names) if values[0] & (1 << i)],
            adc_status=values[1],
            phase_ma=values[2:5],
            residual_ma=values[5],
            raw_bus=values[6],
            converted_mv=values[7],
            reported_mv=values[8],
        )
    extra = {}
    if "servo_idle_env" in symbols:
        extra["zero_peak"] = struct.unpack("<6i", transport._read(symbols["servo_zero_peak"], 24))
        if "servo_pair" in symbols and transport.word(symbols["motion_board_report"] + 12) in (13, 17):
            fault = paired_trip(transport._read(symbols["servo_pair"] + 280, 48))
            if fault is not None:
                extra["paired_trip"] = fault
        if zero[6:] == (3, 5):
            vdda = transport.word(symbols["motion_board_report"] + 36)
            count = transport.word(symbols["motion_voltage_residual_events"])
            adc_trip = struct.unpack("<16I", transport._read(symbols["motion_adc_trip"], 64))
            extra["residual_log"] = residual_log(
                transport._read(symbols["servo_workspace"], 276), zero, vdda, count, adc_trip
            )
            if "servo_pair" in symbols and count:
                attach_paired_ranks(extra["residual_log"], transport._read(symbols["servo_pair"], 280))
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
                    neutral_trip=detail,
                    reserve=end - base,
                    untouched=untouched,
                    observed_used=end - base - untouched,
                    **extra,
                )
            untouched += 4
    raise ValueError("stack watermark missing active stack")
