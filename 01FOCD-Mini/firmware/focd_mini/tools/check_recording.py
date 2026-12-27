#!/usr/bin/env python3
"""Check a local PCM16 WAV against the replay.py event CSV (offline)."""
from __future__ import annotations

import argparse
import array
import csv
import json
import math
import sys
import wave
from pathlib import Path

CLOCK_HZ = 20_000
HEADER = ("start_tick", "duration_ticks", "freq_mhz", "velocity")
MAX_CSV_BYTES = 1024 * 1024
MAX_WAV_BYTES = 64 * 1024 * 1024
MAX_EVENTS = 128
MAX_FRAMES = 3_600_000


def read_events(path: Path) -> list[tuple[int, int, int]]:
    if path.stat().st_size > MAX_CSV_BYTES:
        raise ValueError("event CSV exceeds 1 MiB")
    rows = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream, strict=True)
        if tuple(next(reader, ())) != HEADER:
            raise ValueError("CSV header must be " + ",".join(HEADER))
        for line, row in enumerate(reader, 2):
            if len(row) != 4 or any(not v.isascii() or not v.isdecimal() for v in row):
                raise ValueError(f"invalid CSV row at line {line}")
            start, duration, freq, velocity = map(int, row)
            if duration < 2 or start + duration > 12_000_000 or not 1 <= freq <= 9_999_999 or not 1 <= velocity <= 127:
                raise ValueError(f"out-of-range event at line {line}")
            rows.append((start, duration, freq))
            if len(rows) > MAX_EVENTS:
                raise ValueError(f"event limit is {MAX_EVENTS}")
    rows.sort()
    if not rows:
        raise ValueError("event CSV has no notes")
    if any(a[0] + a[1] > b[0] for a, b in zip(rows, rows[1:])):
        raise ValueError("overlapping notes are ambiguous for this monophonic check")
    return rows


def read_wav(path: Path) -> tuple[int, list[float]]:
    if path.stat().st_size > MAX_WAV_BYTES:
        raise ValueError("WAV exceeds 64 MiB")
    with wave.open(str(path), "rb") as wav:
        channels, width, rate, frames = (wav.getnchannels(), wav.getsampwidth(),
                                         wav.getframerate(), wav.getnframes())
        if channels not in (1, 2) or width != 2 or wav.getcomptype() != "NONE":
            raise ValueError("WAV must be uncompressed PCM 16-bit mono or stereo")
        if not 8_000 <= rate <= 96_000 or frames > MAX_FRAMES:
            raise ValueError("WAV rate must be 8..96 kHz and at most 3,600,000 frames")
        raw = wav.readframes(frames)
        if len(raw) != frames * channels * width:
            raise ValueError("WAV data is shorter than its declared frame count")
    samples = array.array("h")
    samples.frombytes(raw)
    if sys.byteorder != "little":
        samples.byteswap()
    if channels == 1:
        mono = [v / 32768.0 for v in samples]
    else:
        mono = [(samples[i] + samples[i + 1]) / 65536.0
                for i in range(0, len(samples), 2)]
    return rate, mono


def rms(samples: list[float]) -> float:
    return math.sqrt(sum(x * x for x in samples) / max(1, len(samples)))


def power_at(data: list[float], rate: int, freq: float) -> float:
    # Goertzel power, bounded by the selected window and candidate count.
    omega = 2 * math.pi * freq / rate
    coeff = 2 * math.cos(omega)
    s1 = s2 = 0.0
    for value in data:
        s0 = value + coeff * s1 - s2
        s2, s1 = s1, s0
    return s1 * s1 + s2 * s2 - coeff * s1 * s2


def check(rate: int, samples: list[float], events: list[tuple[int, int, int]], offset_ms: int) -> dict:
    if offset_ms < 50 or offset_ms > 60_000:
        raise ValueError("--offset-ms must reserve 50..60000 ms of pre-note audio")
    offset = round(offset_ms * rate / 1000)
    background = samples[:offset]
    if len(background) < rate // 20:
        raise ValueError("recording has less than 50 ms of pre-note background")
    bg = rms(background)
    # 41 linearly spaced probes cover +/-5%; enough resolution for the
    # report while keeping worst-case CPU bounded.
    results = []
    for index, (tick, duration, freq_mhz) in enumerate(events, 1):
        start = offset + round(tick * rate / CLOCK_HZ)
        end = start + round(duration * rate / CLOCK_HZ)
        # Keep short notes measurable: trim at most 8% at either edge, with a
        # 2 ms floor to avoid attack/release transients dominating the window.
        trim = min(round(0.015 * rate), max(round(0.002 * rate), round((end - start) * 0.08)))
        lo, hi = start + trim, end - trim
        if end > len(samples) or hi <= lo:
            raise ValueError(f"note {index} or its analysis interval extends beyond the recording")
        count = min(hi - lo, round(0.12 * rate), 4096)
        if count < max(256, round(4 * rate / (freq_mhz / 1000))):
            raise ValueError(f"note {index} is too short for reliable frequency analysis")
        # Center the analysis window within the stable portion.
        lo += (hi - lo - count) // 2
        segment = samples[lo:lo + count]
        level = rms(segment)
        target = freq_mhz / 1000
        if target >= rate * 0.45:
            raise ValueError(f"note {index} frequency is too high for the WAV sample rate")
        window = [0.5 - 0.5 * math.cos(2 * math.pi * i / (count - 1)) for i in range(count)]
        tapered = [sample * weight for sample, weight in zip(segment, window)]
        energy = sum(sample * sample for sample in tapered)
        candidates = [target * (0.95 + i * 0.0025) for i in range(41)]
        powers = [power_at(tapered, rate, f) for f in candidates]
        best = max(range(len(powers)), key=powers.__getitem__)
        measured = candidates[best]
        error_pct = abs(measured / target - 1) * 100
        # A coherent sinusoid concentrates a substantial fraction of tapered
        # window energy in its fundamental; broadband noise does not.
        coherence = powers[best] / max(1e-30, count * energy)
        signal_ok = level >= 0.005 and level >= max(0.003, bg * 3.0)
        pitch_ok = error_pct <= 3.0 and coherence >= 0.025
        results.append({"note": index, "expected_hz": round(target, 2),
                        "measured_hz": round(measured, 2), "error_percent": round(error_pct, 2),
                        "coherence": round(coherence, 5),
                        "rms": round(level, 5), "pitch_ok": pitch_ok,
                        "signal_ok": signal_ok, "pass": pitch_ok and signal_ok})
    # Prevent a silent/noisy prelude from becoming the comparison baseline.
    background_ok = bg <= 0.08
    return {"sample_rate": rate, "channels_checked": "mono mix", "offset_ms": offset_ms,
            "background_rms": round(bg, 5), "background_ok": background_ok,
            "pass": background_ok and all(r["pass"] for r in results), "notes": results}


def estimate_offset(rate: int, samples: list[float], events: list[tuple[int, int, int]]) -> tuple[int, float]:
    """Find a leading quiet interval whose aligned note windows match the CSV."""
    song_end = max(start + duration for start, duration, _ in events)
    latest = len(samples) - round(song_end * rate / CLOCK_HZ)
    if latest < round(.05 * rate):
        raise ValueError("recording is too short for the event sequence and 50 ms background")
    # Sparse anchors bound work for long event lists; final acceptance checks every note.
    anchors = events if len(events) <= 8 else [events[round(i * (len(events)-1) / 7)] for i in range(8)]
    step = max(1, round(.01 * rate), latest // 1000)

    def score(offset: int) -> float:
        bg = rms(samples[max(0, offset - round(.05 * rate)):offset])
        if bg > .08:
            return -1.0
        values = []
        for tick, duration, freq_mhz in anchors:
            start = offset + round((tick + duration * .5) * rate / CLOCK_HZ)
            count = min(round(.035 * rate), round(duration * rate / CLOCK_HZ) - 2)
            count = min(count, 4096)
            if count < max(256, round(4 * rate / (freq_mhz / 1000))):
                continue
            lo = start - count // 2
            if lo < 0 or lo + count > len(samples):
                continue
            segment = samples[lo:lo + count]
            windowed = [v * (0.5 - 0.5 * math.cos(2 * math.pi * i / (count - 1))) for i, v in enumerate(segment)]
            energy = sum(v*v for v in windowed)
            target = freq_mhz / 1000
            powers = [power_at(windowed, rate, target * (0.97 + i * .01)) for i in range(7)]
            peak = max(powers)
            coherence = peak / max(1e-30, count * energy)
            level = rms(segment)
            values.append(min(1.0, coherence / .08) if level >= .005 and level >= max(.003, bg*3) else 0.0)
        return sum(values) / max(1, len(anchors))

    candidates = range(round(.05 * rate), latest + 1, step)
    ranked = sorted(((score(pos), pos) for pos in candidates), reverse=True)[:4]
    if not ranked or ranked[0][0] < .45:
        raise ValueError("auto-offset found no confident alignment; check recording and CSV")
    coarse, pos = ranked[0]
    # Refine the best coarse peak at 2 ms resolution.
    lo, hi = max(round(.05*rate), pos-step), min(latest, pos+step)
    refined = max(((score(p), p) for p in range(lo, hi+1, max(1, round(.002*rate)))), default=(coarse, pos))
    if len(ranked) > 1 and ranked[1][0] > refined[0] * .92 and abs(ranked[1][1]-refined[1]) > step * 2:
        raise ValueError("auto-offset is ambiguous: multiple incompatible alignments")
    return round(refined[1] * 1000 / rate), refined[0]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("wav", type=Path, help="local uncompressed PCM16 WAV")
    parser.add_argument("events", type=Path, help="CSV emitted by tools/replay.py or midi_events.py")
    offsets = parser.add_mutually_exclusive_group(required=True)
    offsets.add_argument("--offset-ms", type=int,
                        help="recorded leading silence; CSV tick zero begins here")
    offsets.add_argument("--auto-offset", action="store_true", help="estimate leading silence from the recording")
    args = parser.parse_args(argv)
    try:
        if args.events.suffix.lower() in (".mid", ".midi", ".musicxml", ".xml"):
            from motor_score import compile_score
            events = [tuple(row[:3]) for row in compile_score(args.events)[1]]
        else:
            events = read_events(args.events)
        rate, samples = read_wav(args.wav)
        confidence = None
        offset_ms = args.offset_ms
        if args.auto_offset:
            offset_ms, confidence = estimate_offset(rate, samples, events)
        result = check(rate, samples, events, offset_ms)
        if confidence is not None:
            result["offset_estimate"] = {"confidence": round(confidence, 3), "hint": "high" if confidence >= .75 else "review"}
        print(json.dumps(result, indent=2))
        return 0 if result["pass"] else 1
    except (ValueError, OSError, EOFError, wave.Error, csv.Error) as exc:
        print(f"check_recording: error: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
