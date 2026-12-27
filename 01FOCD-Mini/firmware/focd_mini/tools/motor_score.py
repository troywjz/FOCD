#!/usr/bin/env python3
"""Compile a local MIDI/recital CSV into the compact motor score format."""
from __future__ import annotations

import argparse
import csv
import json
import struct
import sys
import zlib
from pathlib import Path

from replay import read_events
from midi_events import MAX_END_TICK as SOURCE_LIMIT
from musicxml_events import EXTENSIONS, read_piano

MAGIC = 0x3143534D
MAX_EVENTS = 128
MAX_END_TICK = 600_000
MIN_DURATION = 1_200
MAX_DURATION = 20_000
MIN_FREQ = 250_000
MAX_FREQ = 1_000_000
HEADER = struct.Struct("<4I")
RECORD = struct.Struct("<4I")
CSV_HEADER = ("start_tick", "duration_ticks", "freq_mhz", "velocity")


class ScoreError(ValueError):
    """Invalid source material or score binary."""


def _validate(rows: list[tuple[int, int, int, int]]) -> int:
    if not 1 <= len(rows) <= MAX_EVENTS:
        raise ScoreError(f"event count must be 1..{MAX_EVENTS}")
    previous_start = -1
    previous_end = 0
    last_end = 0
    for index, row in enumerate(rows):
        if len(row) != 4 or any(type(value) is not int for value in row):
            raise ScoreError(f"event {index + 1}: expected four integers")
        start, duration, freq, velocity = row
        if start < 0 or start < previous_start:
            raise ScoreError(f"event {index + 1}: start ticks must be sorted and nonnegative")
        if not MIN_DURATION <= duration <= MAX_DURATION:
            raise ScoreError(f"event {index + 1}: duration must be {MIN_DURATION}..{MAX_DURATION} ticks")
        end = start + duration
        if end > MAX_END_TICK:
            raise ScoreError(f"event {index + 1}: end exceeds {MAX_END_TICK} ticks")
        if start < previous_end:
            raise ScoreError(f"event {index + 1}: monophonic events overlap")
        if not MIN_FREQ <= freq <= MAX_FREQ:
            raise ScoreError(f"event {index + 1}: frequency must be {MIN_FREQ}..{MAX_FREQ} mHz")
        if not 1 <= velocity <= 127:
            raise ScoreError(f"event {index + 1}: velocity must be 1..127")
        previous_start, previous_end, last_end = start, end, max(last_end, end)
    return last_end


def _octave_fit(row: tuple[int, int, int, int]) -> tuple[int, int, int, int]:
    start, duration, freq, velocity = row
    if not 0 < freq < 10_000_000:
        raise ScoreError("frequency must be positive and below the source Nyquist limit")
    while freq < MIN_FREQ:
        freq *= 2
    while freq > MAX_FREQ:
        # Integer millihertz division rounds to the nearest mHz.
        freq = (freq + 1) // 2
    return start, duration, freq, velocity


def _keep_melody(rows: list[tuple[int, int, int, int]]) -> tuple[list[tuple[int, int, int, int]], int]:
    """At each free onset, choose the strongest attack and let it finish."""
    ordered = sorted(rows, key=lambda row: (row[0], -row[3], -row[2], row[1]))
    kept: list[tuple[int, int, int, int]] = []
    end = 0
    for row in ordered:
        if row[0] >= end:
            kept.append(row)
            end = row[0] + row[1]
    return kept, len(rows) - len(kept)


def _fit_line(rows):
    """Keep pitch classes, minimize octave jumps between consecutive attacks."""
    path = []
    costs = {0: 0}
    last = 0
    for start, length, hz, _ in rows:
        choices = {}
        for shift in range(-6, 20):
            freq = hz << shift if shift >= 0 else (hz + (1 << (-shift-1))) >> -shift
            if MIN_FREQ <= freq <= MAX_FREQ:
                choices[shift] = freq
        penalty = 0 if not path else (1 if start - last >= 3000 else 9)
        parents = {}
        for shift in choices:
            parents[shift] = min(costs, key=lambda k: costs[k]+penalty*abs(shift-k))
        costs = {s: costs[p]+penalty*abs(s-p)+abs(s) for s,p in parents.items()}
        path.append((choices, parents))
        last = start + length
    key = min(costs, key=costs.get)
    out = []
    for (t,d,_,v), (choices, parents) in zip(reversed(rows), reversed(path)):
        out.append((t,d,choices[key],v))
        key = parents[key]
    return out[::-1]


def _source(path, melody, octave_fit, omit_short=False):
    source = Path(path)
    piano = None
    try:
        if source.suffix.lower() in EXTENSIONS:
            piano = read_piano(source)
            rows = piano.top_line() if melody else piano.events
        else:
            rows = [tuple(row) for row in read_events(source)]
    except (OSError, csv.Error, ValueError) as exc:
        raise ScoreError(str(exc)) from exc
    notes: list[str] = []
    if piano:
        notes.append(f"已读入 {len(piano.measures)-1} 小节，合并 {piano.ties} 条延音线，"
                     f"保留 {len(piano.events)} 个发音事件。力度按 96 处理。")
        if melody:
            notes.append(f"采用第一谱表每个起音的最高音，共 {len(rows)} 次起音。")
    if not rows:
        raise ScoreError("score contains no events")
    if any(t < 0 or length < 2 or t + length > SOURCE_LIMIT or
           not 0 < f < 10_000_000 or not 1 <= v <= 127
           for t, length, f, v in rows):
        raise ScoreError("invalid source event")
    if omit_short:
        keep = [row for row in rows if row[1] >= MIN_DURATION]
        notes.append(f"按指定规则略去 {len(rows)-len(keep)} 个短于 60 ms 的音符。")
        if not keep:
            raise ScoreError("no playable notes remain after filtering")
        rows = keep
    if melody and not piano:
        rows, removed = _keep_melody(rows)
        notes.append(f"旋律模式在空闲时保留同时起音中力度最高的音符，筛除 {removed} 个重叠事件。")
    elif any(b[0] < a[0] + a[1] for a, b in zip(rows, rows[1:])):
        raise ScoreError("overlap or unsorted input, use --melody to select a melody line")

    if octave_fit:
        fitted = _fit_line(rows) if piano and melody else [_octave_fit(row) for row in rows]
        moved = [a for a, b in zip(rows, fitted) if a[2] != b[2]]
        rows = fitted
        notes.append(f"八度适配已移动 {len(moved)} 个音符到 250000..1000000 mHz 音域。")
    else:
        notes.append("未启用八度适配，超出目标音域的音符将被拒绝。")

    return rows, notes, piano


def encode_score(rows):
    last_end = _validate(rows)
    records = b"".join(RECORD.pack(*row) for row in rows)
    return HEADER.pack(MAGIC, len(rows), last_end, zlib.crc32(records) & 0xFFFFFFFF) + records


def compile_score(path, *, melody: bool = False, octave_fit: bool = False):
    """Return (binary, validated rows, user-readable conversion notes)."""
    rows, notes, _ = _source(path, melody, octave_fit)
    binary = encode_score(rows)
    last_end = rows[-1][0]+rows[-1][1]
    notes.append(f"预检通过，共 {len(rows)} 个单声部事件，末拍 {last_end}（20 kHz tick）。")
    return binary, rows, notes


def split_score(path, *, melody=False, octave_fit=False, omit_short=False):
    """Split an explicitly selected local source without changing its clock.

    Return ([(absolute start tick, playable rows)], notes). Parts are
    independent. The player never auto-queues the next part.
    """
    rows, notes, piano = _source(path, melody, octave_fit, omit_short)
    bars = iter(piano.measures[8:-1:8] if piano else ())
    boundary = next(bars, SOURCE_LIMIT+1)
    chunks, current = [], []
    origin, divided, last_end = 0, 0, 0
    for start, duration, freq, velocity in rows:
        if duration < MIN_DURATION:
            raise ScoreError("note shorter than 60 ms, omit it explicitly or edit the source")
        # Distribute the remainder evenly, avoiding a tiny tail at the end
        # of a long sustain. No source ticks are added or dropped.
        pieces = (duration + MAX_DURATION - 1)//MAX_DURATION
        divided += pieces > 1
        for i in range(pieces):
            t = start + duration*i//pieces
            stop = start + duration*(i+1)//pieces
            while t >= boundary:
                if current:
                    _validate(current)
                    chunks.append((origin,current))
                origin, current = max(boundary,origin,last_end), []
                boundary = next(bars, SOURCE_LIMIT+1)
            if len(current) == MAX_EVENTS or stop-origin > MAX_END_TICK:
                if current:
                    _validate(current)
                    chunks.append((origin, current))
                origin, current = t, []
            current.append((t-origin, stop-t, freq, velocity))
            last_end = stop
    _validate(current)
    chunks.append((origin, current))
    notes.append(f"拆分 {divided} 个长延音，共导出 {len(chunks)} 个独立乐句。各段需单独播放。")
    return chunks, notes


def export_parts(folder, chunks, notes):
    dest = Path(folder)
    dest.mkdir(parents=True, exist_ok=False)
    index = []
    for number, (origin, rows) in enumerate(chunks, 1):
        part = dest / f"part_{number:03}.csv"
        data = encode_score(rows)
        write_csv(part, rows)
        with part.with_suffix(".bin").open("xb") as stream:
            stream.write(data)
        index.append(dict(file=part.name, start_tick=origin, events=len(rows),
                          end_tick=origin+rows[-1][0]+rows[-1][1]))
    with (dest/"parts.json").open("x", encoding="utf-8") as stream:
        json.dump(dict(hz=20000, conversions=notes, parts=index), stream, indent=2, ensure_ascii=False)


def decode_score(data: bytes) -> list[tuple[int, int, int, int]]:
    if not isinstance(data, bytes) or len(data) < HEADER.size:
        raise ScoreError("score is shorter than the 16-byte header")
    magic, count, declared_end, crc = HEADER.unpack_from(data)
    if magic != MAGIC:
        raise ScoreError("invalid score magic")
    if not 1 <= count <= MAX_EVENTS:
        raise ScoreError(f"event count must be 1..{MAX_EVENTS}")
    expected_size = HEADER.size + count * RECORD.size
    if len(data) != expected_size:
        raise ScoreError(f"score length must be exactly {expected_size} bytes")
    records = data[HEADER.size:]
    if zlib.crc32(records) & 0xFFFFFFFF != crc:
        raise ScoreError("score CRC32 mismatch")
    rows = [RECORD.unpack_from(records, offset) for offset in range(0, len(records), RECORD.size)]
    actual_end = _validate(rows)
    if declared_end != actual_end:
        raise ScoreError("header last_end_tick does not match records")
    return rows


def write_csv(path, rows) -> None:
    target = Path(path)
    rows = [tuple(row) for row in rows]
    _validate(rows)
    with target.open("x", newline="", encoding="ascii") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(CSV_HEADER)
        writer.writerows(rows)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="local .mid/.midi or event .csv")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--output", type=Path, help="new binary score file")
    mode.add_argument("--parts", type=Path, help="new folder for independent short sections")
    parser.add_argument("--omit-short", action="store_true", help="discard sub-60ms notes when splitting")
    parser.add_argument("--csv", type=Path, help="also write validated event CSV")
    parser.add_argument("--melody", action="store_true", help="select strongest simultaneous attack and skip overlaps")
    parser.add_argument("--octave-fit", action="store_true", help="move pitches by octaves into target range")
    args = parser.parse_args(argv)
    try:
        if args.parts:
            if args.csv:
                raise ScoreError("--parts writes individual CSV files, remove --csv")
            chunks, notes = split_score(args.input, melody=args.melody, octave_fit=args.octave_fit,
                                        omit_short=args.omit_short)
            export_parts(args.parts, chunks, notes)
            print(*notes, sep="\n")
            print("输出目录", args.parts)
            return 0
        if args.omit_short:
            raise ScoreError("--omit-short requires --parts")
        binary, rows, notes = compile_score(args.input, melody=args.melody, octave_fit=args.octave_fit)
        outputs = [args.output, *([args.csv] if args.csv else [])]
        resolved = [path.resolve() for path in outputs]
        if len(set(resolved)) != len(resolved) or args.input.resolve() in resolved:
            raise ScoreError("input and output paths must be distinct")
        if any(p.exists() for p in outputs):
            raise ScoreError("destination already exists")
        with args.output.open("xb") as stream:
            stream.write(binary)
        if args.csv:
            write_csv(args.csv, rows)
    except (ScoreError, OSError, csv.Error) as exc:
        print(f"motor_score: error: {exc}", file=sys.stderr)
        return 2
    for line in notes:
        print(line)
    print(f"wrote {len(binary)} bytes to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
