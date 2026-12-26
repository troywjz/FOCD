#!/usr/bin/env python3
"""Convert local SMF 0/1 PPQN MIDI notes into 20 kHz model event CSV."""

from __future__ import annotations

import argparse
import csv
import math
import struct
import sys
from collections import defaultdict, deque
from dataclasses import dataclass
from fractions import Fraction
from pathlib import Path

CLOCK_HZ = 20_000
MAX_EVENTS = 8192
MAX_END_TICK = 12_000_000
CSV_HEADER = ("start_tick", "duration_ticks", "freq_mhz", "velocity")


class MidiError(ValueError):
    """Invalid, damaged, or unsupported MIDI input."""


@dataclass(frozen=True)
class Event:
    tick: int
    track: int
    order: int
    kind: str
    data: tuple[int, ...]


def _vlq(data: bytes, pos: int, limit: int) -> tuple[int, int]:
    value = 0
    for _ in range(4):
        if pos >= limit:
            raise MidiError("truncated variable-length quantity")
        byte = data[pos]
        pos += 1
        value = (value << 7) | (byte & 0x7F)
        if not byte & 0x80:
            return value, pos
    raise MidiError("variable-length quantity exceeds four bytes")


def _parse_track(data: bytes, track: int) -> tuple[list[Event], int]:
    pos, tick, running, order = 0, 0, None, 0
    events: list[Event] = []
    saw_eot = False
    while pos < len(data):
        delta, pos = _vlq(data, pos, len(data))
        tick += delta
        if pos >= len(data):
            raise MidiError(f"track {track}: missing event status")
        first = data[pos]
        if first < 0x80:
            if running is None:
                raise MidiError(f"track {track}: data byte without running status")
            status = running
        else:
            status = first
            pos += 1
            if status < 0xF0:
                running = status
            else:  # SMF 1.0: Meta and SysEx events cancel running status.
                running = None

        if status == 0xFF:
            if order >= 8 * MAX_EVENTS:
                raise MidiError("too many channel or tempo events")
            if pos >= len(data):
                raise MidiError(f"track {track}: truncated meta event")
            meta = data[pos]
            pos += 1
            size, pos = _vlq(data, pos, len(data))
            end = pos + size
            if end > len(data):
                raise MidiError(f"track {track}: truncated meta payload")
            payload = data[pos:end]
            pos = end
            if meta == 0x51:
                if size != 3:
                    raise MidiError("tempo meta event must contain three bytes")
                tempo = int.from_bytes(payload, "big")
                if tempo == 0:
                    raise MidiError("zero MIDI tempo is invalid")
                events.append(Event(tick, track, order, "tempo", (tempo,)))
                order += 1
            elif meta == 0x2F:
                if size != 0:
                    raise MidiError("end-of-track meta event must be empty")
                saw_eot = True
                if pos != len(data):
                    raise MidiError(f"track {track}: data follows end-of-track")
                break
            continue

        if status in (0xF0, 0xF7):
            size, pos = _vlq(data, pos, len(data))
            pos += size
            if pos > len(data):
                raise MidiError(f"track {track}: truncated system-exclusive event")
            continue
        if status >= 0xF0:
            raise MidiError(f"track {track}: unsupported system status 0x{status:02x}")

        high, channel = status & 0xF0, status & 0x0F
        count = 1 if high in (0xC0, 0xD0) else 2
        vals = []
        for _ in range(count):
            if pos >= len(data):
                raise MidiError(f"track {track}: truncated channel event")
            value = data[pos]
            if value >= 0x80:
                raise MidiError(f"track {track}: invalid channel data byte")
            vals.append(value)
            pos += 1
        if high in (0x80, 0x90) or (high == 0xB0 and vals[0] == 64):
            events.append(Event(tick, track, order, "midi", (high, channel, *vals)))
            order += 1
            if order > 8 * MAX_EVENTS:
                raise MidiError("too many channel or tempo events")

    if not saw_eot:
        raise MidiError(f"track {track}: missing end-of-track event")
    return events, tick


def _parse_smf(raw: bytes) -> tuple[int, list[Event], list[int]]:
    if len(raw) < 14 or raw[:4] != b"MThd":
        raise MidiError("input is not a Standard MIDI File")
    header_size = int.from_bytes(raw[4:8], "big")
    if header_size != 6 or len(raw) < 14:
        raise MidiError("SMF header must have exactly six bytes")
    fmt, count, division = struct.unpack(">HHH", raw[8:14])
    if fmt not in (0, 1):
        raise MidiError("only SMF format 0 and 1 are supported")
    if count < 1 or (fmt == 0 and count != 1):
        raise MidiError("invalid track count for SMF format")
    if division & 0x8000 or division == 0:
        raise MidiError("SMPTE and zero-division MIDI are unsupported; use PPQN")
    pos, events, ends = 14, [], []
    for track in range(count):
        if pos + 8 > len(raw) or raw[pos:pos + 4] != b"MTrk":
            raise MidiError(f"track {track}: missing MTrk chunk")
        size = int.from_bytes(raw[pos + 4:pos + 8], "big")
        pos += 8
        end = pos + size
        if end > len(raw):
            raise MidiError(f"track {track}: truncated MTrk chunk")
        track_events, track_end = _parse_track(raw[pos:end], track)
        events.extend(track_events)
        if len(events) > 8 * MAX_EVENTS:
            raise MidiError("too many channel or tempo events")
        ends.append(track_end)
        pos = end
    if pos != len(raw):
        raise MidiError("unexpected trailing bytes after declared tracks")
    return division, events, ends


def _round_fraction(value: Fraction) -> int:
    # Nonnegative round-half-up; each absolute endpoint is rounded once.
    return (2 * value.numerator + value.denominator) // (2 * value.denominator)


def convert_bytes(raw: bytes) -> list[tuple[int, int, int, int]]:
    ppqn, events, track_ends = _parse_smf(raw)
    events.sort(key=lambda event: (event.tick, event.track, event.order))

    # Tempo events are global in SMF 1. Conflicting simultaneous declarations
    # have no portable ordering, so reject them explicitly.
    tempo_by_tick: dict[int, int] = {}
    for event in events:
        if event.kind == "tempo":
            tempo = event.data[0]
            previous = tempo_by_tick.get(event.tick)
            if previous is not None and previous != tempo:
                raise MidiError(f"conflicting tempo events at MIDI tick {event.tick}")
            tempo_by_tick[event.tick] = tempo

    # Exact microsecond timeline under piecewise tempo, then absolute 20 kHz
    # rounding avoids cumulative per-delta rounding drift.
    ticks = sorted({0, *tempo_by_tick.keys(), *(e.tick for e in events), *track_ends})
    us_at: dict[int, Fraction] = {0: Fraction(0)}
    tempo = tempo_by_tick.get(0, 500_000)
    prev = 0
    elapsed = Fraction(0)
    for tick in ticks:
        if tick > prev:
            elapsed += Fraction((tick - prev) * tempo, ppqn)
            prev = tick
        us_at[tick] = elapsed
        if tick in tempo_by_tick:
            tempo = tempo_by_tick[tick]

    def clock_tick(midi_tick: int) -> int:
        return _round_fraction(us_at[midi_tick] * CLOCK_HZ / 1_000_000)

    # queues hold (start MIDI tick, velocity); note-offs pair FIFO per track,
    # channel and pitch. Pedal-held releases are flushed on CC64 up.
    active: dict[tuple[int, int, int], deque[tuple[int, int]]] = defaultdict(deque)
    sustained: dict[tuple[int, int], list[tuple[int, int, int]]] = defaultdict(list)
    pedal: dict[tuple[int, int], bool] = defaultdict(bool)
    raw_notes: list[tuple[int, int, int, int]] = []

    def close_note(start: int, end: int, pitch: int, velocity: int) -> None:
        raw_notes.append((start, end, pitch, velocity))

    for event in events:
        if event.kind != "midi":
            continue
        high, channel, a, *tail = event.data
        if channel == 9:  # General MIDI percussion channel
            continue
        key = (event.track, channel, a) if high in (0x80, 0x90) else None
        if high == 0x90 and tail[0] > 0:
            active[key].append((event.tick, tail[0]))
        elif high == 0x80 or (high == 0x90 and tail[0] == 0):
            queue = active.get(key)
            if not queue:
                raise MidiError(f"track {event.track}: unmatched note-off at tick {event.tick}")
            start, velocity = queue.popleft()
            if not queue:
                active.pop(key, None)
            chan_key = (event.track, channel)
            if pedal[chan_key]:
                sustained[chan_key].append((start, event.tick, a, velocity))
            else:
                close_note(start, event.tick, a, velocity)
        elif high == 0xB0 and a == 64:
            chan_key = (event.track, channel)
            down = tail[0] >= 64
            if pedal[chan_key] and not down:
                for start, _off, pitch, velocity in sustained.pop(chan_key, []):
                    close_note(start, event.tick, pitch, velocity)
            pedal[chan_key] = down

    dangling = [(key, len(queue)) for key, queue in active.items() if queue]
    if dangling:
        raise MidiError("unpaired note-on remains at end of track")
    if sustained:
        raise MidiError("sustain pedal remains down at end of track")

    rows = []
    for start, end, pitch, velocity in raw_notes:
        start_clock, end_clock = clock_tick(start), clock_tick(end)
        duration = end_clock - start_clock
        if duration < 2:
            raise MidiError(f"note at MIDI tick {start} rounds to fewer than two clock ticks")
        # Equal temperament, A4=440 Hz; retain millihertz integer precision.
        freq_mhz = math.floor(440_000 * math.pow(2.0, (pitch - 69) / 12.0) + 0.5)
        if not 1 <= freq_mhz <= 9_999_999:
            raise MidiError(f"pitch {pitch} converts outside the supported frequency range")
        rows.append((start_clock, duration, freq_mhz, velocity))

    rows.sort(key=lambda row: (row[0], row[2], row[3], row[1]))
    if not rows:
        raise MidiError("MIDI contains no supported pitched notes")
    if len(rows) > MAX_EVENTS:
        raise MidiError(f"event count exceeds {MAX_EVENTS}")
    if max(start + duration for start, duration, *_ in rows) > MAX_END_TICK:
        raise MidiError(f"event end exceeds {MAX_END_TICK} clock ticks (10 minutes)")
    return rows


def load_midi(path: Path) -> list[tuple[int, int, int, int]]:
    if path.stat().st_size > 8 * 1024 * 1024:
        raise MidiError("MIDI exceeds 8 MiB input limit")
    return convert_bytes(path.read_bytes())


def write_csv(input_path: Path, output_path: Path) -> int:
    if input_path.resolve() == output_path.resolve():
        raise MidiError("output path must differ from input path")
    rows = load_midi(input_path)
    # 'x' prevents overwriting an existing destination; write in one pass.
    with output_path.open("x", newline="", encoding="ascii") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(CSV_HEADER)
        writer.writerows(rows)
    return len(rows)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="local Standard MIDI File, format 0 or 1, PPQN")
    parser.add_argument("output", type=Path, help="new CSV output path (existing files are preserved)")
    args = parser.parse_args(argv)
    try:
        count = write_csv(args.input, args.output)
    except (MidiError, OSError) as exc:
        print(f"midi_events: error: {exc}", file=sys.stderr)
        return 2
    print(f"wrote {count} events to {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
