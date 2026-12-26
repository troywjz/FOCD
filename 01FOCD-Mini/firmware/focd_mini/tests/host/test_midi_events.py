"""Small synthetic SMF fixtures for the standard-library MIDI converter."""

import csv
import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[2] / "tools" / "midi_events.py"
SPEC = importlib.util.spec_from_file_location("midi_events", SCRIPT)
midi = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = midi
SPEC.loader.exec_module(midi)


def vlq(value):
    encoded = [value & 0x7F]
    value >>= 7
    while value:
        encoded.insert(0, 0x80 | (value & 0x7F))
        value >>= 7
    return bytes(encoded)


def track(events):
    body = b"".join(vlq(delta) + payload for delta, payload in events)
    if not body.endswith(b"\xff\x2f\x00"):
        body += b"\x00\xff\x2f\x00"
    return b"MTrk" + len(body).to_bytes(4, "big") + body


def smf(*tracks, fmt=None, ppqn=480):
    fmt = (0 if len(tracks) == 1 else 1) if fmt is None else fmt
    return (b"MThd" + (6).to_bytes(4, "big") + fmt.to_bytes(2, "big")
            + len(tracks).to_bytes(2, "big") + ppqn.to_bytes(2, "big") + b"".join(tracks))


def tempo(us_per_quarter):
    return b"\xff\x51\x03" + us_per_quarter.to_bytes(3, "big")


class MidiEventsTests(unittest.TestCase):
    def test_running_status_and_velocity_zero_note_off(self):
        # A4 begins at 0, ends at quarter note 480 (0.5 s => 10000 clock ticks).
        t = track([(0, b"\x90\x45\x64"), (480, b"\x45\x00")])
        rows = midi.convert_bytes(smf(t))
        self.assertEqual(rows, [(0, 10000, 440000, 100)])

    def test_global_tempo_change_uses_absolute_timeline_rounding(self):
        note_track = track([(0, b"\x90\x3c\x40"), (480, b"\x80\x3c\x00"),
                            (0, b"\x90\x3e\x40"), (480, b"\x80\x3e\x00")])
        # At tick 480 the quarter-note duration halves, from 500 to 250 ms.
        tempo_track = track([(0, tempo(500_000)), (480, tempo(250_000))])
        rows = midi.convert_bytes(smf(note_track, tempo_track))
        self.assertEqual(rows, [(0, 10000, 261626, 64), (10000, 5000, 293665, 64)])

    def test_pairing_is_separate_by_track_and_channel_and_keeps_overlap(self):
        first = track([(0, b"\x90\x3c\x30"), (0, b"\x91\x3c\x50"),
                       (240, b"\x80\x3c\x00"), (240, b"\x81\x3c\x00")])
        second = track([(0, b"\x90\x40\x7f"), (480, b"\x80\x40\x00")])
        rows = midi.convert_bytes(smf(first, second))
        self.assertEqual(rows, [(0, 5000, 261626, 48), (0, 10000, 261626, 80),
                                (0, 10000, 329628, 127)])

    def test_meta_and_sysex_cancel_running_status(self):
        for interrupt in [tempo(500000), b"\xf0\x01\xf7"]:
            t = track([(0, b"\x90\x45\x40"), (12, interrupt), (240, b"\x45\x00")])
            with self.assertRaisesRegex(midi.MidiError, "running status"):
                midi.convert_bytes(smf(t))

    def test_sustain_extends_note_until_pedal_release(self):
        t = track([(0, b"\xb0\x40\x7f"), (0, b"\x90\x45\x41"),
                   (240, b"\x80\x45\x00"), (240, b"\xb0\x40\x00")])
        self.assertEqual(midi.convert_bytes(smf(t)), [(0, 10000, 440000, 65)])

    def test_drum_channel_is_skipped(self):
        t = track([(0, b"\x99\x24\x7f"), (0, b"\x90\x45\x40"),
                   (240, b"\x89\x24\x00"), (0, b"\x80\x45\x00")])
        self.assertEqual(midi.convert_bytes(smf(t)), [(0, 5000, 440000, 64)])

    def test_rejects_unpaired_and_unsupported_inputs(self):
        with self.assertRaisesRegex(midi.MidiError, "unmatched note-off"):
            midi.convert_bytes(smf(track([(0, b"\x80\x3c\x00")])))
        with self.assertRaisesRegex(midi.MidiError, "unpaired note-on"):
            midi.convert_bytes(smf(track([(0, b"\x90\x3c\x40")])))
        with self.assertRaisesRegex(midi.MidiError, "format 0 and 1"):
            midi.convert_bytes(smf(track([(0, b"\x90\x3c\x40")]), fmt=2))
        with self.assertRaisesRegex(midi.MidiError, "PPQN"):
            midi.convert_bytes(smf(track([(0, b"\x90\x3c\x40")]), ppqn=0xE728))

    def test_rejects_short_notes_and_too_long_output(self):
        fast = track([(0, tempo(10_000)), (0, b"\x90\x3c\x40"),
                      (1, b"\x80\x3c\x00")])
        with self.assertRaisesRegex(midi.MidiError, "fewer than two"):
            midi.convert_bytes(smf(fast))
        long_track = track([(0, b"\x90\x3c\x40"), (480 * 1201, b"\x80\x3c\x00")])
        with self.assertRaisesRegex(midi.MidiError, "exceeds 12000000"):
            midi.convert_bytes(smf(long_track))

    def test_cli_writer_emits_header_and_refuses_overwrite_or_input_alias(self):
        source_bytes = smf(track([(0, b"\x90\x45\x40"), (240, b"\x80\x45\x00")]))
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "local.mid"
            target = Path(directory) / "events.csv"
            source.write_bytes(source_bytes)
            self.assertEqual(midi.write_csv(source, target), 1)
            with target.open(newline="", encoding="ascii") as stream:
                self.assertEqual(list(csv.reader(stream)),
                                 [["start_tick", "duration_ticks", "freq_mhz", "velocity"],
                                  ["0", "5000", "440000", "64"]])
            with self.assertRaises(FileExistsError):
                midi.write_csv(source, target)
            with self.assertRaisesRegex(midi.MidiError, "differ from input"):
                midi.write_csv(source, source)
            self.assertEqual(source.read_bytes(), source_bytes)


if __name__ == "__main__":
    unittest.main()
