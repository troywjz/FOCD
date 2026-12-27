"""Synthetic PCM tone checks for the offline recording acceptance CLI."""
import csv
import math
from pathlib import Path
import random
import re
import struct
import subprocess
import sys
import tempfile
import unittest
import wave

TOOLS = Path(__file__).resolve().parents[2] / "tools"


def write_wav(path, parts, rate=16000):
    # parts: (seconds, frequency or None, amplitude)
    frames = []
    for seconds, frequency, amplitude in parts:
        count = round(seconds * rate)
        frames.extend(0 if frequency is None else round(32767 * amplitude *
                      math.sin(2 * math.pi * frequency * i / rate)) for i in range(count))
    with wave.open(str(path), "wb") as out:
        out.setnchannels(1); out.setsampwidth(2); out.setframerate(rate)
        out.writeframes(struct.pack("<" + "h" * len(frames), *frames))


def write_events(path, rows):
    with path.open("w", newline="", encoding="ascii") as out:
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(("start_tick", "duration_ticks", "freq_mhz", "velocity"))
        writer.writerows(rows)


def recital_parts(rows):
    parts = [(0.1, None, 0)]
    tick = 0
    for start, duration, frequency, _velocity in rows:
        if start > tick:
            parts.append(((start - tick) / 20000, None, 0))
        parts.append((duration / 20000, frequency / 1000, .4))
        tick = start + duration
    parts.append((.03, None, 0))
    return parts


class RecordingTests(unittest.TestCase):
    def run_check(self, wav, events, offset="200", expected=0):
        result = subprocess.run([sys.executable, "-B", TOOLS / "check_recording.py",
                                 wav, events, "--offset-ms", offset],
                                text=True, capture_output=True, timeout=30)
        self.assertEqual(result.returncode, expected, result.stderr or result.stdout)
        return result

    def run_auto(self, wav, events, expected=0):
        result = subprocess.run([sys.executable, "-B", TOOLS / "check_recording.py",
                                 wav, events, "--auto-offset"],
                                text=True, capture_output=True, timeout=30)
        self.assertEqual(result.returncode, expected, result.stderr or result.stdout)
        return result

    def test_two_sequential_frequencies_and_leading_silence(self):
        with tempfile.TemporaryDirectory() as d:
            wav, events = Path(d) / "tones.wav", Path(d) / "events.csv"
            write_events(events, [(0, 6000, 440000, 80), (6000, 6000, 660000, 80)])
            write_wav(wav, [(0.2, None, 0), (0.3, 440, .4), (0.3, 660, .4)])
            output = self.run_check(wav, events)
            self.assertIn('"pass": true', output.stdout)
            self.assertEqual(output.stdout.count('"pass": true'), 3)

    def test_wrong_octave_and_noise_background_fail(self):
        with tempfile.TemporaryDirectory() as d:
            wav, events = Path(d) / "tones.wav", Path(d) / "events.csv"
            write_events(events, [(0, 6000, 440000, 80), (6000, 6000, 660000, 80)])
            write_wav(wav, [(0.2, None, 0), (0.3, 880, .4), (0.3, 660, .4)])
            self.run_check(wav, events, expected=1)
            # Loud prelude invalidates the reserved recording-before-silence segment.
            write_wav(wav, [(0.2, 300, .4), (0.3, 440, .4), (0.3, 660, .4)])
            self.run_check(wav, events, expected=1)

    def test_white_noise_and_continuous_single_tone_fail(self):
        with tempfile.TemporaryDirectory() as d:
            wav, events = Path(d) / "bad.wav", Path(d) / "events.csv"
            rows = [(0, 3000, 523251, 80), (3500, 3000, 659255, 80),
                    (7000, 3000, 783991, 80)]
            write_events(events, rows)
            rng = random.Random(7)
            samples = [0] * 1600 + [rng.randint(-12000, 12000) for _ in range(8000)]
            with wave.open(str(wav), "wb") as out:
                out.setnchannels(1); out.setsampwidth(2); out.setframerate(16000)
                out.writeframes(struct.pack("<" + "h" * len(samples), *samples))
            self.run_check(wav, events, offset="100", expected=1)
            write_wav(wav, [(0.1, None, 0), (0.5, 523.251, .4)])
            self.run_check(wav, events, offset="100", expected=1)
            write_wav(wav, [(0.1, None, 0), (0.5, None, 0)])
            self.run_check(wav, events, offset="100", expected=1)

    def test_recital_csv_matches_c_and_six_note_recording_passes(self):
        host = Path(__file__).resolve().parent
        source = host.parents[1] / "Core" / "Src" / "mini_recital.c"
        c_rows = [(int(a), int(b), int(c), int(d)) for a, b, c, d in
                  re.findall(r"\{\s*(\d+),\s*(\d+),\s*(\d+),\s*(\d+)\s*\}",
                             source.read_text(encoding="utf-8"))]
        recital_csv = host / "recital.csv"
        with recital_csv.open(encoding="ascii", newline="") as stream:
            csv_rows = [(int(a), int(b), int(c), int(d)) for a, b, c, d in list(csv.reader(stream))[1:]]
        self.assertEqual(csv_rows, c_rows)
        with tempfile.TemporaryDirectory() as d:
            wav = Path(d) / "recital.wav"
            write_wav(wav, recital_parts(csv_rows))
            self.run_check(wav, recital_csv, offset="100")

    def test_short_notes_and_truncated_wav(self):
        with tempfile.TemporaryDirectory() as d:
            wav, events = Path(d) / "short.wav", Path(d) / "events.csv"
            write_events(events, [(0, 1700, 523251, 80)])
            write_wav(wav, [(0.085, None, 0), (0.085, 523.251, .4)])
            self.run_check(wav, events, offset="85")
            write_wav(wav, [(0.1, None, 0), (0.2, 440, .4)], rate=8000)
            write_events(events, [(0, 4000, 440000, 80)])
            self.run_check(wav, events, offset="100")
            raw = wav.read_bytes()
            wav.write_bytes(raw[:-100])
            self.run_check(wav, events, offset="100", expected=2)

    def test_auto_offset_six_notes_nonzero_csv_start_and_jitter(self):
        with tempfile.TemporaryDirectory() as d:
            wav, events = Path(d) / "six.wav", Path(d) / "events.csv"
            rows = [(200, 700, 262000, 80), (1050, 650, 330000, 80),
                    (1850, 800, 392000, 80), (2800, 600, 440000, 80),
                    (3600, 700, 494000, 80), (4450, 900, 523000, 80)]
            write_events(events, rows)
            parts = [(0.41, None, 0)]
            cursor = 0
            for start, duration, frequency, _ in rows:
                if start > cursor:
                    parts.append(((start-cursor)/20000, None, 0))
                parts.append(((duration+35)/20000, frequency/1000, .4))
                cursor = start + duration
            write_wav(wav, parts)
            result = self.run_auto(wav, events)
            self.assertIn('"offset_estimate"', result.stdout)
            self.assertIn('"pass": true', result.stdout)

    def test_auto_offset_rejects_single_pitch_impersonation_and_noise(self):
        with tempfile.TemporaryDirectory() as d:
            wav, events = Path(d) / "bad.wav", Path(d) / "events.csv"
            rows = [(i*700, 600, f, 80) for i, f in enumerate((262000, 330000, 392000, 440000, 494000, 523000))]
            write_events(events, rows)
            write_wav(wav, [(0.3, None, 0), (1.1, 262, .4)])
            self.run_auto(wav, events, expected=2)
            overtone_parts = [(0.3, None, 0)]
            overtone_parts.extend((.035, frequency*2, .4) for frequency in (262, 330, 392, 440, 494, 523))
            write_wav(wav, overtone_parts)
            self.run_auto(wav, events, expected=2)
            rng = random.Random(91)
            values = [0]*4800 + [rng.randint(-15000,15000) for _ in range(16000)]
            with wave.open(str(wav), "wb") as out:
                out.setnchannels(1); out.setsampwidth(2); out.setframerate(16000)
                out.writeframes(struct.pack("<"+"h"*len(values), *values))
            self.run_auto(wav, events, expected=2)


if __name__ == "__main__":
    unittest.main(verbosity=2)
