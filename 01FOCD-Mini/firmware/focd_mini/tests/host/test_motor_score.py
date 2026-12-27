"""Offline tests for the motor score compiler and binary decoder."""
import importlib.util
import json
import struct
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "tools"
sys.path.insert(0, str(TOOLS))
SPEC = importlib.util.spec_from_file_location("motor_score", TOOLS / "motor_score.py")
score = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = score
SPEC.loader.exec_module(score)


class MotorScoreTests(unittest.TestCase):
    def test_long_phrase_keeps_absolute_clock_and_total_ticks(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"long.csv"
            rows = [(i*2000,1500,440000,90) for i in range(133)]
            rows += [(620000, 20001, 523251, 72), (1300000, 73003, 659255, 81)]
            path.write_text(",".join(score.CSV_HEADER)+"\n"+
                            "".join(",".join(map(str,row))+"\n" for row in rows))
            original = path.read_bytes()
            chunks, notes = score.split_score(path)
            # Part two begins at 256000, so tick 620000 is still inside it.
            self.assertEqual([len(r) for _, r in chunks], [128, 7, 4])
            rebuilt = [(origin+t,d,f,v) for origin,part in chunks for t,d,f,v in part]
            self.assertEqual(rebuilt[:133], rows[:133])
            for t,d,f,v in rows[133:]:
                children = [(x,y) for x,y,p,_ in rebuilt if p==f]
                self.assertEqual((children[0][0],sum(n for _,n in children)), (t,d))
                self.assertEqual(children[-1][0]+children[-1][1], t+d)
            dest = Path(directory)/"pieces"
            score.export_parts(dest, chunks, notes)
            index = json.loads((dest/"parts.json").read_text(encoding="utf-8"))
            for entry, (origin,part) in zip(index["parts"],chunks):
                csv = dest/entry["file"]
                self.assertEqual(origin,entry["start_tick"])
                self.assertEqual(score.decode_score(csv.with_suffix(".bin").read_bytes()),part)
                self.assertEqual(score.compile_score(csv)[1],part)
            with self.assertRaises(FileExistsError):
                score.export_parts(dest,chunks,notes)
            self.assertEqual(path.read_bytes(),original)

    def test_short_event_requires_explicit_omission(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/"short.csv"
            path.write_text(",".join(score.CSV_HEADER)+"\n0,300,320000,60\n400,2000,640000,70\n")
            with self.assertRaises(score.ScoreError):
                score.split_score(path)
            pieces, notes = score.split_score(path, omit_short=True)
            self.assertEqual(pieces,[(0,[(400,2000,640000,70)])])
            self.assertIn("略去 1",notes[0])

    def test_invalid_frequency_is_not_folded_forever(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "invalid.csv"
            path.write_text("start_tick,duration_ticks,freq_mhz,velocity\n0,1200,0,90\n")
            with self.assertRaises(score.ScoreError):
                score.compile_score(path, octave_fit=True)

    def test_overlap_chain_keeps_next_free_attack(self):
        rows = [(0, 1200, 400000, 100), (0, 4800, 300000, 80), (1200, 1800, 500000, 80)]
        self.assertEqual(score._keep_melody(rows), ([rows[0], rows[-1]], 1))

    def test_recital_csv_compile_and_round_trip(self):
        source = Path(__file__).with_name("recital.csv")
        binary, rows, notes = score.compile_score(source)
        self.assertEqual(score.decode_score(binary), rows)
        self.assertEqual(len(binary), 16 + 16 * len(rows))
        self.assertIn("预检通过", notes[-1])

    def test_exact_limits_and_one_tick_over_limits(self):
        valid = [(0, 1200, 250000, 1), (598800, 1200, 1000000, 127)]
        encoded = self.encode(valid)
        self.assertEqual(score.decode_score(encoded), valid)
        for bad in [
            [(0, 1199, 250000, 1)], [(0, 20001, 250000, 1)],
            [(0, 1200, 249999, 1)], [(0, 1200, 1000001, 1)],
            [(0, 1200, 250000, 0)], [(0, 1200, 250000, 128)],
            [(0, 1200, 250000, 1), (1199, 1200, 250000, 1)],
            [(0, 1200, 250000, 1), (599000, 1200, 250000, 1)],
        ]:
            with self.subTest(rows=bad), self.assertRaises(score.ScoreError):
                self.encode(bad)

    def test_count_limit_and_header_validation(self):
        with self.assertRaises(score.ScoreError):
            self.encode([])
        with self.assertRaises(score.ScoreError):
            self.encode([(i * 1200, 1200, 440000, 1) for i in range(129)])
        valid = self.encode([(0, 1200, 440000, 1)])
        for malformed in [valid[:15], b"BAD!" + valid[4:], valid + b"x"]:
            with self.subTest(data=malformed[:8]), self.assertRaises(score.ScoreError):
                score.decode_score(malformed)

    def test_crc_and_declared_end_are_checked(self):
        valid = bytearray(self.encode([(0, 1200, 440000, 1)]))
        valid[-1] ^= 1
        with self.assertRaisesRegex(score.ScoreError, "CRC32"):
            score.decode_score(bytes(valid))
        valid = self.encode([(0, 1200, 440000, 1)])
        wrong_end = struct.pack("<I", 1201) + valid[12:]
        with self.assertRaisesRegex(score.ScoreError, "last_end_tick"):
            score.decode_score(valid[:8] + wrong_end)

    def test_melody_and_octave_fit_are_explicit_and_reported(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / "poly.csv"
            source.write_text(
                "start_tick,duration_ticks,freq_mhz,velocity\n"
                "0,2000,100000,50\n0,1200,2000000,90\n2000,1200,440000,80\n",
                encoding="ascii")
            with self.assertRaises(score.ScoreError):
                score.compile_score(source)
            _binary, rows, notes = score.compile_score(source, melody=True, octave_fit=True)
            self.assertEqual(rows, [(0, 1200, 1000000, 90), (2000, 1200, 440000, 80)])
            self.assertIn("筛除 1", notes[0])
            self.assertIn("移动 1", notes[1])

    def test_write_csv_uses_validated_rows_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "score.csv"
            rows = [(0, 1200, 440000, 1)]
            score.write_csv(target, rows)
            self.assertIn("440000", target.read_text(encoding="ascii"))
            with self.assertRaises(FileExistsError):
                score.write_csv(target, rows)

    @staticmethod
    def encode(rows):
        end = score._validate(rows)
        records = b"".join(score.RECORD.pack(*row) for row in rows)
        import zlib
        return score.HEADER.pack(score.MAGIC, len(rows), end, zlib.crc32(records)) + records


if __name__ == "__main__":
    unittest.main()
