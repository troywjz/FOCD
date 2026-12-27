"""Synthetic MusicXML fixtures. No user files or external DTD are required."""
import sys
import tempfile
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"tools"))
from musicxml_events import read_piano
from motor_score import split_score, compile_score, ScoreError


def note(step="A", octv=4, staff=1, dur=4, chord=False, tie=""):
    t = f'<tie type="{tie}"/>' if tie else ""
    return (f'<note>{"<chord/>" if chord else ""}<pitch><step>{step}</step><octave>{octv}</octave>'
            f'</pitch><duration>{dur}</duration>{t}<staff>{staff}</staff></note>')


class Piano(unittest.TestCase):
    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.path = Path(d.name)/"piano.musicxml"

    def score(self, measures):
        body = "</measure><measure>".join(measures)
        self.path.write_text('<?xml version="1.0" encoding="UTF-8"?>'
            '<!DOCTYPE score-partwise PUBLIC "synthetic" "file:///missing.dtd">'
            '<score-partwise><part id="P1"><measure><attributes><divisions>4</divisions></attributes>'
            '<direction><sound tempo="90"/></direction>'+body+'</measure></part></score-partwise>',encoding="utf8")
        return self.path

    def test_treble_and_accompaniment_use_the_same_clock(self):
        path = self.score([note()+note("C",5,chord=True)+'<backup><duration>4</duration></backup>'+
                           note("A",2,2),'<note><rest/><duration>4</duration></note>',note()])
        p = read_piano(path)
        self.assertEqual(p.measures, [0,13333,26667,40000])
        self.assertEqual([r[0] for r in p.events],[0,0,0,26667])
        self.assertEqual([r[2] for r in p.top_line()],[523251,440000])
        with self.assertRaises(ScoreError):
            compile_score(path)
        self.assertEqual(compile_score(path,melody=True)[1],p.top_line())

    def test_tempo_inside_tie_and_rounding(self):
        path = self.score([note(tie="start"),'<direction><sound tempo="120"/></direction>'+note(tie="stop")])
        p = read_piano(path)
        self.assertEqual((p.ties,p.events),(1,[(0,23333,440000,96)]))
        parts,_ = split_score(path,melody=True)
        self.assertEqual(sum(d for _,d,_,_ in parts[0][1]),23333)
        self.assertEqual(len(parts[0][1]),2)

    def test_eight_bar_partition_with_cross_boundary_tie(self):
        path = self.score([note()]*7+[note(tie="start"),note(tie="stop"),note("B",5)])
        pieces,_=split_score(path,melody=True,octave_fit=True)
        self.assertEqual(len(pieces),2)
        self.assertEqual(pieces[1][0],120000)
        self.assertEqual(pieces[1][1][0][0],0)
        self.assertTrue(all(250000<=f<=1000000 for _,rows in pieces for _,_,f,_ in rows))

    def test_unsupported_constructs_fail_closed(self):
        for bad in (note(tie="start"),note(tie="stop"),note(chord=True),
                    '<backup><duration>1</duration></backup>'+note(),
                    '<barline><repeat direction="backward"/></barline>'+note(),
                    '<attributes><divisions>0</divisions></attributes>'+note()):
            with self.subTest(bad=bad),self.assertRaises(ValueError):
                read_piano(self.score([bad]))
        self.path.write_text('<!DOCTYPE x [<!ENTITY n "x">]><x/>')
        with self.assertRaises(ValueError):
            read_piano(self.path)


if __name__ == "__main__":
    unittest.main()
