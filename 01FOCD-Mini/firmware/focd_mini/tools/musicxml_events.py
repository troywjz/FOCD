"""Read local, uncompressed MusicXML piano scores on the 20 kHz clock.

Read only explicitly notated material. No DTD retrieval, network or repeat
inference. The player can select the top line of staff 1 before octave fitting.
"""
from __future__ import annotations

import bisect
import math
from dataclasses import dataclass
from fractions import Fraction
from pathlib import Path
import xml.etree.ElementTree as ET

from midi_events import CLOCK_HZ, MAX_EVENTS, MAX_END_TICK

EXTENSIONS = (".xml", ".musicxml")
PITCH = dict(C=0, D=2, E=4, F=5, G=7, A=9, B=11)
UNITS = {"whole": 4, "half": 2, "quarter": 1, "eighth": Fraction(1, 2),
         "16th": Fraction(1, 4), "32nd": Fraction(1, 8)}


@dataclass(frozen=True)
class PianoScore:
    events: list[tuple[int, int, int, int]]
    staff: list[int]
    measures: list[int]  # includes a final end boundary
    tempos: list[tuple[int, float]]
    ties: int
    pitches: int

    def top_line(self):
        # Ignore accompaniment during treble rests. Group by onset before
        # octave folding, otherwise a low chord member may take precedence.
        chosen = {}
        for staff, row in zip(self.staff, self.events):
            if staff == 1 and (row[0] not in chosen or row[2] > chosen[row[0]][2]):
                chosen[row[0]] = row
        ordered = sorted(chosen.values())
        if not ordered:
            raise ValueError("no pitched notes on staff 1")
        out = []
        for i, (t, duration, pitch, velocity) in enumerate(ordered):
            if i+1 < len(ordered):
                duration = min(duration, ordered[i+1][0]-t)
            out.append((t, duration, pitch, velocity))
        return out


def _text(node, key, default=None):
    value = node.findtext(key, default)
    if value is None or not value.strip():
        raise ValueError(f"missing {key} in {node.tag}")
    return value.strip()


def _tempo(elem):
    s = elem if elem.tag == "sound" else elem.find("sound")
    met = elem.find("direction-type/metronome")
    if s is not None and s.get("tempo"):
        value = Fraction(s.attrib["tempo"])
    elif met is not None:
        unit = UNITS.get(_text(met,"beat-unit"))
        if not unit or len(met.findall("beat-unit-dot")) > 1:
            raise ValueError("unsupported MusicXML beat unit")
        value = Fraction(_text(met,"per-minute")) * unit
        if met.find("beat-unit-dot") is not None:
            value *= Fraction(3, 2)
    else:
        return None
    if not 1 <= value <= 1000:
        raise ValueError("tempo outside supported range")
    return value


def _read(path):
    data = Path(path).read_bytes()
    if not data or len(data) > 8*1024*1024 or b"\0" in data or b"<!ENTITY" in data.upper():
        raise ValueError("expected a bounded UTF-8 MusicXML document without entities")
    root = ET.fromstring(data.decode("utf-8-sig"))
    for elem in root.iter():
        elem.tag = elem.tag.rsplit("}",1)[-1]
    parts = root.findall("part")
    if root.tag != "score-partwise" or len(parts) != 1:
        raise ValueError("select one piano part and export uncompressed score-partwise MusicXML")
    for tag in ("repeat","ending","measure-repeat","multiple-rest","transpose","octave-shift",
                "grace","unpitched","cue"):
        if root.find(".//"+tag) is not None:
            raise ValueError(f"expand or resolve {tag} before export")
    if any(set(s.attrib) & {"dacapo","dalsegno","tocoda","fine"} for s in root.iter("sound")):
        raise ValueError("export the performed order with jumps expanded")

    tempo, measures = {}, [Fraction(0)]
    pending, notes = {}, []
    divisions = pitches = ties = 0
    for number, measure in enumerate(parts[0].findall("measure"), 1):
        begin = cursor = stop = measures[-1]
        anchor = None
        for e in measure:
            if e.tag == "attributes":
                if e.find("divisions") is not None:
                    divisions = int(_text(e, "divisions"))
                    if not 1 <= divisions <= 100000:
                        raise ValueError("invalid divisions")
                continue
            if e.tag in ("direction","sound"):
                value = _tempo(e)
                if value:
                    t = cursor + Fraction(int(_text(e, "offset", "0")), divisions)
                    if t < begin or tempo.get(t,value) != value:
                        raise ValueError("invalid or conflicting tempo")
                    tempo[t] = value
                continue
            if e.tag not in ("backup","forward","note"):
                continue
            duration = Fraction(int(_text(e, "duration")), divisions)
            if duration <= 0:
                raise ValueError("nonpositive duration")
            if e.tag != "note":
                cursor += -duration if e.tag == "backup" else duration
                if cursor < begin:
                    raise ValueError(f"backup outside measure {number}")
                stop = max(stop,cursor)
                anchor = None
                continue
            staff = int(_text(e, "staff", "1"))
            voice = _text(e,"voice","1")
            if e.find("chord") is not None:
                if not anchor or anchor[1] != voice or duration > anchor[2]:
                    raise ValueError(f"invalid chord in measure {number}")
                start = anchor[0]
            else:
                start = cursor
                anchor = (start, voice, duration)
                cursor += duration
            end = start + duration
            stop = max(stop,end)
            if e.find("rest") is not None:
                anchor = None
                continue
            p = e.find("pitch")
            if p is None or _text(p,"step") not in PITCH:
                raise ValueError("missing pitch")
            alter = Fraction(_text(p,"alter","0"))
            midi = 12*(int(_text(p,"octave"))+1) + PITCH[_text(p,"step")] + int(alter)
            if alter.denominator != 1 or not 0 <= midi <= 127:
                raise ValueError("only 12-tone pitches in the MIDI range are supported")
            pitches += 1
            if pitches > 2*MAX_EVENTS:
                raise ValueError("MusicXML exceeds note limit")
            key = (staff, voice, midi)
            types = {t.get("type") for t in e.findall("tie")}
            if not types <= {"start","stop"}:
                raise ValueError("unsupported tie type")
            if "stop" in types:
                if key not in pending or notes[pending[key]][1] != start:
                    raise ValueError(f"broken tie in measure {number}")
                idx = pending.pop(key)
                notes[idx][1] = end
                ties += 1
            else:
                if key in pending:
                    raise ValueError(f"unresolved tie in measure {number}")
                idx = len(notes)
                notes.append([start, end, midi, staff])
            if "start" in types:
                pending[key] = idx
        if stop <= begin:
            raise ValueError(f"empty measure {number} without explicit time")
        measures.append(stop)
    if pending or not notes or len(notes)>MAX_EVENTS or 0 not in tempo:
        raise ValueError("score requires resolved ties, notes and an explicit initial tempo")
    times = sorted(tempo)
    seconds = [Fraction(0)]
    for a,b in zip(times,times[1:]):
        seconds.append(seconds[-1]+(b-a)*60/tempo[a])

    def ticks(t):
        k = bisect.bisect_right(times,t)-1
        return round((seconds[k]+(t-times[k])*60/tempo[times[k]])*CLOCK_HZ)

    if ticks(measures[-1]) > MAX_END_TICK:
        raise ValueError("score exceeds 10 minutes")
    events, staves = [], []
    for start, end, pitch, staff in sorted(notes,key=lambda x:(x[0],x[3],-x[2])):
        hz = math.floor(440000*2**((pitch-69)/12)+0.5)
        t = ticks(start)
        if ticks(end)-t < 2 or hz >= CLOCK_HZ*500:
            raise ValueError("pitch or duration outside event format")
        events.append((t,ticks(end)-t,hz,96))
        staves.append(staff)
    return PianoScore(events, staves, [ticks(t) for t in measures],
                      [(ticks(t),float(tempo[t])) for t in times],ties,pitches)


def read_piano(path):
    if Path(path).stat().st_size > 8*1024*1024:
        raise ValueError("MusicXML exceeds 8 MiB")
    try:
        return _read(path)
    except (ET.ParseError, ZeroDivisionError, OverflowError) as exc:
        raise ValueError("malformed MusicXML or missing divisions") from exc
