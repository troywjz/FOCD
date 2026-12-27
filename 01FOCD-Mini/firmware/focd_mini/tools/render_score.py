"""Offline whole-score audition using the native pulse planner and RL model.

The WAV follows the original timeline. Hardware still arms one section at a time.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import wave

from check_recording import check, read_wav
from motor_score import compile_score, decode_score, export_parts, split_score
from midi_events import CLOCK_HZ, CSV_HEADER
from musicxml_events import EXTENSIONS, read_piano

HERE = Path(__file__).resolve().parent
RATE = 44100


def frames(ticks):
    return (ticks * RATE + CLOCK_HZ//2)//CLOCK_HZ


def render(source, dest, exe, axis=1, level=1, *, melody=False, octave_fit=False, omit_short=False):
    pieces, changes = split_score(source, melody=melody, octave_fit=octave_fit, omit_short=omit_short)
    piano = read_piano(source) if source.suffix.lower() in EXTENSIONS else None
    total = max(start + part[-1][0]+part[-1][1] for start,part in pieces)
    if piano:
        total = max(total, piano.measures[-1])
    if not exe.is_file():
        raise ValueError("song_trace executable missing")
    dest.mkdir(parents=True, exist_ok=False)
    export_parts(dest/"parts", pieces, changes)
    if piano:
        for name, data in (("piano",piano.events), ("upper",piano.top_line())):
            with (dest/(name+".csv")).open("x", encoding="ascii", newline="") as f:
                w = csv.writer(f)
                w.writerow(CSV_HEADER)
                w.writerows(data)
    timeline = [(origin+t,d,f,v) for origin,part in pieces for t,d,f,v in part]
    with (dest/"motor_line.csv").open("x",encoding="ascii",newline="") as f:
        w = csv.writer(f)
        w.writerow(CSV_HEADER)
        w.writerows(timeline)
    checks = []
    written = 0
    with tempfile.TemporaryDirectory(prefix="focd_music_") as tmp, \
            wave.open(str(dest/"simulation.wav"),"wb") as out:
        out.setparams((1,2,RATE,0,"NONE","not compressed"))
        for i, (start, part) in enumerate(pieces,1):
            stem = f"part_{i:03}"
            binary = dest/"parts"/(stem+".bin")
            if decode_score(binary.read_bytes()) != part or compile_score(binary.with_suffix(".csv"))[1] != part:
                raise ValueError(f"{stem} did not round-trip")
            # Keep the native process's input file name ASCII on Windows.
            temp = Path(tmp)
            (temp/"score.bin").write_bytes(binary.read_bytes())
            proc = subprocess.run([sys.executable,"-B",HERE/"simulate_motor.py","score.bin",
                "--exe",exe.resolve(),"--axis",str(axis),"--level",str(level),
                "--json","stats.json","--wav","sample.wav"],cwd=temp,timeout=90,
                stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
            if proc.returncode:
                raise ValueError(f"{stem} simulation stopped: {proc.stdout[-200:]!r}")
            stats = json.loads((temp/"stats.json").read_text(encoding="utf-8"))
            rate, signal = read_wav(temp/"sample.wav")
            rec = check(rate,signal,[r[:3] for r in part],200)
            if rate != RATE or stats["note_count"] != len(part) or stats["result"] != "PASS":
                raise ValueError(f"{stem} failed the electrical model")
            stop = start+part[-1][0]+part[-1][1]
            gap = frames(start) - written
            if gap < 0:
                raise ValueError("overlapping sections")
            if gap:
                out.writeframesraw(bytes(gap*2))
            n = frames(stop)-frames(start)
            with wave.open(str(temp/"sample.wav"),"rb") as wav:
                wav.setpos(RATE//5)
                data = wav.readframes(n)
            if len(data) != 2*n:
                raise ValueError("short simulated recording")
            out.writeframesraw(data)
            written = frames(stop)
            r = dict(part=i,start_tick=start,end_tick=stop,events=len(part),
                     windows=stats["window_count"],pulses=stats["pulse_count"],
                     peak_ma=stats["peak_phase_current_ma"],
                     pitches_ok=sum(t["pass"] for t in rec["notes"]),
                     mismatches=[t for t in rec["notes"] if not t["pass"]])
            checks.append(r)
            print(f"{stem}: {r['pitches_ok']}/{len(part)} simulated pitches, {r['windows']} windows",flush=True)
        if written < frames(total):
            out.writeframesraw(bytes((frames(total)-written)*2))
    report = dict(simulation_only=True, hz=CLOCK_HZ, timeline_ticks=total,
                  axis=axis,level=level,conversions=changes,parts=checks)
    if piano:
        report["source"] = dict(measures=len(piano.measures)-1, attacks=len(piano.events),
                                pitched_notes=piano.pitches, ties=piano.ties, tempi=piano.tempos)
    (dest/"verification.json").write_text(json.dumps(report,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")
    return all(not p["mismatches"] for p in checks)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path)
    p.add_argument("output",type=Path,help="new private output folder")
    p.add_argument("--exe",type=Path,default=HERE/"song_trace.exe")
    p.add_argument("--axis",type=int,choices=(1,2,4),default=1)
    p.add_argument("--level",type=int,choices=(1,2),default=1)
    for flag in ("melody","octave-fit","omit-short"):
        p.add_argument("--"+flag,action="store_true")
    a = p.parse_args()
    try:
        return 0 if render(a.source,a.output,a.exe,a.axis,a.level,melody=a.melody,
                           octave_fit=a.octave_fit,omit_short=a.omit_short) else 1
    except (OSError,ValueError,subprocess.SubprocessError,wave.Error) as e:
        print(f"render_score: {e}",file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
