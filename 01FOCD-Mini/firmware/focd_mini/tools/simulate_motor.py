#!/usr/bin/env python3
"""Offline zero-speed RL simulation of firmware-generated stator pulses.

WAV output is a quiet, synthetic equivalent-current comparison signal. It is
not a recording of a motor and this program never opens an audio device.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import struct
import subprocess
import sys
import wave
from pathlib import Path

V_BUS = 7.58
R_PHASE = 2.5
L_PHASE = 280e-6
ADC_ZERO = 2048
ADC_BITS = 12
VDDA = 3.25
GAIN_V_A = 0.300
PULSE_S = 2.5e-6


def quantize(current: float) -> int:
    return round(ADC_ZERO + current * GAIN_V_A * ((1 << ADC_BITS) - 1) / VDDA)


def decay(currents: list[float], seconds: float) -> list[float]:
    factor = math.exp(-R_PHASE * seconds / L_PHASE)
    return [x * factor for x in currents]


def measure(r: dict, axis: int, mask: int, before: list[int], after: list[int]) -> bool:
    if mask not in (axis, 7 ^ axis) or r["positive"] + r["negative"] >= 160:
        return False
    if any(abs(value-ADC_ZERO) > 40 for value in (*before, *after)) or any(
            abs(sum(sample) - 3*ADC_ZERO) > 30 for sample in (before, after)):
        return False
    a = {1: 0, 2: 1, 4: 2}[axis]
    sign = int(mask != axis)
    d = [y - x for x, y in zip(before, after)]
    r["peak_delta"] = max(r["peak_delta"], *(abs(x) for x in d))
    p = 3 * d[a] - sum(d)
    r["axis_sum"][sign] += -p if sign else p
    r["side_sum"][sign] += d[(a + 1) % 3] - d[(a + 2) % 3]
    if sign:
        r["negative"] += 1
    else:
        r["positive"] += 1
    if r["negative"] > r["positive"] or r["positive"] - r["negative"] > 2:
        return False
    r["pairs"] = r["negative"]
    return True


def response_ok(r: dict) -> bool:
    if r["positive"] < 3 or r["positive"] != r["negative"] or r["positive"] > 80:
        return False
    for p, q in zip(r["axis_sum"], r["side_sum"]):
        if p < 12 * r["positive"] or 4 * q >= p or 4 * q <= -p:
            return False
    return True


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("score", type=Path)
    ap.add_argument("--exe", type=Path, required=True, help="locally built song_trace.exe")
    ap.add_argument("--axis", type=int, choices=(1, 2, 4), default=1)
    ap.add_argument("--level", type=int, choices=(1, 2), default=1)
    ap.add_argument("--json", type=Path, help="write machine-readable report")
    ap.add_argument("--wav", type=Path, help="optionally write synthetic comparison WAV")
    args = ap.parse_args()
    try:
        proc = subprocess.run([str(args.exe), str(args.score), str(args.axis), str(args.level)],
                              check=True, capture_output=True, text=True)
        rows = list(csv.DictReader(proc.stdout.splitlines()))
        if not rows:
            raise ValueError("firmware trace contains no pulses")
        events = [(int(x["time_us"]), int(x["mask"]), int(x["note_index"]),
                   int(x["window_index"])) for x in rows]
        if any(events[i][0] < events[i - 1][0] for i in range(1, len(events))):
            raise ValueError("firmware trace timestamps are not sorted")
        currents = [0.0, 0.0, 0.0]
        last_end = 0.0
        def fresh_report():
            return {"positive": 0, "negative": 0, "peak_delta": 0,
                    "pairs": 0, "axis_sum": [0, 0], "side_sum": [0, 0]}
        report = fresh_report()
        window_results = []
        window_reports = []
        active_window = events[0][3]
        trace = []
        peak_current_a = 0.0
        raw_min = 4095
        raw_max = 0
        for time_us, mask, note, window in events:
            if window != active_window:
                window_results.append(response_ok(report))
                window_reports.append(report)
                report = fresh_report()
                active_window = window
            start = time_us * 1e-6
            if start < last_end:
                raise ValueError("overlapping pulses in firmware trace")
            currents = decay(currents, start - last_end)
            # Estimated rank and poll timing; not measured on the new image.
            pre = [[quantize(x * math.exp(R_PHASE * (50.-k*1.667-j*10.)*1e-6 / L_PHASE))
                    for k, x in enumerate(currents)] for j in range(3)]
            active = [1.0 if mask & (1 << k) else 0.0 for k in range(3)]
            neutral = sum(active) / 3.0
            volts = [V_BUS * (x - neutral) for x in active]
            equilibrium = [v / R_PHASE for v in volts]
            factor = math.exp(-R_PHASE * PULSE_S / L_PHASE)
            after_i = [eq + (cur - eq) * factor for cur, eq in zip(currents, equilibrium)]
            post = [[quantize(x * math.exp(-R_PHASE * (8.+k*1.667+j*10.)*1e-6 / L_PHASE))
                     for k, x in enumerate(after_i)] for j in range(3)]
            for raw in pre + post:
                raw_min, raw_max = min(raw_min, *raw), max(raw_max, *raw)
                if max(abs(v-ADC_ZERO) for v in raw) > 40 or abs(sum(raw)-3*ADC_ZERO) > 30:
                    raise ValueError("individual ADC interlock")
            before, after = ([(sum(x)+1)//3 for x in zip(*series)] for series in (pre, post))
            peak_current_a = max(peak_current_a, *(abs(x) for x in after_i))
            if not measure(report, args.axis, mask, before, after):
                raise ValueError(f"MotorSong_Measure criteria failed at {time_us} us")
            currents = after_i
            last_end = start + PULSE_S
            trace.append((last_end, currents[{1: 0, 2: 1, 4: 2}[args.axis]]))
        window_results.append(response_ok(report))
        window_reports.append(report)
        ok = all(window_results)
        result = {
            "result": "PASS" if ok else "FAIL", "axis_mask": args.axis, "level": args.level,
            "pulse_count": len(events), "note_count": len(set(x[2] for x in events)),
            "window_count": len(window_results), "windows_passed": sum(window_results),
            "supply_v": V_BUS, "phase_resistance_ohm": R_PHASE,
            "phase_inductance_h": L_PHASE, "pulse_duration_us": 2.5,
            "adc": {"zero": ADC_ZERO, "bits": ADC_BITS, "vdda_v": VDDA,
                    "gain_v_per_a": GAIN_V_A},
            "response": {"passed": ok, "windows": window_reports},
            "peak_phase_current_ma": round(peak_current_a * 1000, 3),
            "adc_safety": {"passed": ok, "raw_range": [raw_min, raw_max],
                           "max_delta_codes": 40, "max_residual_codes": 30},
            "model_limit": "Stationary ideal RL windings. Motion, back-EMF, switching delays and noise excluded.",
            "wav_note": "Synthetic winding current scaled to an audible comparison signal.",
        }
        if args.wav:
            # Render the selected-phase RL current as a continuous decaying waveform.
            rate = 44100
            _, _, end_tick, _ = struct.unpack("<4I", args.score.read_bytes()[:16])
            offset_frames = round(0.200 * rate)
            song_frames = math.ceil(end_tick * 50e-6 * rate)
            tail_frames = round(0.100 * rate)
            samples = max(1, offset_frames + song_frames + tail_frames)
            peak_axis = max((abs(current) for _, current in trace), default=0.0)
            scale = 10000.0 / peak_axis if peak_axis else 0.0
            signal = [0] * samples
            event_index = 0
            last_event_s = -1.0
            last_axis_current = 0.0
            for frame in range(offset_frames, offset_frames + song_frames):
                song_s = (frame - offset_frames) / rate
                while event_index < len(trace) and trace[event_index][0] <= song_s:
                    last_event_s, last_axis_current = trace[event_index]
                    event_index += 1
                if last_event_s >= 0:
                    current = last_axis_current * math.exp(-R_PHASE * (song_s - last_event_s) / L_PHASE)
                    signal[frame] = max(-12000, min(12000, round(current * scale)))
            with wave.open(str(args.wav), "wb") as wf:
                wf.setnchannels(1); wf.setsampwidth(2); wf.setframerate(rate)
                wf.writeframes(b"".join(int(v).to_bytes(2, "little", signed=True) for v in signal))
            result["wav"] = str(args.wav)
            result["wav_normalization"] = "selected phase current scaled to 10000 PCM counts peak; 200 ms leading and 100 ms trailing silence"
        print(f"静止 RL 模型 {result['result']} | pulses={len(events)} notes={result['note_count']} | "
              f"windows={sum(window_results)}/{len(window_results)} | "
              f"MotorSong_Response 判据={'通过' if ok else '失败'}")
        print(f"相电流模型使用 {V_BUS:.2f} V, {R_PHASE:g} ohm, {L_PHASE * 1e6:.0f} uH, ADC 12 bit, "
              f"{VDDA:.2f} V, {GAIN_V_A * 1000:.0f} mV/A, 2.5 us pulse")
        print("本次为零速星形绕组仿真，未覆盖转子运动、反电势、磁饱和、开关瞬态与传感噪声。")
        if args.json:
            args.json.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        return 0 if ok else 1
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        print(f"simulate_motor: error: {exc}", file=sys.stderr)
        if isinstance(exc, subprocess.CalledProcessError) and exc.stderr:
            print(exc.stderr, file=sys.stderr, end="")
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
