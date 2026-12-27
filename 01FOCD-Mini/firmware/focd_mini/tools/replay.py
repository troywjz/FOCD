"""Run an electrical simulation with the native host build. No probe or audio I/O."""
from __future__ import annotations

import argparse
import csv
import html
import io
import json
import math
from pathlib import Path
import subprocess
import sys

from midi_events import CLOCK_HZ, CSV_HEADER, MAX_END_TICK, MAX_EVENTS, load_midi
from musicxml_events import EXTENSIONS, read_piano

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_EXE = ROOT / "build/play_host" / ("mini_replay.exe" if sys.platform == "win32" else "mini_replay")

# Independent frequency and overlap checks with gaps. No song data.
DEMO = [(0, 7200, 440000, 110), (9000, 8800, 440000, 85),
        (11000, 4900, 910000, 63), (12000, 2400, 1730000, 43),
        (13200, 3200, 2880000, 25), (20000, 7000, 440000, 127)]


def read_events(path):
    if path.suffix.lower() in EXTENSIONS:
        return read_piano(path).events
    if path.suffix.lower() in (".mid", ".midi"):
        return load_midi(path)
    if path.suffix.lower() != ".csv" or path.stat().st_size > 1024 * 1024:
        raise ValueError("expected uncompressed MusicXML, .mid/.midi or a CSV up to 1 MiB")
    with path.open(encoding="utf-8-sig", newline="") as source:
        reader = csv.reader(source, strict=True)
        if tuple(next(reader, ())) != CSV_HEADER:
            raise ValueError(f"CSV header must be {','.join(CSV_HEADER)}")
        rows = []
        for n, row in enumerate(reader, 2):
            if len(row) != 4 or not all(t.isascii() and t.isdecimal() for t in row):
                raise ValueError(f"invalid event at line {n}")
            rows.append(tuple(map(int, row)))
            if len(rows) > MAX_EVENTS:
                raise ValueError("event limit exceeded")
        return rows


def prepare(rows, reduce):
    """Keep sounding notes uninterrupted, optionally omit excess new attacks."""
    if not 1 <= len(rows) <= MAX_EVENTS:
        raise ValueError(f"expected 1..{MAX_EVENTS} events")
    ordered = sorted(rows, key=lambda r: (r[0], -r[3], -r[2]))
    active, kept = [], []
    for event in ordered:
        start, duration, freq, velocity = event
        if not (start >= 0 and duration >= 2 and start + duration <= MAX_END_TICK
                and 0 < freq < CLOCK_HZ * 500 and 1 <= velocity <= 127):
            raise ValueError(f"invalid event {event}")
        active = [end for end in active if end > start]
        if len(active) == 4:
            if reduce:
                continue
            raise ValueError(f"more than 4 voices at {start/CLOCK_HZ:.5f} s, use --reduce to omit excess attacks")
        active.append(start + duration)
        kept.append(event)
    return kept


def simulate(exe, rows, params):
    data = io.StringIO()
    writer = csv.writer(data, lineterminator="\n")
    writer.writerow(CSV_HEADER)
    writer.writerows(rows)
    result = subprocess.run([str(exe.resolve()), *map(str, params)], input=data.getvalue(),
                            capture_output=True, text=True, timeout=90)
    if result.returncode:
        raise ValueError(result.stderr.strip() or f"model failed ({result.returncode})")
    return json.loads(result.stdout)


def compare_models(exe, rows, params, compare, fit):
    """Reduce only a simulated reference on clipping. Abort on every model fault."""
    r, l, v, peak = params
    model = [r, l] if compare else []
    initial_clips = None
    for attempt in range(13):
        trial = [r, l, v, peak]
        stats = simulate(exe, rows, trial + model)
        if initial_clips is None:
            initial_clips = stats["saturated_ticks"]
        if not fit or not stats["saturated_ticks"]:
            break
        peak = peak * 9 // 10
        if peak < 1:
            raise ValueError("no nonzero test budget left")
    else:
        raise ValueError("clipping persisted after 12 offline reductions")
    if not stats["peak_ref_ma"]:
        raise ValueError("all references quantized to zero; check velocities and durations")
    stats.update(requested_ma=params[3], budget_ma=peak, initial_clips=initial_clips,
                 reductions=attempt)
    baseline = simulate(exe, rows, trial) if compare else None
    if baseline:
        stats["pi_only_error_rms_ma"] = baseline["error_rms_ma"]
    return stats, baseline


def report(name, rows, params, stats, baseline):
    r, l, v, peak = params
    total = stats["ticks"]
    bins = stats["bins"]
    scale = max(1, max(max(w) for w in bins))
    colors = ("#91a1ba", "#006fc9", "#00836b")
    traces = []
    for i in range(3):
        points = " ".join(f"{min(total, (j+1)*stats['bin_ticks'])*1000/total:.2f},{180-165*b[i]/scale:.2f}"
                          for j, b in enumerate(bins))
        traces.append(f'<polyline fill="none" stroke="{colors[i]}" stroke-width="2" points="{points}"/>')
    low = min(e[2] for e in rows)
    octaves = max(1, math.log2(max(e[2] for e in rows) / low))
    bars = []
    for start, length, f, vel in rows:
        x, width = 1000*start/total, max(0.35, 1000*length/total)
        y = 112 - 100*math.log2(f/low)/octaves
        bars.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{width:.2f}" height="8" rx="2" '
                    f'fill="#2456a3" opacity="{0.3+0.7*vel/127:.3f}"><title>{f/1000:g} Hz · '
                    f'{start/CLOCK_HZ:.5f} s · {length/CLOCK_HZ:.5f} s · {vel}/127</title></rect>')
    def plot(title, height, content):
        return (f'<section><h2>{title}</h2><svg viewBox="0 0 1000 {height}">'
                + ''.join(f'<path stroke="#d8e3ee" d="M{x} 0V{height}"/>' for x in range(0,1001,100))
                + ''.join(content) + '</svg><footer><span>0 s</span><span>'
                + f'{total/CLOCK_HZ:.5f} s</span></footer></section>')
    comparison = ""
    if baseline:
        old = baseline["error_rms_ma"]
        new = stats["error_rms_ma"]
        comparison = (f"<section><h2>同一输入下的 d 轴跟踪误差</h2>"
                      f"纯 PI　{old:.2f} mA RMS　→　前馈 + PI　<strong>{new:.2f} mA RMS</strong>"
                      f"　|　前馈参数 {r} mΩ、{l} µH，按模型匹配，含一拍延迟。</section>")
    return f"""<!doctype html><html lang="zh-CN"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>FOCD-Mini · 电流回放</title>
<style>
body{{margin:3% auto;padding:0 4%;max-width:1080px;background:#f2f6fa;color:#173449;
font:16px/1.6 system-ui,sans-serif}} section{{background:white;padding:20px;margin:20px 0;border-radius:14px}}
h1{{font-size:1.75em}}h2{{font-size:1.1em;margin:0 0 16px}}svg{{display:block;width:100%}}
footer{{display:flex;justify-content:space-between;color:#506579}}strong{{color:#006fc9}}em{{color:#00836b}}
</style><h1>FOCD-Mini　电流回放 · 离线锁轴模型</h1>
<p>{html.escape(name)}　|　{v/1000:g} V　{r/1000:g} Ω　{l:g} µH　峰值预算 {peak} → {stats['budget_ma']} mA　20 kHz</p>
<p>输入事件 {len(rows)} 个，最多 {stats['max_voices']} 声部，省略 {stats['omitted']} 个。
时长含 10 ms 收尾。悬停事件可查看频率、起点、时长和力度。</p>
{comparison}
{plot("事件时间轴 · 频率按对数排列",132,bars)}
{plot(f'分段绝对峰值 0–{scale} mA　灰色参考　<strong>蓝色 d 轴</strong>　<em>绿色 q 轴</em>',190,traces)}
<section><h2>闭环统计</h2>
d 轴参考峰值 {stats['peak_ref_ma']} mA　反馈峰值 {stats['peak_id_ma']} mA　
跟踪误差 RMS {stats['error_rms_ma']:.2f} mA　q 轴 RMS {stats['iq_rms_ma']:.2f} mA<br>
三相 CCR 范围 {stats['ccr_min']}–{stats['ccr_max']} / 1800　初次饱和 {stats['initial_clips']} 周期　
预算下调 {stats['reductions']} 次　最终饱和 {stats['saturated_ticks']} 周期</section>
<p>每段最多 {stats['bin_ticks']} 个采样，统计使用完整时间序列。模型包含 ADC 量化和一周期延迟；
未模拟机械振动、温升或实际声压。未连接硬件。</p></html>"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    src = parser.add_mutually_exclusive_group(required=True)
    src.add_argument("--demo", action="store_true", help="synthetic electrical test only")
    src.add_argument("--input", type=Path, help="local MIDI or event CSV")
    parser.add_argument("--exe", type=Path, default=DEFAULT_EXE)
    parser.add_argument("--reduce", action="store_true", help="allow omitting excess note attacks")
    parser.add_argument("--report", type=Path, help="new offline .html file")
    parser.add_argument("--r-mohm", type=int, default=800)
    parser.add_argument("--l-uh", type=int, default=400)
    parser.add_argument("--bus-mv", type=int, default=12000)
    parser.add_argument("--peak-ma", type=int, default=300)
    parser.add_argument("--compare", action="store_true",
                        help="also run matched R/L feedforward, compare with pure PI")
    parser.add_argument("--fit", action="store_true",
                        help="reduce simulated peak budget by 10%% per trial if clipping (12 steps max)")
    args = parser.parse_args()
    try:
        if not args.exe.is_file():
            raise ValueError("build the play_host mini_replay executable first")
        raw = DEMO if args.demo else read_events(args.input)
        rows = prepare(raw, args.reduce)
        params = [args.r_mohm, args.l_uh, args.bus_mv, args.peak_ma]
        stats, baseline = compare_models(args.exe, rows, params, args.compare, args.fit)
        stats["omitted"] = len(raw) - len(rows)
        if args.report:
            if args.report.suffix.lower() != ".html":
                raise ValueError("report extension must be .html")
            name = "四声部测试信号" if args.demo else args.input.name
            page = report(name, rows, params, stats, baseline)
            with args.report.open("x", encoding="utf-8") as out:
                out.write(page)
        print(json.dumps({k: v for k, v in stats.items() if k != "bins"}, indent=2))
    except (ValueError, OSError, csv.Error, subprocess.TimeoutExpired) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
