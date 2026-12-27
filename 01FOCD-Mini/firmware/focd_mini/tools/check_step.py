"""Decode an offline six-sector SWD log. No probe or network access.

Each line is a name followed by a base64 little-endian snapshot. The
controller stores complete ADC triples for the directional test and last
window, then only summary statistics for the other sweep windows.
"""
from __future__ import annotations

import argparse
import base64
import csv
from pathlib import Path
import struct

MASKS = (1, 3, 2, 6, 4, 5, 1)
SIZES = dict(sync=300, brake=64, preview=696, test=696, last=696, sweep=776)
LONG = dict(sync=300, brake=64, preview=1812, test=1812, last=1812, sweep=956)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read_log(path):
    chunks = {}
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        name, _, text = line.partition(" ")
        if name not in SIZES and name != "trace":
            continue
        require(name not in chunks, f"duplicate {name}")
        chunks[name] = base64.b64decode(text, validate=True)
    require(set(SIZES) <= chunks.keys(), "missing snapshot")
    require({name: len(chunks[name]) for name in SIZES} in (SIZES, LONG), "mixed or invalid layouts")
    if "trace" in chunks:
        require(len(chunks["trace"]) == 240, "unexpected trace layout")
    return chunks


def compute_projection(data, first, count, mask):
    # Recompute from raw counts and the sum of 16 low-side baseline samples.
    baseline = struct.unpack_from("<3I", data, len(data) - 24)
    total = [0, 0, 0]
    for index in range(first, first+count):
        for k, raw in enumerate(struct.unpack_from("<3H", data, 96 + 6*index)):
            require(0 < raw < 4095, "ADC rail")
            total[k] += raw*16 - baseline[k]
    axis = {1: 0, 6: 0, 2: 1, 5: 1, 4: 2, 3: 2}[mask]
    sign = 1 if mask == 1 << axis else -1
    return sign*(3*total[axis] - sum(total)), total[(axis+1)%3] - total[(axis+2)%3]


def verify_projection(data, first, count, mask, projection, cross):
    require(compute_projection(data, first, count, mask) == (projection, cross), "sample/summary mismatch")


def trace_rows(trace, last, mask):
    """Decode the diagnostic ring in chronological order, including a partial final group."""
    origin, measured, started, finished = struct.unpack_from("<4I", trace)
    count = struct.unpack_from("<I", last, 8)[0]
    require(measured == mask and started == finished == count and 6 <= count <= (len(last)-312)//6,
            "trace identity/count mismatch")
    zero = list(struct.iter_unpack("<3H", trace[16:112]))
    sums = tuple(map(sum, zip(*zero)))
    require(sums == struct.unpack_from("<3I", last, len(last)-24), "zero baseline mismatch")
    rows = []

    def add(tag, index, t, adc):
        require(all(0 < v < 4095 for v in adc), "trace ADC rail")
        require(t >= origin and (not rows or t > rows[-1]["at_us"]), "trace ordering")
        rows.append(dict(kind=tag, index=index, at_us=t, U=adc[0], V=adc[1], W=adc[2]))

    for i, t in enumerate(struct.unpack_from("<16H", trace, 112)):
        add("baseline", i, t, zero[i])
    for i in range(count-6, count):
        slot = i % 6
        before, after = (struct.unpack_from("<H", trace, offset+2*slot)[0] for offset in (216, 228))
        post = struct.unpack_from("<3H", trace, 180+6*slot)
        require(post == struct.unpack_from("<3H", last, 96+6*i), "trace/sample mismatch")
        require(20 <= after-before < 100, "trace interval")
        add("pre", i, before, struct.unpack_from("<3H", trace, 144+6*slot))
        add("post", i, after, post)
    return rows


def decode(chunks, allow_trip=False):
    sync = struct.unpack("<75I", chunks["sync"])
    brake = struct.unpack("<16I", chunks["brake"])
    require(sync[:3] == (0, 5, 400) and sync[65:67] == (50, 50), "bad calibration")
    require(3000 <= sync[10] <= 3550 and 6900 <= sync[11] <= 8400, "supply")
    require(brake[0] == 3 and brake[4] == 0x9000 and brake[6] == 0x1000 and
            brake[7] & 128 and brake[9] == 0 and brake[11] == 1, "break test")
    scale = sync[10] * 1000 / 4095 / 300
    sweep = chunks["sweep"]
    long = len(sweep) == LONG["sweep"]
    windows, spacing, window_us, periods = ((26, 48, 40000, (200, 160)) if long else
                                             (21, 24, 8000, (200, 160, 125)))
    req, state, completed, start, end, *at = struct.unpack_from(f"<{5+windows}I", sweep)
    elapsed = (end-start) & 0xffffffff
    tripped = state == 9 and 0 <= completed < windows
    require(req == 0 and ((state == 2 and completed == windows) or (tripped and allow_trip)),
            f"incomplete sweep: state {state}, completed {completed}/{windows}")
    used = completed + int(tripped)
    require(not any(at[used:]) and at[used-1] < elapsed <= at[used-1] + spacing, "invalid total time")
    start_records = 4*(windows+5)
    require(not any(sweep[start_records+used*32:]), "outputs logged after end")
    last_count = struct.unpack_from("<I", chunks["last"], 8)[0]
    for label, count in (("preview", 36), ("test", 36), ("last", last_count)):
        data = chunks[label]
        h = struct.unpack_from("<24I", data)
        expected = state if label == "last" else 2
        limit = 45000 if long and label == "last" else 10000
        require(h[:3] == (0, expected, count) and h[3] < h[4] < limit and h[8] <= 40 and
                h[9] & 0x20 and not h[10] & 3 and h[11:15] == (0, 8192, 160, 0) and
                h[15:24] == sync[31:40], f"{label} end state")
        require(struct.unpack_from("<2I", data, len(data)-8) == (count, 0), f"{label} GPIO")
    for n, mask in enumerate(MASKS[:6]):
        w = struct.unpack_from("<6I2i", chunks["test"], len(chunks["test"])-216 + 32*n)
        require(w[:2] == (mask, 6) and w[6] >= 1152 and 4*abs(w[7]) < w[6], "phase signature")
        verify_projection(chunks["test"], n*6, 6, mask, *w[6:])
    rows = []
    for i in range(used):
        mask, n, peak, bus, duration, status, proj, cross = struct.unpack_from("<6I2i", sweep, start_records+i*32)
        sector, level = divmod(i, len(periods))
        period = periods[level]
        fault = tripped and i == completed
        require(mask == MASKS[sector%6] and status == (9 if fault else 2) and
                0 <= at[i]-spacing*i <= 2 and 6 <= n <= window_us//period and
                0 <= duration-(n-1)*period <= 100, f"window {i} timing")
        require(peak <= 40 and abs(bus-sync[8]) <= 20, f"window {i} current or supply")
        valid = proj >= 48*4*n and 4*abs(cross) < proj
        if fault and long and n % 24 == 0:
            recent, side = compute_projection(chunks["last"], n-24, 24, mask)
            valid = valid and recent >= 48*4*24 and 4*abs(side) < recent
        require((fault and not valid) or (not fault and valid and n == window_us//period),
                f"window {i} response")
        if i == used-1:
            require(last_count == n, "partial window count differs from capture")
            verify_projection(chunks["last"], 0, n, mask, proj, cross)
        rows.append(dict(start_ms=at[i], commanded_electrical_deg=sector*60, high_mask=mask,
                         period_us=period, pulses=n, duration_us=duration, peak_adc_delta=peak,
                         sampled_axis_ma=round(proj*scale/(48*n), 2), vbat_adc=bus,
                         projection=proj, cross=cross, state="response_trip" if fault else "done"))
    if "trace" in chunks:
        trace_rows(chunks["trace"], chunks["last"], rows[-1]["high_mask"])
    return elapsed, rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--trace-csv", type=Path, help="export the optional 240-byte step_trace")
    parser.add_argument("--inspect-trip", action="store_true", help="export a verified response trip, exit 1")
    args = parser.parse_args()
    try:
        chunks = read_log(args.log)
        elapsed, rows = decode(chunks, allow_trip=args.inspect_trip)
        if args.trace_csv:
            require("trace" in chunks, "firmware did not record a pre/post trace")
            trace = trace_rows(chunks["trace"], chunks["last"], rows[-1]["high_mask"])
            with args.trace_csv.open("w", newline="", encoding="ascii") as f:
                writer = csv.DictWriter(f, fieldnames=trace[0])
                writer.writeheader()
                writer.writerows(trace)
        if args.csv:
            with args.csv.open("w", newline="", encoding="ascii") as f:
                writer = csv.DictWriter(f, fieldnames=rows[0])
                writer.writeheader()
                writer.writerows(rows)
        print(f"{len(rows)} windows, {sum(r['pulses'] for r in rows)} pulses, {elapsed} ms, "
              f"largest sampled offset {max(r['peak_adc_delta'] for r in rows)} codes. "
              "Electrical checks only. No shaft angle measurement.")
        if rows[-1]["state"] == "response_trip":
            print("STOP: current response trip in last window")
            raise SystemExit(1)
    except (ValueError, OSError, struct.error) as exc:
        parser.error(str(exc))
