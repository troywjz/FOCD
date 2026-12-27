"""Validate one or more live-check RAM dumps without connecting to a probe.

Little-endian file order: sync_report, sync_samples, live_window, live_metrics,
live_frames. Use ELF symbol sizes, never raw addresses from an earlier build.
"""
import argparse
import csv
import math
from pathlib import Path
import struct


def require(ok, why):
    if not ok:
        raise ValueError(why)


def rounded(n, d):
    return (1 if n >= 0 else -1) * ((abs(n) + d // 2) // d)


def clamp(n, limit):
    return max(-limit, min(limit, n))


def reference(n, raw, zero, vdda, bus, integral):
    # The simulated angle is on a LUT knot, so use real trigonometry directly.
    theta = n * math.tau / 128
    co, sn = (round(32767*x) for x in (math.cos(theta), math.sin(theta)))
    ma = [rounded((x-z)*vdda*1000, 4095*300) for x, z in zip(raw, zero)]
    a = rounded(2*ma[0]-ma[1]-ma[2], 3)
    b = rounded((ma[1]-ma[2])*18919, 32768)
    d, q = rounded(a*co+b*sn, 32768), rounded(b*co-a*sn, 32768)
    dref, qref = (0, 0) if n < 64 else (120, 0) if n < 192 else (0, 120) if n < 320 else (-220, -360)
    error = (dref-d, qref-q)
    trial = [clamp(old + e*16, 300*4096) for old, e in zip(integral, error)]
    v = [rounded(e*4096 + new, 4096) for e, new in zip(error, trial)]
    norm = math.ceil(math.hypot(*v))
    for i in range(2):
        if norm <= 300 or error[i]*v[i] <= 0:
            integral[i] = trial[i]
    if norm > 300:
        v = [math.trunc(x*300/norm) for x in v]
    alpha = rounded(v[0]*co-v[1]*sn, 32768)
    beta = rounded(v[0]*sn+v[1]*co, 32768)
    y = rounded(beta*56756, 32768)
    phase = [alpha, rounded(y-alpha, 2), rounded(-y-alpha, 2)]
    ccr = [900 + rounded(1800*(2*x-max(phase)-min(phase)), 2*bus) for x in phase]
    # Also reconstruct phase-to-neutral voltages with independent double precision.
    ideal = [v[0]*math.cos(theta-k*math.tau/3)-v[1]*math.sin(theta-k*math.tau/3)
             for k in range(3)]
    residual = max(abs(x-(t-sum(ccr)/3)*bus/1800) for x, t in zip(ideal, ccr))
    return (d, q, *v, *ccr), (dref, qref), norm > 300, residual


def check(path):
    buf = path.read_bytes()
    require(len(buf) == 16948, "wrong capture size")
    cal = struct.unpack_from("<75I", buf)
    live = struct.unpack_from("<75I", buf, 4300)
    metrics = struct.unpack_from("<15I", buf, 4600)
    for record, size in [(cal, 400), (live, 384)]:
        require(record[1:3] == (5, size), f"capture rejected: {record[1:3]}")
        require((record[5] & 0x60, record[6] & 0x60, record[7] & 0x60) == (32, 64, 32),
                "unexpected DRV_OFF/nFAULT levels")
        require(record[12] == 0 and record[22:31] == record[31:40], "unstable DRV registers")
        require([record[k] & 255 for k in (25, 26, 29)] == [6, 100, 1], "lock, mode or gain")
        require(record[40:46] == (0x210400, 0xE8001, 0xC49, 0xA1, 0, 0x2000) and record[46] in (1650,1790),
                "unexpected ADC or timer configuration")
        require(record[71:73] == (0x70, 0x6068), "trigger mismatch")
    adc = list(struct.iter_unpack("<3H", buf[300:2700]))
    zero = tuple(rounded(sum(x), 256) for x in zip(*adc[16:272]))
    require(zero == cal[50:53], "zero mismatch")
    for k, z in enumerate(zero):
        require(abs(sum(t[k]-z for t in adc[272:])) <= 128*8, "holdout mismatch")
    bus = rounded(live[8] * live[10] * 13, 4095)
    rows, integral = [], [0, 0]
    max_residual = 0
    for n, f in enumerate(struct.iter_unpack("<8H4h4H", buf[4660:])):
        raw, (us, cnt, start, math_ticks, irq), values, flags = f[:3], f[3:8], f[8:15], f[15]
        expected, refs, limited, residual = reference(n, raw, zero, live[10], bus, integral)
        require(values == expected, f"{n}: MCU {values} != host {expected}")
        require(flags == 3 + 8*limited, f"{n}: direction/update/saturation {flags}")
        require(0 < math_ticks <= irq <= 1800 and cnt < live[46], f"{n}: timing")
        require(max(values[4:])+min(values[4:]) == 1800 and
                600 <= min(values[4:]) <= max(values[4:]) <= 1200, f"{n}: modulation window")
        if n:
            require(3384 <= (start-prev) % 65536 <= 3816, f"{n}: missing/extra JEOC")
        prev = start
        max_residual = max(max_residual, residual)
        rows.append([path.stem, n, us, cnt, start, math_ticks, irq, *raw, n*512 % 65536,
                     *refs, *values, int(limited), round(residual, 5)])
    require(max_residual < 6, "phase voltage reconstruction error")
    require(metrics[0:2] == (0, 1) and metrics[4:9] == (0, 0, 0, 384, 64) and not metrics[14],
            f"firmware counters {metrics}")
    require(metrics[2:4] == (max(r[5] for r in rows), max(r[6] for r in rows)) and
            metrics[11] == sum(r[6] for r in rows), "cycle summary mismatch")
    print(f"{path.name}: {len(rows)} exact, zero={zero}, math/irq max={metrics[2:4]}, "
          f"mean irq={metrics[11]/384:.2f}, gap={metrics[9:11]}, "
          f"CCR={metrics[12:14]}, phase residual <= {max_residual:.3f} mV")
    return rows


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path, nargs="+")
    parser.add_argument("--csv", type=Path)
    args = parser.parse_args()
    records = [row for path in args.capture for row in check(path)]
    if args.csv:
        with args.csv.open("x", newline="", encoding="ascii") as output:
            writer = csv.writer(output)
            writer.writerow("run,n,us,cnt,start,math_ticks,irq_ticks,u,v,w,phase,id_ref_ma,iq_ref_ma,"
                            "id_ma,iq_ma,vd_mv,vq_mv,ccr_u,ccr_v,ccr_w,limited,error_mv".split(","))
            writer.writerows(records)
