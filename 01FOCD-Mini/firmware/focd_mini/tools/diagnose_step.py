"""Offline, evidence-bounded commutation diagnosis for validated step logs."""
from __future__ import annotations

import argparse
from pathlib import Path
import struct
import sys

try:
    import check_step
except ImportError:  # Support importing as tools.diagnose_step in host tests.
    from . import check_step


AXIS = {1: 0, 6: 0, 2: 1, 5: 1, 4: 2, 3: 2}
PHASES = "UVW"


def vector(data: bytes, first: int, count: int) -> tuple[float, float, float]:
    """Return per-sample phase deltas in ADC codes, using check_step baseline."""
    baseline = struct.unpack_from("<3I", data, len(data) - 24)
    sums = [0, 0, 0]
    for i in range(first, first + count):
        raw = struct.unpack_from("<3H", data, 96 + 6 * i)
        for k in range(3):
            sums[k] += raw[k] * 16 - baseline[k]
    return tuple(v / (16 * count) for v in sums)


def metrics(v: tuple[float, float, float], mask: int) -> tuple[float, float]:
    axis = AXIS[mask]
    sign = 1 if mask == (1 << axis) else -1
    return (sign * (3 * v[axis] - sum(v)) / 3, v[(axis + 1) % 3] - v[(axis + 2) % 3])


def fmt(v: float) -> str:
    return f"{v:+.2f}"


def md_table(headers, rows):
    return "| " + " | ".join(headers) + " |\n|" + "|".join("---" for _ in headers) + "|\n" + "\n".join(
        "| " + " | ".join(map(str, row)) + " |" for row in rows)


def diagnose(path: Path, label: str) -> tuple[str, bool]:
    """Validate and report one log. Return markdown and whether a fault exists."""
    try:
        chunks = check_step.read_log(path)
        elapsed, rows = check_step.decode(chunks, allow_trip=True)
    except Exception as exc:
        # Keep implementation errors from leaking paths/contents into the report.
        return (f"## 样本 {label}\n\n- 校验失败（{type(exc).__name__}）\n"
                "- 本组数据未通过电气与采样检查。先检查日志完整性和采样窗口。", True)

    trip = rows[-1]["state"] == "response_trip"
    last = chunks["last"]
    n = rows[-1]["pulses"]
    mask = rows[-1]["high_mask"]
    baseline = struct.unpack_from("<3I", last, len(last) - 24)
    base_counts = [x / 16 for x in baseline]

    sections = [f"## 样本 {label}",
                f"- 已核对记录完整性，共 {len(rows)} 个窗口、{sum(r['pulses'] for r in rows)} 个脉冲、{elapsed} ms。",
                "- " + ("末窗触发响应故障。" if trip else "所有已完成窗口满足既有响应阈值。")]

    # Directional self-check: each six-sample mask window is recomputed from raw ADC triples.
    checks = []
    for i, m in enumerate(check_step.MASKS[:6]):
        v = vector(chunks["test"], i * 6, 6)
        proj, cross = metrics(v, m)
        checks.append((m, *(fmt(x) for x in v), fmt(proj), fmt(cross)))
    sections += ["### 同掩码自检逐相重算（每相 ADC 码，已扣本段基线）",
                 md_table(["高边掩码", "U", "V", "W", "投影", "横向"], checks)]

    v = vector(last, 0, n)
    proj, cross = metrics(v, mask)
    sections += ["### 末段重算", f"- 掩码 `{mask}`，样本数 `{n}`，基线 U/V/W 为 " + "/".join(f"{x:.2f}" for x in base_counts) + " ADC 码。",
                 f"- 同掩码逐相漂移 U/V/W 为 `{fmt(v[0])}/{fmt(v[1])}/{fmt(v[2])}` ADC 码，投影 `{fmt(proj)}`，横向差值 `{fmt(cross)}` ADC 码。"]

    trace_available = "trace" in chunks
    if not trace_available:
        sections += ["### 测量范围", "- 本次未记录每拍脉冲前后的成对数据，横向偏差出现的时点未知。",
                     "- 下一步对比零矢量建立阶段和同脉冲前后的电流，检查三相零点稳定性。"]
    else:
        trace = check_step.trace_rows(chunks["trace"], last, mask)
        base_rows = trace[:16]
        prepost = trace[16:]
        def base_vec(group):
            return tuple(sum(r[p] for r in group) / len(group) for p in PHASES)
        before, after = base_vec(base_rows[:8]), base_vec(base_rows[8:])
        drift = tuple(after[i] - before[i] for i in range(3))
        rows_md = []
        projected_diffs = []
        for j in range(0, len(prepost), 2):
            pre, post = prepost[j:j + 2]
            pv = tuple(pre[p] - sum(r[p] for r in base_rows) / 16 for p in PHASES)
            qv = tuple(post[p] - sum(r[p] for r in base_rows) / 16 for p in PHASES)
            pp, pc = metrics(pv, mask)
            qp, qc = metrics(qv, mask)
            projected_diffs.append((pp, pc, qp, qc))
            rows_md.append((pre["index"], fmt(pp), fmt(pc), fmt(qp), fmt(qc), fmt(qp - pp), fmt(qc - pc)))
        sections += ["### 采样时序", "- 低边建立前后各 8 点的 U/V/W 基线漂移为 " + "/".join(fmt(x) for x in drift) + " ADC 码。",
                     md_table(["脉冲序号", "前投影", "前横向", "后投影", "后横向", "同脉冲投影差", "同脉冲横向差"], rows_md)]
        pre_side = max(abs(x[1]) for x in projected_diffs)
        post_side = max(abs(x[3]) for x in projected_diffs)
        if max(pre_side, post_side) < 2:
            timing = "横向差值接近零，采样噪声足以影响相对变化。"
        elif post_side > pre_side * 1.5:
            timing = "最近 6 个样本显示脉冲后横向分量增大，优先检查电流采样时序、死区及开关瞬态。"
        elif pre_side >= post_side * 0.8:
            timing = "最近 6 个样本在脉冲前已有相近横向分量，优先检查低边建立、相电流零点和采样偏置。"
        else:
            timing = "最近 6 个样本未显示稳定的前后差异，优先检查采样窗口与重复采集的一致性。"
        sections += ["- " + timing, "- 硬件根因仍需结合电路与复测结果查明。"]

    if trip:
        sections += ["### 状态", "- STOP　末窗响应故障，诊断报告已生成，CLI 返回非零。"]
    return "\n\n".join(sections), trip


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path, help="raw step log(s)")
    parser.add_argument("--output", type=Path, help="Markdown destination; default is stdout")
    args = parser.parse_args(argv)
    reports, failed = [], False
    for index, path in enumerate(args.logs, 1):
        report, fault = diagnose(path, str(index))
        reports.append(report)
        failed |= fault
    output = "# 离线换相诊断\n\n" + "\n\n---\n\n".join(reports) + "\n"
    if args.output:
        try:
            args.output.write_text(output, encoding="utf-8")
        except OSError:
            print("诊断失败：无法写入报告目标。", file=sys.stderr)
            return 2
    else:
        print(output, end="")
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
