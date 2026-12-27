"""Offline paired-direction current-response analysis for six-sector step logs.

This reviews electrical channel response only. It does not alter board settings
or infer rotor/electrical angle calibration.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import struct
import sys

try:
    import check_step
except ImportError:  # Allow import as tools.analyze_alignment in host tests.
    from . import check_step

PHASES = "UVW"
# Positive mask followed by its opposite for each commanded phase axis.
PAIRS = ((0, 3, 0), (2, 5, 1), (4, 1, 2))


def mean_vector(data: bytes, first: int, count: int) -> tuple[float, float, float]:
    """Mean baseline-corrected ADC response for one six-sample test window."""
    baseline = struct.unpack_from("<3I", data, len(data) - 24)
    sums = [0, 0, 0]
    for i in range(first, first + count):
        raw = struct.unpack_from("<3H", data, 96 + 6 * i)
        for phase in range(3):
            sums[phase] += raw[phase] * 16 - baseline[phase]
    return tuple(value / (16 * count) for value in sums)


def paired_matrix(vectors: list[tuple[float, float, float]]):
    """Return matrix[measured phase][command axis] and pair residual offsets.

    Each column is half the positive-minus-negative response, cancelling any
    direction-independent offset. Pair half-sums are retained as diagnostics.
    """
    if len(vectors) != 6:
        raise ValueError("six directional vectors required")
    matrix = [[0.0] * 3 for _ in range(3)]
    offsets = [[0.0] * 3 for _ in range(3)]
    for positive, negative, axis in PAIRS:
        for phase in range(3):
            matrix[phase][axis] = (vectors[positive][phase] - vectors[negative][phase]) / 2
            offsets[phase][axis] = (vectors[positive][phase] + vectors[negative][phase]) / 2
    return matrix, offsets


def classify(matrix: list[list[float]], floor: float = 2.0) -> dict:
    """Summarize channel map, polarity, weak response, and relative gain evidence."""
    columns = [[matrix[row][col] for row in range(3)] for col in range(3)]
    dominant = [max(range(3), key=lambda row: abs(col[row])) for col in columns]
    signs = [1 if col[axis] >= 0 else -1 for axis, col in enumerate(columns)]
    norms = [sum(x * x for x in col) ** 0.5 for col in columns]
    reference_norm = sorted(norms)[1]
    weak = [PHASES[i] for i, value in enumerate(norms)
            if value < floor or (reference_norm >= floor and value < 0.35 * reference_norm)]
    reversed_axes = [PHASES[i] for i in range(3) if dominant[i] == i and signs[i] < 0]
    mapping_ok = dominant == [0, 1, 2]
    diag = [abs(matrix[i][i]) for i in range(3)]
    gain_ratio = max(diag) / min(diag) if min(diag) > floor else None
    diagonal_dominance = [
        abs(matrix[i][i]) / max(floor, max(abs(matrix[r][i]) for r in range(3) if r != i))
        for i in range(3)
    ]
    unclear = [PHASES[i] for i,d in enumerate(diagonal_dominance) if d < 1.25]
    return dict(unclear=unclear,columns=columns, dominant=dominant, signs=signs, norms=norms,
                weak=weak, reversed=reversed_axes, mapping_ok=mapping_ok,
                gain_ratio=gain_ratio, diagonal_dominance=diagonal_dominance)


def fmt(value: float) -> str:
    return f"{value:+.2f}"


def report(path: Path, label: str) -> tuple[str,bool]:
    chunks = check_step.read_log(path)
    elapsed, sweep = check_step.decode(chunks, allow_trip=True)
    vectors = [mean_vector(chunks["test"], 6*i, 6) for i in range(6)]
    matrix, offsets = paired_matrix(vectors)
    result = classify(matrix)
    trip = sweep[-1]["state"] == "response_trip"
    lines = [f"## {label}", "",
             f"共 {len(sweep)} 个记录窗口，耗时 {elapsed} ms。" +
             ("实际换相触发保护并停机。" if trip else "电气调度完成。"),
             "仅取换相前六方向自检，每方向 6 点。行是采样通道，列是激励轴，单位为 ADC 码。"]
    for title, values in [("正负方向半差",matrix),("正负方向半和残余",offsets)]:
        lines += ["", f"### {title}", "", "| 采样相 / 激励轴 | U | V | W |", "|---|---:|---:|---:|"]
        for i, phase in enumerate(PHASES):
            lines.append("| " + phase + " | " + " | ".join(fmt(v) for v in values[i]) + " |")
    lines += ["", "主响应为 " + "、".join(
        f"{p}→{PHASES[result['dominant'][i]]}" for i,p in enumerate(PHASES)) + "。",
        "对角幅值与同列次大幅值的比值依次为 " +
        " / ".join(f"{v:.2f}" for v in result["diagonal_dominance"]) + "。"]
    for key, text in (("weak","响应偏弱"),("unclear","主响应优势不足 25%，需要复查"),("reversed","响应反向")):
        if result[key]:
            lines.append("、".join(result[key]) + " 轴" + text + "。")
    if result["gain_ratio"] is not None:
        lines.append(f"三列对角幅值最大与最小之比为 {result['gain_ratio']:.2f}。差异可能来自绕组、开关时序或增益。")
    if not result["mapping_ok"]:
        lines.append("主响应通道与激励轴不匹配，保持关断并核对映射。")
    lines += ["", "采用正负方向对照消除固定偏置。2 码、相对中位值 35% 和主响应优势 25% 是项目复查提示，"
              "不用于自动接线修正、绝对增益或电角零位标定。"]
    bad = trip or not result["mapping_ok"] or any(result[k] for k in ("weak","reversed","unclear"))
    return "\n".join(lines), bool(bad)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", nargs="+", type=Path)
    parser.add_argument("--output",type=Path)
    args = parser.parse_args(argv)
    try:
        sections = [report(path,f"样本 {i}") for i,path in enumerate(args.logs,1)]
        contents = "# 三相电流方向对照\n\n" + "\n\n".join(s for s,_ in sections)
        contents += "\n\n方法参考 [SimpleFOC 电流采样对齐](https://docs.simplefoc.com/current_sense_align)。\n"
        if args.output:
            with args.output.open("x", encoding="utf-8") as out:
                out.write(contents)
        else:
            print(contents)
        return int(any(flag for _,flag in sections))
    except (OSError, ValueError, struct.error) as exc:
        print(f"invalid alignment data: {exc}",file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
