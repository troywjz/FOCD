"""Offline speed and travel checks on a single, matched MotionServo trial."""

import argparse
import hashlib
import json
import math
from pathlib import Path
from statistics import fmean, linear_regression, pstdev

from verify_resources import check, complete_trial

COUNTS_PER_TURN = 16384
SETTLE_MS = 400


def metrics(log, digest, max_error_pct=5.0, *, full_turn=False):
    """Interval speeds describe sparse host snapshots, not the 1 kHz control loop."""
    rows = complete_trial(log, digest)
    check(len(rows["START"]) == 1, "expected exactly one command")
    start, done = rows["START"][0], rows["DONE"][0]
    target = start["target"]
    check(
        start["mode"] == "velocity" and type(target) is int and target != 0, "expected velocity in counts/s"
    )
    check(done["target"] == target and done["accepted"] == 1 and not done["rejected"], "bad command ACK")
    samples = rows["SAMPLE"]
    check(len(samples) >= 4, "insufficient snapshots")
    for x in samples:
        check(
            x["seq"] == done["seq"]
            and x["session"] == done["session"]
            and x["index"] == 0
            and x["mode"] == 2
            and x["target"] == target
            and x["held"] is True
            and x["crc_ok"] is True
            and not x["runtime_fault"]
            and not x["motion_fault"],
            "invalid velocity snapshot",
        )
    for a, b in zip(samples, samples[1:]):
        check(
            a["snapshot_seq"] < b["snapshot_seq"] and 0 < b["elapsed_ms"] - a["elapsed_ms"] <= 200,
            "duplicate, reversed or sparse snapshots",
        )
    first = samples[0]["elapsed_ms"]
    check(samples[-1]["elapsed_ms"] - first >= start["duration_ms"] - 200, "incomplete capture")
    steady = [x for x in samples if x["elapsed_ms"] - first >= SETTLE_MS]
    check(len(steady) >= 4, "too few samples after settling")
    times = [x["elapsed_ms"] for x in steady]
    pos = [x["position"] for x in steady]
    rpm = linear_regression(times, pos).slope * 60000 / COUNTS_PER_TURN
    requested = target * 60 / COUNTS_PER_TURN
    error = abs(rpm / requested - 1) * 100
    intervals = [
        (b - a) * 60000 / COUNTS_PER_TURN / (t1 - t0) for a, b, t0, t1 in zip(pos, pos[1:], times, times[1:])
    ]
    # A turn that finishes on time can still include a long stationary interval.
    still = 0
    for i, start_pos in enumerate(pos):
        lo = hi = start_pos
        for j in range(i + 1, len(pos)):
            lo, hi = min(lo, pos[j]), max(hi, pos[j])
            if hi - lo > 8:
                break
            still = max(still, times[j] - times[i])
    failures = []
    travel = samples[-1]["position"] - samples[0]["position"]
    direction = 1 if target > 0 else -1
    steps = [direction * (b["position"] - a["position"]) for a, b in zip(samples, samples[1:])]
    if full_turn:
        if direction * travel < COUNTS_PER_TURN:
            failures.append("incomplete mechanical turn")
        if min(steps) <= 0:
            failures.append("stationary or reversed interval")
        # Accept either installed polarity, but require one consistent
        # mapping of every raw encoder reading to its unwrapped position.
        if not any(
            all((x["position"] - sign * x["raw_angle"]) % COUNTS_PER_TURN == 0 for x in samples)
            for sign in (-1, 1)
        ):
            failures.append("encoder wrap mismatch")
        if max(steps) >= COUNTS_PER_TURN // 2:
            failures.append("ambiguous position jump")
    if rpm * requested <= 0 or (pos[-1] - pos[0]) * target <= 0:
        failures.append("wrong direction or no travel")
    if abs(target) >= 1000 and still >= 250:
        failures.append("stationary window")
    if error > max_error_pct:
        failures.append("speed error")
    return dict(
        image=digest,
        target_rpm=round(requested, 4),
        measured_rpm=round(rpm, 4),
        error_pct=round(error, 2),
        max_error_pct=max_error_pct,
        interval_std_rpm=round(pstdev(intervals), 3),
        min_rpm=round(min(intervals), 3),
        max_rpm=round(max(intervals), 3),
        steady_samples=len(pos),
        stationary_ms=still,
        mean_iq_error_ma=round(fmean(abs(x["iq_ma"] - x["iq"]) for x in steady), 2),
        travel_counts=travel,
        turns=round(travel / COUNTS_PER_TURN, 5),
        sample_count=len(samples),
        minimum_directed_step=min(steps),
        max_gap_ms=max(b["elapsed_ms"] - a["elapsed_ms"] for a, b in zip(samples, samples[1:])),
        peak_cycles=rows["BOARD"][0][6],
        failures=failures,
    )


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--image", type=Path, required=True)
    p.add_argument("--max-error-pct", type=float, default=5.0, help="engineering target, default 5 percent")
    p.add_argument(
        "--full-turn",
        action="store_true",
        help="require a complete turn, monotonic samples and consistent encoder wrap",
    )
    p.add_argument("logs", type=Path, nargs="+")
    a = p.parse_args()
    if not math.isfinite(a.max_error_pct) or not 0 <= a.max_error_pct < 100:
        p.error("invalid speed tolerance")
    digest = hashlib.sha256(a.image.read_bytes()).hexdigest()
    failed = False
    for path in a.logs:
        try:
            result = metrics(
                path.read_text(encoding="utf-8-sig"), digest, a.max_error_pct, full_turn=a.full_turn
            )
        except (OSError, KeyError, TypeError, ValueError) as exc:
            result = {"failures": [str(exc)]}
        print(json.dumps({"log": path.name, **result}, sort_keys=True))
        failed |= bool(result["failures"])
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
