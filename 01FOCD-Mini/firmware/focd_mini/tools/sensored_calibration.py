"""Offline sensor calibration analysis and opt-in runtime helpers.

Trace JSON records use time_s, phase16, raw_angle, crc_ok, mg, and stage.
Each sweep trace must move monotonically in commanded electrical phase and
contain at least one complete electrical turn. `mg` is 0/"ok" for a healthy
magnetic field, or weak/strong/lost for rejected sensor diagnostics.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
import struct
import sys
import time
from typing import Iterable, Mapping, Sequence

PHASE_MODULUS = 1 << 16
RAW_MODULUS = 1 << 14
MOC1 = 0x31434F4D
CAP_ENCODERLESS = 4
CAP_SENSOR_TRACK = 8
ALIGN_MODE = "align"
SENSOR_MAGIC = 0x31534E45
SENSOR_ABI = 1
SENSOR_REPORT_BYTES = 32
CAPTURE_SCHEMA = "focd-sensor-calibration-v1"
ALIGN_SETTLE_S = 0.350  # 250 ms current ramp plus 100 ms settling.
ALIGN_TAIL_MARGIN_S = 0.150  # Exclude the 100 ms current ramp-down.
POLE_SLOPE_TOLERANCE = 0.05
HOLD_SWEEP_BIAS_LIMIT_PHASE = 4096.0  # 22.5 electrical degrees.


class CalibrationError(ValueError):
    """Trace or sensor evidence failed calibration acceptance checks."""


@dataclass(frozen=True)
class TraceFit:
    direction: int
    poles: int
    slope_phase_per_count: float
    intercept_phase: float
    sample_count: int
    inlier_count: int
    inlier_fraction: float
    rmse_phase: float
    max_abs_error_phase: float
    electrical_coverage_turns: float
    mechanical_coverage_turns: float
    anchor_bias_phase: float | None = None


@dataclass(frozen=True)
class CalibrationResult:
    direction: int
    poles: int
    zero_count: int
    fits: tuple[TraceFit, ...]
    inlier_count: int
    sample_count: int
    inlier_fraction: float
    rmse_phase: float
    max_abs_error_phase: float
    electrical_coverage_turns: float
    stable: bool

    def as_dict(self) -> dict:
        return {
            "provisional": True,
            "installed": False,
            "direction": self.direction,
            "poles": self.poles,
            "zero_count": self.zero_count,
            "inlier_count": self.inlier_count,
            "sample_count": self.sample_count,
            "inlier_fraction": self.inlier_fraction,
            "rmse_phase": self.rmse_phase,
            "max_abs_error_phase": self.max_abs_error_phase,
            "electrical_coverage_turns": self.electrical_coverage_turns,
            "stable": self.stable,
            "fits": [fit.__dict__ for fit in self.fits],
            "formula": "phase=((raw-zero_count)*direction*poles*4) mod 65536",
        }


def unwrap_circular(values: Iterable[int], modulus: int, *, max_step: int | None = None) -> list[int]:
    """Unwrap circular integer samples using the shortest signed delta.

    A half-turn jump is ambiguous and rejected. `max_step` can enforce a
    tighter per-sample continuity bound for mechanical counts.
    """
    samples = list(values)
    if type(modulus) is not int or modulus < 4:
        raise ValueError("modulus must be an integer >= 4")
    if not samples:
        return []
    if any(type(v) is not int or not 0 <= v < modulus for v in samples):
        raise CalibrationError("circular sample outside valid count range")
    out = [samples[0]]
    for previous, value in zip(samples, samples[1:]):
        delta = (value - previous) % modulus
        if delta == modulus // 2:
            raise CalibrationError("ambiguous half-turn discontinuity")
        if delta > modulus // 2:
            delta -= modulus
        if max_step is not None and abs(delta) > max_step:
            raise CalibrationError("encoder discontinuity exceeds per-sample limit")
        out.append(out[-1] + delta)
    return out


def _sensor_ok(record: Mapping) -> None:
    if record.get("crc_ok") is not True:
        raise CalibrationError("missing or failed sensor CRC")
    mg = record.get("mg")
    if mg in ("weak", "strong", "lost"):
        raise CalibrationError(f"sensor magnetic field is {mg}")
    if not ((type(mg) is int and 0 <= mg < 16 and not mg & 0xB) or
            mg in ("ok", "good", "normal")):
        raise CalibrationError("missing or invalid magnetic-field diagnostic")


def _validate_records(records: Sequence[Mapping], stage: str) -> tuple[list[float], list[int], list[int]]:
    if len(records) < 12:
        raise CalibrationError("insufficient samples: need at least 12 per trace")
    times, phases, angles = [], [], []
    for record in records:
        if not isinstance(record, Mapping) or record.get("stage") != stage:
            raise CalibrationError(f"expected {stage!r} records")
        _sensor_ok(record)
        t, phase, raw = record.get("time_s"), record.get("phase16"), record.get("raw_angle")
        if isinstance(t, bool) or not isinstance(t, (int, float)) or not math.isfinite(t):
            raise CalibrationError("invalid sample time")
        if times and (t <= times[-1] or t - times[-1] > 0.25):
            raise CalibrationError("trace time is reversed or contains a gap over 250 ms")
        if type(phase) is not int or not 0 <= phase < PHASE_MODULUS:
            raise CalibrationError("invalid commanded phase16 count")
        if type(raw) is not int or not 0 <= raw < RAW_MODULUS:
            raise CalibrationError("invalid 14-bit encoder count")
        times.append(float(t)); phases.append(phase); angles.append(raw)
    return times, phases, angles


def _linear_fit(x: Sequence[float], y: Sequence[float]) -> tuple[float, float]:
    xm, ym = sum(x) / len(x), sum(y) / len(y)
    denom = sum((v - xm) ** 2 for v in x)
    if denom <= 0:
        raise CalibrationError("insufficient mechanical motion")
    slope = sum((a - xm) * (b - ym) for a, b in zip(x, y)) / denom
    return slope, ym - slope * xm


def fit_trace(records: Sequence[Mapping], *, direction: int, poles: int,
              min_coverage_turns: float = 1.0, slope_tolerance: float = POLE_SLOPE_TOLERANCE,
              inlier_tolerance_phase: float = 2048.0,
              sweep_direction: int | None = None) -> TraceFit:
    """Fit one monotone electrical sweep against unwrapped mechanical angle."""
    if type(direction) is not int or direction not in (-1, 1):
        raise CalibrationError("direction must be +1 or -1")
    if type(poles) is not int or not 1 <= poles <= 32:
        raise CalibrationError("pole-pair count must be an integer in 1..32")
    _, phases, raw = _validate_records(records, "sweep")
    phase_u = unwrap_circular(phases, PHASE_MODULUS)
    raw_u = unwrap_circular(raw, RAW_MODULUS, max_step=4096)
    pdelta = [b - a for a, b in zip(phase_u, phase_u[1:])]
    if not pdelta or any(d == 0 for d in pdelta) or any((d > 0) != (pdelta[0] > 0) for d in pdelta):
        raise CalibrationError("commanded phase lag/reversal detected")
    if sweep_direction is not None and (type(sweep_direction) is not int or sweep_direction not in (-1, 1)):
        raise CalibrationError("sweep_direction must be +1 or -1")
    if sweep_direction is not None and (pdelta[0] > 0) != (sweep_direction > 0):
        raise CalibrationError("sweep direction mismatch")
    expected = direction * poles * 4.0
    electrical_coverage = abs(phase_u[-1] - phase_u[0]) / PHASE_MODULUS
    if electrical_coverage < min_coverage_turns:
        raise CalibrationError("insufficient electrical sweep span")
    if abs(raw_u[-1] - raw_u[0]) < 4096:
        raise CalibrationError("insufficient mechanical encoder span")
    slope, intercept = _linear_fit(raw_u, phase_u)
    if slope * direction <= 0 or abs(slope - expected) > abs(expected) * slope_tolerance:
        raise CalibrationError("measured slope disagrees with direction/pole-pair expectation")
    residual = [y - (slope * x + intercept) for x, y in zip(raw_u, phase_u)]
    median = sorted(residual)[len(residual) // 2]
    centered = [v - median for v in residual]
    mad = sorted(abs(v) for v in centered)[len(centered) // 2]
    threshold = max(inlier_tolerance_phase, 4.5 * 1.4826 * mad)
    inliers = [abs(v) <= threshold for v in centered]
    fraction = sum(inliers) / len(inliers)
    if fraction < 0.85:
        raise CalibrationError("sweep fit has too many outliers; check lag, reversal, or lost steps")
    ix = [x for x, ok in zip(raw_u, inliers) if ok]
    iy = [y for y, ok in zip(phase_u, inliers) if ok]
    slope, intercept = _linear_fit(ix, iy)
    errors = [y - (slope * x + intercept) for x, y, ok in zip(raw_u, phase_u, inliers) if ok]
    rmse = math.sqrt(sum(v * v for v in errors) / len(errors))
    max_error = max(abs(v) for v in errors)
    if abs(slope - expected) > abs(expected) * slope_tolerance:
        raise CalibrationError("inlier slope disagrees with direction/pole-pair expectation")
    if rmse > 4096.0 or max_error > 8192.0:
        raise CalibrationError("fit residual exceeds stability threshold")
    return TraceFit(direction, poles, slope, intercept, len(records), len(errors), fraction,
                    rmse, max_error, electrical_coverage, abs(raw_u[-1]-raw_u[0])/RAW_MODULUS)


def estimate_zero_count(records: Sequence[Mapping], *, direction: int, poles: int,
                        phase_tolerance: float = 2048.0) -> int:
    """Estimate encoder zero from a known fixed D-axis stator hold trace."""
    if type(direction) is not int or direction not in (-1, 1):
        raise CalibrationError("direction must be +1 or -1")
    if type(poles) is not int or not 1 <= poles <= 32:
        raise CalibrationError("pole-pair count must be an integer in 1..32")
    if len(records) < 12:
        raise CalibrationError("insufficient hold samples: need at least 12")
    if isinstance(phase_tolerance, bool) or not isinstance(phase_tolerance, (int, float)) or \
            not math.isfinite(phase_tolerance) or not 0 < phase_tolerance < PHASE_MODULUS / 4:
        raise CalibrationError("invalid electrical hold tolerance")
    times, phases, raw = _validate_records(records, "hold")
    if max(times) - min(times) < 0.20:
        raise CalibrationError("hold duration is too short")
    target = phases[0]
    phase_errors = [((p - target + PHASE_MODULUS // 2) % PHASE_MODULUS) - PHASE_MODULUS // 2 for p in phases]
    if max(abs(e) for e in phase_errors) > phase_tolerance:
        raise CalibrationError("hold command phase is unstable")
    unwrapped = unwrap_circular(raw, RAW_MODULUS, max_step=2048)
    if (max(unwrapped) - min(unwrapped)) * poles * 4 > phase_tolerance:
        raise CalibrationError("rotor moved during stator hold")
    # Circular mean handles a valid zero near the 14-bit wrap boundary.
    sx = sum(math.cos(2 * math.pi * v / RAW_MODULUS) for v in raw)
    sy = sum(math.sin(2 * math.pi * v / RAW_MODULUS) for v in raw)
    if math.hypot(sx, sy) < len(raw) * 0.5:
        raise CalibrationError("hold encoder samples are unstable")
    return int(round((math.atan2(sy, sx) % (2 * math.pi)) * RAW_MODULUS / (2 * math.pi))) % RAW_MODULUS


def analyze(records: Sequence[Mapping], *, direction: int, poles: int) -> CalibrationResult:
    """Validate forward/reverse sweeps and derive zero from the D-axis hold."""
    grouped: dict[str, list[Mapping]] = {}
    holds = []
    for record in records:
        if not isinstance(record, Mapping):
            raise CalibrationError("each record must be a JSON object")
        if record.get("stage") == "hold":
            holds.append(record)
        elif record.get("stage") == "sweep":
            grouped.setdefault(str(record.get("trace", "default")), []).append(record)
        else:
            raise CalibrationError("stage must be 'sweep' or 'hold'")
    if len(grouped) < 2:
        raise CalibrationError("need separate forward and reverse sweep traces")
    fits = []
    sweep_signs = set()
    for group in grouped.values():
        fit = fit_trace(group, direction=direction, poles=poles)
        phase_path = unwrap_circular((r["phase16"] for r in group), PHASE_MODULUS)
        sweep_sign = 1 if phase_path[-1] > phase_path[0] else -1
        sweep_signs.add(sweep_sign)
        fits.append(fit)
    if sweep_signs != {-1, 1}:
        raise CalibrationError("forward and reverse sweep directions are required")
    for fit in fits:
        if fit.poles != poles:
            raise CalibrationError("pole-pair mismatch across sweeps")
    slopes = [fit.slope_phase_per_count for fit in fits]
    mean_slope = sum(slopes) / len(slopes)
    if any(abs(slope - mean_slope) > abs(mean_slope) * 0.10 for slope in slopes):
        raise CalibrationError("forward/reverse fitted slopes differ by more than 10 percent")
    # D-axis anchor is explicitly phase zero; mechanical/electrical pitch is ambiguous.
    anchor = [r for r in holds if r.get("phase16") == 0]
    if not anchor:
        raise CalibrationError("a known phase16=0 D-axis hold is required to anchor zero")
    zero = estimate_zero_count(anchor, direction=direction, poles=poles)
    anchored_fits = []
    for group, fit in zip(grouped.values(), fits):
        # A good slope also fits a trace shifted by 180 electrical degrees.
        # Cross-check its circular phase against the independently held zero.
        errors = [((r["phase16"] - (r["raw_angle"] - zero) * direction * poles * 4 +
                    PHASE_MODULUS // 2) % PHASE_MODULUS) - PHASE_MODULUS // 2 for r in group]
        sx = sum(math.cos(2 * math.pi * value / PHASE_MODULUS) for value in errors)
        sy = sum(math.sin(2 * math.pi * value / PHASE_MODULUS) for value in errors)
        bias = math.atan2(sy, sx) * PHASE_MODULUS / (2 * math.pi)
        if math.hypot(sx, sy) < len(errors) * 0.60 or abs(bias) > HOLD_SWEEP_BIAS_LIMIT_PHASE:
            raise CalibrationError("sweep phase disagrees with the fixed D-axis zero anchor")
        anchored_fits.append(replace(fit, anchor_bias_phase=bias))
    fits = anchored_fits
    total = sum(f.inlier_count for f in fits); count = sum(f.sample_count for f in fits)
    return CalibrationResult(direction, poles, zero, tuple(fits), total, count, total / count,
                             math.sqrt(sum(f.rmse_phase**2*f.inlier_count for f in fits)/total),
                             max(f.max_abs_error_phase for f in fits),
                             min(f.electrical_coverage_turns for f in fits), True)


class SensorCalibrationClient:
    """Explicit runtime adapter; construction performs no device I/O."""
    def __init__(self, transport, layout: Mapping, motion, *, encoderless=None, allow_weak=False,
                 clock=time.monotonic, sleep=time.sleep):
        self.transport, self.layout, self.motion = transport, layout, motion
        self.encoderless = encoderless
        self.allow_weak = allow_weak
        self.clock, self.sleep = clock, sleep

    def prepare_sensor(self, timeout: float = 2.0) -> dict:
        if not getattr(self.transport, "verified", False):
            raise CalibrationError("verified transport is required")
        attempted = False
        try:
            if "board_report" not in self.layout:
                raise CalibrationError("manifest lacks board_report")
            before = self.motion.report()
            if before.get("mode") != 0 or before.get("motion_fault") or before.get("runtime_fault"):
                raise CalibrationError("motion endpoint must be idle and fault-free")
            raw = self.transport.read(self.layout["board_report"], 64)
            if len(raw) != 64:
                raise CalibrationError("board report must be exactly 64 bytes")
            board = struct.unpack("<16I", raw)
            if board[0] != 1 or board[1] or board[2] != 0 or board[3] or board[15]:
                raise CalibrationError("board must start at ABI 1 IDLE, fault-free and high-Z")
            attempted = True
            self.transport.write(self.layout["board_report"] + 4, struct.pack("<I", MOC1))
            deadline = self.clock() + min(timeout, 2.0)
            while self.clock() < deadline:
                board = struct.unpack("<16I", self.transport.read(self.layout["board_report"], 64))
                if board[0] != 1 or board[2] not in range(7):
                    raise CalibrationError("board report ABI or state changed")
                if board[3] or board[15] or board[2] == 6:
                    raise CalibrationError(f"board preparation fault {board[3]}/{board[15]}")
                if board[2] == 5:
                    raise CalibrationError("board stopped before ACTIVE")
                report = self.motion.report()
                if board[2] == 4:
                    caps = report.get("capabilities", 0)
                    required = CAP_ENCODERLESS | CAP_SENSOR_TRACK
                    if (report.get("mode") or report.get("motion_fault") or
                            report.get("runtime_fault") or caps & required != required):
                        raise CalibrationError("ACTIVE board lacks idle CAP_ENCODERLESS|CAP_SENSOR_TRACK")
                    return report
                self.sleep(min(0.01, max(0.0, deadline - self.clock())))
            raise CalibrationError("board did not reach ACTIVE with both capabilities within 2 seconds")
        except BaseException:
            try:
                self.motion.stop()
            except BaseException:
                pass
            raise

    def _sensor_sample(self, report: Mapping) -> dict:
        address = self.layout.get("sensor_report")
        if type(address) is not int or self.layout.get("sensor_abi") != SENSOR_ABI:
            raise CalibrationError("manifest lacks sensor_report ABI 1")
        raw = self.transport.read(address, SENSOR_REPORT_BYTES)
        if len(raw) != SENSOR_REPORT_BYTES:
            raise CalibrationError("sensor report must be exactly 32 bytes")
        magic, abi, generation, angle, mg, status, phase, frame_seq = struct.unpack("<8I", raw)
        if magic != SENSOR_MAGIC or abi != SENSOR_ABI:
            raise CalibrationError("sensor report magic or ABI mismatch")
        if generation != report.get("snapshot_seq"):
            raise CalibrationError("motion and sensor snapshot generations differ")
        accepted_weak=self.allow_weak and status==12 and mg&0xB==2
        if status != 0 and not accepted_weak:
            raise CalibrationError(f"sensor decode status is {status}")
        if angle >= RAW_MODULUS or phase >= PHASE_MODULUS:
            raise CalibrationError("sensor angle or commanded phase is outside its count range")
        if mg & 0xB and not accepted_weak:
            raise CalibrationError("sensor magnetic-field diagnostic indicates weak, strong, or lost field")
        return {"raw_angle": angle, "mg": mg, "phase16": phase, "frame_seq": frame_seq}

    def _record(self, report: Mapping, stage: str, trace: str | None = None) -> dict:
        sensor = self._sensor_sample(report)
        record = {"time_s": self.clock(), "phase16": sensor["phase16"],
                  "raw_angle": sensor["raw_angle"], "crc_ok": True,
                  "mg": sensor["mg"], "stage": stage}
        if trace is not None:
            record["trace"] = trace
        return record

    def _require_qualified(self) -> None:
        motion = self.motion.report()
        required_caps = CAP_ENCODERLESS | CAP_SENSOR_TRACK
        if motion.get("mode") or motion.get("motion_fault") or motion.get("runtime_fault") or \
                motion.get("capabilities", 0) & required_caps != required_caps:
            raise CalibrationError("idle motion report must carry CAP_ENCODERLESS|CAP_SENSOR_TRACK")
        if self.encoderless is None:
            try:
                import encoderless_control
                self.encoderless = encoderless_control.EncoderlessClient(self.transport, dict(self.layout))
            except Exception as exc:
                raise CalibrationError("encoderless phase-qualified report interface is required") from exc
        state = self.encoderless.read_report()
        enc = state.get("encoderless", {})
        if enc.get("qualified") != 1 or enc.get("fault") != 0:
            raise CalibrationError("phase mapping must be qualified before sensor alignment")

    def align(self, *, session: int, seq: int, ma: int = 20, phase16: int = 0,
              duration_ms: int = 2000, on_record=None, cancelled=None) -> list[dict]:
        if type(ma) is not int or not 1 <= ma <= 180:
            raise ValueError("alignment current must be an integer in 1..180 mA")
        if type(phase16) is not int or not 0 <= phase16 < PHASE_MODULUS:
            raise ValueError("D-axis hold phase must be an integer in 0..65535")
        if type(duration_ms) is not int or not 500 <= duration_ms <= 3000:
            raise ValueError("duration must be 500..3000 ms")
        self._require_qualified()
        records = []
        started = None
        def capture(report):
            nonlocal started
            if report.get("mode") != 9:
                return  # Exclude pre-command and final idle snapshots.
            now = self.clock()
            if started is None:
                started = now
            age = now - started
            if age < ALIGN_SETTLE_S or age >= duration_ms / 1000 - ALIGN_TAIL_MARGIN_S:
                return
            record = self._record(report, "hold")
            if record["phase16"] != phase16:
                raise CalibrationError("fixed D-axis hold snapshot phase differs from requested phase")
            records.append(record)
            if on_record is not None:
                on_record(record)
        target = (ma << 16) | phase16
        self.motion.execute(ALIGN_MODE, target, duration_ms, session=session, seq=seq,
                            drive=True, on_report=capture, cancelled=cancelled)
        return records

    def capture_jog(self, *, ehz: float, ma: int = 20, duration_ms: int = 2000,
                    session: int, seq: int, trace: str, on_record=None) -> list[dict]:
        """Capture a commanded openloop sweep after dropping the repeated start phase."""
        if not isinstance(trace, str) or not trace:
            raise ValueError("trace label must be a non-empty string")
        if isinstance(ehz, bool) or not isinstance(ehz, (int, float)) or not 0.001 <= abs(ehz) <= 2:
            raise ValueError("electrical frequency must be signed and 0.001..2 Hz")
        if type(ma) is not int or not 1 <= ma <= 180:
            raise ValueError("current target must be an integer in 1..180 mA")
        if type(duration_ms) is not int or not 500 <= duration_ms <= 30000:
            raise ValueError("duration must be 500..30000 ms")
        self._require_qualified()
        from encoderless_control import encode_jog
        target = encode_jog(ehz, ma, duration_ms)
        records, initial_phase, previous_phase, started = [], None, None, None
        def capture(report):
            nonlocal initial_phase, previous_phase, started
            if report.get("mode") != 6:
                return
            now = self.clock()
            if started is None:
                started = now
            sample = self._record(report, "sweep", trace)
            phase = sample["phase16"]
            if initial_phase is None:
                initial_phase = phase
                return
            if phase == initial_phase or phase == previous_phase:
                return
            previous_phase = phase
            sample["time_s"] = now - started
            records.append(sample)
            if on_record is not None:
                on_record(sample)
        self.motion.execute("openloop", target, duration_ms, session=session, seq=seq,
                            drive=True, on_report=capture)
        return records


def load_records(path: Path) -> list[Mapping]:
    """Read a legacy sample array or one complete-schema capture JSONL file.

    Recompute the fit from samples; logged fit/result fields are never trusted.
    Faulted captures remain useful for offline inspection, with no installation.
    """
    raw = Path(path).read_text(encoding="utf-8-sig")
    if raw.lstrip().startswith("["):
        data = json.loads(raw)
        if not isinstance(data, list):
            raise CalibrationError("input JSON must be an array of sample records")
        return data
    records, started = [], False
    for number, line in enumerate(raw.splitlines(), 1):
        if not line.strip():
            continue
        try:
            event = json.loads(line)
        except json.JSONDecodeError as exc:
            raise CalibrationError(f"capture JSONL line {number} is incomplete or invalid") from exc
        if not isinstance(event, dict) or not isinstance(event.get("event"), str):
            raise CalibrationError(f"capture JSONL line {number} lacks an event")
        if event["event"] == "start":
            if started or records or event.get("schema") != CAPTURE_SCHEMA:
                raise CalibrationError("capture has mixed sessions or an unsupported schema")
            started = True
        elif not started:
            raise CalibrationError("capture must begin with its schema start event")
        elif event["event"] == "sample":
            if not isinstance(event.get("record"), dict):
                raise CalibrationError(f"capture sample at line {number} is invalid")
            records.append(event["record"])
    if not started or not records:
        raise CalibrationError("capture contains no sample evidence")
    return records


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("records", type=Path, help="offline sample JSON array or capture JSONL log")
    parser.add_argument("--direction", type=int, choices=(-1, 1), required=True)
    parser.add_argument("--poles", type=int, required=True, help="user-provided pole-pair count")
    args = parser.parse_args(argv)
    try:
        data = load_records(args.records)
        print(json.dumps(analyze(data, direction=args.direction, poles=args.poles).as_dict(), indent=2))
        return 0
    except (OSError, json.JSONDecodeError, CalibrationError, ValueError) as exc:
        print(f"sensor calibration rejected: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
