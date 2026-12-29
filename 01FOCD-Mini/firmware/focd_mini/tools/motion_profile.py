#!/usr/bin/env python3
"""Validate and pack a MotionCommission record for STM32 little-endian ABI."""

from __future__ import annotations

import argparse
import json
import struct
import sys
from pathlib import Path
from typing import Any
if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
from motion_supply import profile_range_allowed


TOP_FIELDS = (
    "version", "verified", "vdda_mv", "gain_mv_a", "zero_u", "zero_v",
    "zero_w", "pole_pairs", "electrical_zero", "encoder_direction",
    "current_direction", "bus_min_mv", "bus_max_mv", "phase_limit_ma",
    "residual_limit_ma", "voltage_limit_mv", "max_delta", "guard_ticks",
    "kp_q12", "ki_q12",
)
OUTER_FIELDS = (
    "lease_ms", "max_duration_ms", "max_speed", "accel", "current_slew",
    "min_position", "max_position", "max_current", "max_error",
    "position_kp_q12", "speed_kp_q12", "speed_ki_q12",
)
PROFILE_KEYS = set(TOP_FIELDS)
PROFILE_KEYS.add("outer")
OUTER_KEYS = set(OUTER_FIELDS)
PACKER = struct.Struct("<20I5I2i5H2x")


class ProfileError(ValueError):
    """Input profile cannot be represented or accepted by the firmware."""


def template_profile() -> dict[str, Any]:
    """Return a visibly incomplete profile template, never approved data."""
    profile: dict[str, Any] = {name: None for name in TOP_FIELDS}
    profile["version"] = 1
    profile["verified"] = 0
    profile["outer"] = {name: None for name in OUTER_FIELDS}
    return profile


def _integer(value: Any, name: str, low: int, high: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int):
        raise ProfileError(f"{name} must be an integer")
    if value < low or value > high:
        raise ProfileError(f"{name} must be in [{low}, {high}]")
    return value


def _exact_keys(value: Any, expected: set[str], name: str) -> dict[str, Any]:
    if not isinstance(value, dict):
        raise ProfileError(f"{name} must be an object")
    missing = expected - value.keys()
    extra = value.keys() - expected
    if missing:
        raise ProfileError(f"{name} missing keys: {', '.join(sorted(missing))}")
    if extra:
        raise ProfileError(f"{name} has unknown keys: {', '.join(sorted(extra))}")
    return value


def pack_profile(profile: Any) -> bytes:
    """Validate against MotionCommission_Config and pack its 120-byte ABI."""
    obj = _exact_keys(profile, PROFILE_KEYS, "profile")
    outer = _exact_keys(obj["outer"], OUTER_KEYS, "outer")

    top: dict[str, int] = {}
    for name in TOP_FIELDS:
        top[name] = _integer(obj[name], name, 0, 0xFFFFFFFF)
    inner: dict[str, int] = {}
    for name in OUTER_FIELDS:
        if name in ("min_position", "max_position"):
            inner[name] = _integer(outer[name], f"outer.{name}", -0x80000000, 0x7FFFFFFF)
        elif name in ("max_current", "max_error", "position_kp_q12", "speed_kp_q12", "speed_ki_q12"):
            inner[name] = _integer(outer[name], f"outer.{name}", 0, 0xFFFF)
        else:
            inner[name] = _integer(outer[name], f"outer.{name}", 0, 0xFFFFFFFF)

    require(top["version"] == 1, "version must equal 1")
    require(top["verified"] == 127, "verified must equal 127")
    require(3000 <= top["vdda_mv"] <= 3550, "vdda_mv must be in [3000, 3550]")
    require(top["gain_mv_a"] in (150, 300, 600, 1200), "unsupported DRV current-sense gain")
    for name in ("zero_u", "zero_v", "zero_w"):
        require(1920 <= top[name] <= 2176, f"{name} must be in [1920, 2176]")
    require(top["pole_pairs"] == 7, "pole_pairs must equal 7")
    require(top["electrical_zero"] < 16384, "electrical_zero must be below 16384")
    for name in ("encoder_direction", "current_direction"):
        require(top[name] in (1, 2), f"{name} must be 1 or 2")
    require(profile_range_allowed(top['bus_min_mv'],top['bus_max_mv']),
            "bus range must stay within the configured 2S/3S supply envelope")
    require(1 <= top["phase_limit_ma"] <= 200, "phase_limit_ma must be in [1, 200]")
    require(top["residual_limit_ma"] <= top["phase_limit_ma"],
            "residual_limit_ma must not exceed phase_limit_ma")
    require(1 <= top["voltage_limit_mv"] <= 400, "voltage_limit_mv must be in [1, 400]")
    require(1 <= top["max_delta"] <= 128, "max_delta must be in [1, 128]")
    require(90 <= top["guard_ticks"] <= 200, "guard_ticks must be in [90, 200]")
    require(1 <= top["kp_q12"] <= 32768, "kp_q12 must be in [1, 32768]")
    require(1 <= top["ki_q12"] <= 4096, "ki_q12 must be in [1, 4096]")

    require(1 <= inner["lease_ms"] <= 1000, "outer.lease_ms must be in [1, 1000]")
    require(inner["lease_ms"] <= inner["max_duration_ms"] <= 60000,
            "outer.max_duration_ms must be between lease_ms and 60000")
    require(1 <= inner["max_speed"] <= 163840, "outer.max_speed must be in [1, 163840]")
    require(1 <= inner["accel"] <= 2000000, "outer.accel must be in [1, 2000000]")
    require(1 <= inner["current_slew"] <= 1000000,
            "outer.current_slew must be in [1, 1000000]")
    require(inner["min_position"] < inner["max_position"],
            "outer.min_position must be below outer.max_position")
    require(inner["min_position"] >= -16777216,
            "outer.min_position must be at least -16777216")
    require(inner["max_position"] <= 16777216,
            "outer.max_position must be at most 16777216")
    require(1 <= inner["max_current"] <= 8000,
            "outer.max_current must be in [1, 8000]")
    require(inner["max_current"] <= top["phase_limit_ma"],
            "outer.max_current must not exceed phase_limit_ma")
    require(1 <= inner["max_error"] <= 0xFFFF, "outer.max_error must be nonzero")
    require(1 <= inner["position_kp_q12"] <= 32768,
            "outer.position_kp_q12 must be in [1, 32768]")
    require(1 <= inner["speed_kp_q12"] <= 32768,
            "outer.speed_kp_q12 must be in [1, 32768]")
    require(1 <= inner["speed_ki_q12"] <= 4096,
            "outer.speed_ki_q12 must be in [1, 4096]")

    values = [top[name] for name in TOP_FIELDS]
    values.extend(inner[name] for name in OUTER_FIELDS[:5])
    values.extend(inner[name] for name in OUTER_FIELDS[5:7])
    values.extend(inner[name] for name in OUTER_FIELDS[7:])
    packed = PACKER.pack(*values)
    assert len(packed) == 120
    return packed


def require(condition: bool, message: str) -> None:
    if not condition:
        raise ProfileError(message)


def unpack_profile(payload: bytes) -> dict:
    """Validate a raw record as strictly as JSON, including reserved padding."""
    if len(payload)!=PACKER.size:
        raise ProfileError("packed profile must contain 120 bytes")
    values=PACKER.unpack(payload)
    profile=dict(zip(TOP_FIELDS,values[:20]))
    profile['outer']=dict(zip(OUTER_FIELDS,values[20:]))
    if pack_profile(profile)!=payload:
        raise ProfileError("profile padding must be zero")
    return profile


def _write_exclusive(path: Path, payload: bytes) -> None:
    # x mode makes accidental replacement of an existing profile impossible.
    with path.open("xb") as stream:
        stream.write(payload)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?", help="JSON profile to validate and pack")
    parser.add_argument("--output", help="new output file; existing files are rejected")
    parser.add_argument("--template", action="store_true", help="print an incomplete JSON template")
    args = parser.parse_args(argv)

    try:
        if args.template:
            if args.input:
                raise ProfileError("--template does not accept an input profile")
            if args.output:
                raise ProfileError("--template prints JSON; omit --output")
            print(json.dumps(template_profile(), indent=2))
            return 0
        if not args.input or not args.output:
            raise ProfileError("provide an input JSON profile and --output")
        source = json.loads(Path(args.input).read_text(encoding="utf-8"))
        payload = pack_profile(source)
        _write_exclusive(Path(args.output), payload)
        print(f"Wrote validated {len(payload)}-byte MotionCommission record to {args.output}")
        return 0
    except (OSError, json.JSONDecodeError, ProfileError) as exc:
        print(f"motion_profile: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
