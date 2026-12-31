"""Host policy loaded from the single firmware supply configuration header."""
from pathlib import Path
import re

_HEADER = Path(__file__).resolve().parents[1] / 'Core/Inc/motion_supply_config.h'
if not _HEADER.is_file():
    _HEADER = Path(__file__).with_name('motion_supply_config.h')
_MACRO = re.compile(r"^\s*#define\s+(MOTION_(?:SUPPLY|3S)_[A-Z0-9_]+)\s+(\d+)U?\s*$", re.M)
_text = _HEADER.read_text(encoding="utf-8-sig")
_cfg = {name: int(value) for name, value in _MACRO.findall(_text)}
_REQUIRED = ("MOTION_SUPPLY_2S_MIN_MV", "MOTION_SUPPLY_2S_MAX_MV",
             "MOTION_SUPPLY_3S_MIN_MV", "MOTION_SUPPLY_3S_MAX_MV",
             "MOTION_SUPPLY_ABSOLUTE_MAX_MV", "MOTION_SUPPLY_LEGACY_MAX_MV")
if any(name not in _cfg for name in _REQUIRED):
    raise RuntimeError(f"missing numeric supply config macro in {_HEADER}")
S2_MIN, S2_MAX, S3_MIN, S3_MAX, ABS_MAX, LEGACY_MAX = (_cfg[n] for n in _REQUIRED)
if not (0 < S2_MIN <= S2_MAX < S3_MIN <= S3_MAX <= ABS_MAX):
    raise RuntimeError("invalid or overlapping supply configuration intervals")

RAMP_MS = _cfg["MOTION_3S_RAMP_MS"]
RAMP_THRESHOLD_MHZ = _cfg["MOTION_3S_RAMP_THRESHOLD_MHZ"]


def classify_supply(mv: int) -> int | None:
    """Classify one boot-time voltage sample; return 2, 3, or None (mV)."""
    if type(mv) is not int or not 0 <= mv <= ABS_MAX:
        return None
    if S2_MIN <= mv <= S2_MAX:
        return 2
    if S3_MIN <= mv <= S3_MAX:
        return 3
    return None


def profile_range_allowed(min_mv: int, max_mv: int) -> bool:
    """Profile envelope; board intersects it with the startup-latched class."""
    return (type(min_mv) is int and type(max_mv) is int and
            S2_MIN <= min_mv < max_mv <= ABS_MAX)


if __name__ == "__main__":
    assert classify_supply(3300) is None
    assert classify_supply(S2_MIN) == classify_supply(S2_MAX) == 2
    assert classify_supply(S3_MIN) == classify_supply(S3_MAX) == 3
    assert classify_supply(S2_MAX + 1) is None
    assert classify_supply(S3_MIN - 1) is None
    assert profile_range_allowed(S2_MIN, S3_MAX)
    assert profile_range_allowed(S3_MIN, S3_MAX)
    # 2S low and 3S depleted voltage overlap physically; one sample cannot
    # identify cell count there. Require a BMS/pack-level reliable distinction.
