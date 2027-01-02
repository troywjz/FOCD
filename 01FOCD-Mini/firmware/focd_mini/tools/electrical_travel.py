"""Host-side travel guard for the MotionServo 3S electrical-field trial."""

from statistics import linear_regression, stdev

from motion_supply import RAMP_MS, RAMP_THRESHOLD_MHZ

PHASE = 65536
COUNTS = 16384
MAX_LAG = PHASE // 4  # electrical quarter-turn
MAX_ERROR_PCT = 5

# Only the release and explicitly matched diagnostic builds use the 2027-01-02 ring.
# An anchor in the log must never select its own calibration.
REMOUNT_SHA256 = "5fb4566c4ac46c490c53437adfbc65712b912a1e69bb4c37138d58cf5fe29349"

REMOUNT_MONITORS = {
    # Paired terminal capture candidate. Run acceptance remains separate from identity.
    "6499263f016bd77248823c97ca082a382d21f9c7b3a2092f3fae973e153d3d1d": "ADC1+ADC2",
    "301aae433399a26978525cfad70336a2c0a2f7c34cd3254973dfc12a8e449b1d": "ADC1+ADC2",
    "8872362caf83e612f799174acc85ae277e6cc4859d8f347143cda790f0efa2e5": "UVW",
    "2aad83c3b97475e0beebc236bbbf636a76c7d5d26a59fdca8f3cf26999df598d": "WVU",
}


def field_profile(digest):
    zero = 14649 if digest == REMOUNT_SHA256 or digest in REMOUNT_MONITORS else 398
    return dict(pole_pairs=7, encoder_direction=1, electrical_zero=zero)


def cruise_metrics(samples, hz, duration_ms):
    """Measure steady 3S ±2 eHz travel using unwrapped *mechanical* counts.

    Use sample age, not wall time. Omit the align+ramp and a 200 ms end
    margin, including the 100 ms stop phase. Adjacent snapshots cannot
    resolve faster events, so retain the actual maximum sampling gap.
    """
    if abs(hz) != 2 or duration_ms < 3000 or len(samples) < 3:
        raise ValueError("expected a complete 3S ±2 eHz leg of at least 3 s")
    first = samples[0]["elapsed_ms"]
    pts = [(s["elapsed_ms"] - first, s["position"]) for s in samples]
    gaps = [b[0] - a[0] for a, b in zip(pts, pts[1:])]
    if min(gaps) <= 0 or max(gaps) > 200 or not duration_ms - 250 <= pts[-1][0] <= duration_ms:
        raise ValueError("incomplete or irregular encoder coverage")
    cruise = [(t, p) for t, p in pts if 250 + RAMP_MS <= t <= duration_ms - 200]
    if len(cruise) < 3:
        raise ValueError("insufficient cruise samples")
    scale = 60000 / COUNTS
    times, positions = zip(*cruise)
    rpm = linear_regression(times, positions).slope * scale
    speeds = [scale * (q - p) / (u - t) for (t, p), (u, q) in zip(cruise, cruise[1:])]
    return dict(
        samples=len(cruise),
        max_gap_ms=max(gaps),
        rpm=round(rpm, 4),
        interval_sd_rpm=round(stdev(speeds), 3),
        min_interval_rpm=round(min(speeds), 3),
        max_interval_rpm=round(max(speeds), 3),
        nonprogress_intervals=sum(speed * hz <= 0 for speed in speeds),
    )


def require_continuous_field(rows):
    """Optional acceptance check in addition to verified timing and travel."""
    if len(rows["START"]) != 2 or {s.get("ehz") for s in rows["START"]} != {-2, 2}:
        raise ValueError("expected one leg per direction at ±2 eHz")
    if rows["PREPARED"][0]["supply"]["cells"] != 3:
        raise ValueError("expected a 3S field trial")
    results = []
    for index, start in enumerate(rows["START"]):
        leg = [s for s in rows["SAMPLE"] if s["index"] == index]
        stats = cruise_metrics(leg, start["ehz"], start["duration_ms"])
        if stats["nonprogress_intervals"]:
            raise ValueError("stationary or reversed interval during cruise")
        if abs(stats["rpm"] / (start["ehz"] * 60 / 7) - 1) > MAX_ERROR_PCT / 100:
            raise ValueError("cruise speed outside tolerance")
        results.append(stats)
    return results


class FieldTravel:
    """Compare accumulated field and rotor travel. Never wrap the error itself."""

    def __init__(self, profile, anchor, hz, duration_ms, cells):
        self.poles = profile["pole_pairs"]
        self.sign = 1 if profile["encoder_direction"] == 1 else -1
        self.anchor = anchor["raw_angle"]
        self.phase = anchor["phase"]
        self.field = self.peak = self.rotor = 0
        self.origin = self.time = None
        self.mhz = round(hz * 1000)
        if (
            self.poles != 7
            or profile["encoder_direction"] not in (-1, 1)
            or not 0 <= self.anchor < COUNTS
            or cells not in (2, 3)
            or not 1 <= abs(self.mhz) <= 2000
        ):
            raise ValueError("unsupported electrical trial configuration")
        if self.phase != ((self.anchor - profile["electrical_zero"]) * self.sign * self.poles * 4) % PHASE:
            raise ValueError("anchor does not match calibration")
        # Encoderless_StartRotate holds 250 ms, ramps linearly, then freezes
        # phase for the last 100 ms. Short runs may end during the ramp.
        ramp = RAMP_MS if cells == 3 and abs(self.mhz) > RAMP_THRESHOLD_MHZ else 250
        run = duration_ms - 350
        if run <= 0:
            raise ValueError("insufficient rotation time")
        area = run * run / (2 * ramp) if run < ramp else run - ramp / 2
        self.expected = area * self.mhz * PHASE / 1_000_000

    def update(self, sample):
        time, phase, pos = sample["elapsed_ms"], sample["phase16"], sample["position"]
        if (
            sample["crc_ok"] is not True
            or sample["mg"] & 0xB
            or pos % COUNTS != sample["raw_angle"]
            or not 0 <= phase < PHASE
        ):
            raise ValueError("invalid encoder snapshot")
        if self.origin is None:
            self.origin = pos - ((pos - self.anchor + COUNTS // 2) % COUNTS - COUNTS // 2)
        elif not 0 < time - self.time <= 200:
            raise ValueError("ambiguous electrical sampling interval")
        delta = (phase - self.phase + PHASE // 2) % PHASE - PHASE // 2
        if delta * self.mhz < 0 or abs(delta) >= PHASE // 2:
            raise ValueError("reversed or ambiguous field progression")
        self.field += delta
        self.time, self.phase = time, phase
        self.rotor = (pos - self.origin) * self.sign * self.poles * 4
        self.peak = max(self.peak, abs(self.field - self.rotor))
        if self.peak > MAX_LAG:
            raise ValueError("electrical tracking error exceeds 90 degrees")

    def finish(self):
        error_pct = 100 * abs(self.rotor / self.expected - 1)
        if abs(self.field / self.expected - 1) > 0.05 or error_pct > MAX_ERROR_PCT:
            raise ValueError("field or mechanical travel outside 5% tolerance")
        return dict(
            expected_turns=self.expected / (self.poles * PHASE),
            field_turns=self.field / PHASE,
            rotor_turns=self.rotor / (self.poles * PHASE),
            error_pct=error_pct,
            peak_error_deg=self.peak * 360 / PHASE,
        )
