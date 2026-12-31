"""Host-side travel guard for the MotionServo 3S electrical-field trial."""

from motion_supply import RAMP_MS, RAMP_THRESHOLD_MHZ

PHASE = 65536
COUNTS = 16384
MAX_LAG = PHASE // 4  # electrical quarter-turn
MAX_ERROR_PCT = 5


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
