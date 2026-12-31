"""One bounded sensored bench command, with a verified installation and explicit opt-in."""

import argparse
import hashlib
import json
from pathlib import Path
import struct
import time

import motion_command
import motion_prepare
import motion_profile
import motion_stlink
import motor_lab
from servo_evidence import read_evidence

CURRENT_TEST_MA = 20
CURRENT_TEST_MS = 20


def emit(key, value):
    print(key + "=" + json.dumps(value), flush=True)


def check_shutdown(final, board, diagnostics):
    if (
        final["mode"]
        or final["motion_fault"]
        or final["runtime_fault"]
        or board[2] != 4
        or board[3]
        or board[15]
        or any(any(values) for values in diagnostics)
    ):
        raise ValueError("fault or incomplete board state at shutdown")


def current_pulse(history, count, duration):
    """Measure the 1 kHz board history, independent of SWD read latency."""
    if not history or count != duration or count != len(history):
        raise ValueError("incomplete board current pulse")
    return dict(
        frames_ms=count,
        # The history holds only the low signed 16 bits of unwrapped position.
        peak_travel_counts=max(abs((x[0] - history[0][0] + 32768) % 65536 - 32768) for x in history),
        peak_speed_cps=max(abs(x[1]) for x in history),
        peak_tracking_error_ma=max(abs(x[3] - x[2]) for x in history),
        mean_iq_ma=sum(x[3] for x in history) / count,
    )


def check_command(profile, mode, target, duration):
    outer = profile["outer"]
    motion_profile.pack_profile(profile)
    # Only the speed bench needs an uninterrupted full revolution.
    maximum = 15000 if mode == "velocity" else 5000
    minimum = 10 if mode == "current" else 100
    if not minimum <= duration <= min(maximum, outer["max_duration_ms"]):
        raise ValueError("duration outside bench limits")
    if duration > 5000 and (abs(target) < 1300 or abs(target) * duration > 24000000):
        raise ValueError("extended trial must stay within 24000 commanded counts")
    if duration > 5000 and (outer["max_current"] > 125 or profile["voltage_limit_mv"] > 400):
        raise ValueError("extended velocity trials require the 125 mA / 400 mV bench envelope")
    if mode == "haptic" and target != 0:
        raise ValueError("haptic mode captures current center, target must be zero")
    if mode == "current" and (
        abs(target) > min(CURRENT_TEST_MA, outer["max_current"]) or duration > CURRENT_TEST_MS
    ):
        raise ValueError(f"unloaded current pulse limited to ±{CURRENT_TEST_MA} mA and {CURRENT_TEST_MS} ms")
    if mode == "velocity" and abs(target) > min(4000, outer["max_speed"]):
        raise ValueError("velocity outside bench limits")
    if mode == "relative" and abs(target) > 4096:
        raise ValueError("relative travel exceeds 90 degrees")
    if mode == "position" and not outer["min_position"] <= target <= outer["max_position"]:
        raise ValueError("position outside installation range")
    if profile["phase_limit_ma"] > 150 or profile["residual_limit_ma"] > 30 or outer["lease_ms"] > 100:
        raise ValueError("profile exceeds MotionServo bench limits")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("profile", type=Path)
    p.add_argument("mode", choices=("current", "velocity", "position", "relative", "haptic"))
    p.add_argument("target", type=int)
    p.add_argument("--duration-ms", type=int, required=True)
    p.add_argument("--stop-file", type=Path, default=Path("stop.request"))
    p.add_argument("--stop-after-ms", type=int, default=0)
    p.add_argument("--drive", action="store_true")
    a = p.parse_args()
    image, layout, payload, original = motion_prepare.load_inputs(Path("manifest.json"), a.profile)
    profile = motion_profile.unpack_profile(payload)
    check_command(profile, a.mode, a.target, a.duration_ms)
    if a.stop_after_ms and not 0 < a.stop_after_ms < a.duration_ms:
        p.error("invalid early STOP interval")
    entries = {
        r[-1]: (int(r[0], 16), int(r[1], 16))
        for r in (line.split() for line in Path("symbols.txt").read_text().splitlines())
        if len(r) == 4
    }
    symbols = {name: entry[0] for name, entry in entries.items()}
    dq, dq_size = entries["servo_dq_snapshot"]
    if dq_size not in (16, 28) or not 0x20000000 <= dq <= 0x20005000 - dq_size:
        raise ValueError("invalid servo snapshot address")
    digest = hashlib.sha256(image).hexdigest()
    if not a.drive:
        emit("OFFLINE", dict(image=digest, mode=a.mode, target=a.target))
        return
    if a.stop_file.exists():
        raise InterruptedError("stop file already present")
    with motor_lab.connect() as probe:
        t = motion_stlink.StlinkMotionTransport(probe, image, layout)
        emit("INITIAL", t.verify())
        emit("IMAGE_SHA256", digest)
        if "servo_ssi_idle" in entries:
            from encoder_idle import idle, qualify

            try:
                emit("ENCODER_READY", qualify(t, Path("symbols.txt"), a.stop_file.exists))
            except (ValueError, InterruptedError) as error:
                emit("TRIAL_REJECTED", str(error))
                idle(t)
                emit("HIGHZ", True)
                raise
        client = t.client(encoderless=False)
        try:
            board = motion_prepare.prepare_verified(t, payload)
            emit("PREPARED", board)
            # In-memory approval applies only to the just-read-back installation.
            approval = json.loads(motion_prepare.approved_manifest_bytes(original, payload))
            readback = t.read(layout["installation"], len(payload))
            if approval["motion"]["profile_sha256"] != hashlib.sha256(readback).hexdigest():
                raise ValueError("installation digest mismatch")
            client.calibrated = approval["motion"]["commissioned"] is True
            first = client.report()
            if a.mode == "position" and abs(first["position"] - a.target) > 4096:
                raise ValueError("absolute move exceeds 90 degrees")
            if abs(first["speed"]) > 250:
                raise ValueError("shaft moving before command")
            emit("ORIGIN", first)
            started = time.monotonic()

            interrupted = False

            def cancelled():
                nonlocal interrupted
                interrupted = (
                    interrupted
                    or a.stop_file.exists()
                    or (a.stop_after_ms and (time.monotonic() - started) * 1000 >= a.stop_after_ms)
                )
                return interrupted

            def observe(r):
                if r["mode"] != motion_command.MODES[a.mode]:
                    return
                raw = t._read(dq, dq_size)
                d, q, valid, gen = struct.unpack_from("<iiiI", raw)
                detail = {}
                if dq_size == 28:
                    vd, vq, saturated = struct.unpack_from("<iii", raw, 16)
                    detail = dict(vd_mv=vd, vq_mv=vq, saturated=bool(saturated))
                sensor = struct.unpack("<8I", t.read(layout["sensor_report"], 32))
                if gen != r["snapshot_seq"] or sensor[:3] != (0x31534E45, 1, gen) or sensor[5] != 0:
                    raise ValueError("invalid sensor or d/q snapshot")
                emit(
                    "SAMPLE",
                    dict(
                        r,
                        id_ma=d,
                        iq_ma=q,
                        held=bool(valid),
                        index=0,
                        crc_ok=True,
                        raw_angle=sensor[3],
                        mg=sensor[4],
                        **detail,
                    ),
                )

            emit(
                "START",
                dict(mode=a.mode, target=a.target, index=0, duration_ms=a.duration_ms, epoch=time.time()),
            )
            result = client.execute(
                a.mode,
                a.target,
                a.duration_ms,
                session=0x53525631,
                seq=1,
                drive=True,
                on_report=observe,
                cancelled=cancelled,
            )
            if interrupted:
                emit("STOP_REQUESTED", True)
            else:
                emit("DONE", dict(result, index=0, trial_ms=int(1000 * (time.monotonic() - started))))
        finally:
            client.stop()
            time.sleep(0.05)
            final = client.report()
            emit("FINAL", {"motion": final})
            board = struct.unpack("<16I", t.read(layout["board_report"], 64))
            emit("BOARD", board)
            diagnostics = []
            for key, count in (
                ("motion_board_first_fault", 16),
                ("motion_pwm_callback_fault", 1),
                ("motion_adc_trip", 16),
            ):
                diagnostics.append(struct.unpack("<" + str(count) + "I", t._read(symbols[key], 4 * count)))
                emit(key, diagnostics[-1])
            if (
                t.word(0x40012C20)
                or t.word(0x40012C44) & 32768
                or t.word(0x4001080C) & 128
                or t.word(0x40010C0C) & 3
            ):
                raise RuntimeError("failed to confirm gate off")
            emit("HIGHZ", True)
            if final["runtime_fault"] and "sensor_report" in layout:
                sensor = struct.unpack("<8I", t.read(layout["sensor_report"], 32))
                if sensor[:3] == (0x31534E45, 1, final["snapshot_seq"]):
                    emit("FINAL_SENSOR", dict(mg=sensor[4], status=sensor[5], frame=sensor[7]))
            emit("SERVO", read_evidence(t))
            count = t.word(symbols["servo_history_count"])
            data = list(struct.iter_unpack("<4h", t._read(symbols["servo_history"], 256)))
            history = [data[i % 32] for i in range(max(0, count - 32), count)]
            emit("HISTORY", history)
        if a.mode == "current" and not interrupted:
            try:
                check_shutdown(final, board, diagnostics)
                emit("CURRENT_PULSE", current_pulse(history, count, a.duration_ms))
            except ValueError as error:
                emit("TRIAL_REJECTED", str(error))
                raise


if __name__ == "__main__":
    main()
