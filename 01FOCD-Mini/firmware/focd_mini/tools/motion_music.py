"""Compile and stream local event scores through the commissioned motion ABI."""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import secrets
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import motion_command
import motion_stlink
import replay
from motion_console import CAP_REAL, MotionError

COMMIT = 0x3143554D
REPORT_MAGIC = 0x3153554D
ABI = 1
UPLOAD_BYTES = 104
REPORT_BYTES = 64
MAX_BATCH = 4
MAX_EVENTS = 8192
MAX_END_TICK = 11_999_400
MAX_BUDGET = 508
PLAYING = 2
DONE = 3
STOPPED = 4
FAULT = 5
MOTION_MUSIC_MODE = 5
REPORT_FIELDS = ("magic abi generation state fault session seq loaded consumed total "
                 "end_tick tick budget capacity peak_ma reserved").split()


class MusicError(RuntimeError):
    """Score or target protocol error."""


def fnv1a_words(words: tuple[int, ...] | list[int]) -> int:
    value = 2166136261
    for word in words:
        if type(word) is not int or not 0 <= word <= 0xFFFFFFFF:
            raise ValueError("packet words must be uint32")
        for shift in (0, 8, 16, 24):
            value = ((value ^ ((word >> shift) & 0xFF)) * 16777619) & 0xFFFFFFFF
    return value


def upload_packet(*, session: int, seq: int, op: int, first: int, count: int,
                  total: int, end_tick: int, budget: int,
                  events: list[tuple[int, int, int, int]] | tuple[tuple[int, int, int, int], ...] = ()) -> bytes:
    """Encode one 104-byte packet; the returned packet is uncommitted."""
    if (not 0 < session <= 0xFFFFFFFF or not 0 <= seq <= 0xFFFFFFFF or
            op not in (1, 2) or not 0 <= first <= MAX_EVENTS or
            not 0 <= count <= MAX_BATCH or not 1 <= total <= MAX_EVENTS or
            not 2 <= end_tick <= MAX_END_TICK or not 127 <= budget <= MAX_BUDGET):
        raise ValueError("invalid music packet metadata")
    if op == 1 and (first != 0 or count != 0 or events):
        raise ValueError("INIT requires first/count zero and no events")
    if op == 2 and (count == 0 or len(events) != count or first + count > total):
        raise ValueError("APPEND event count or range is invalid")
    if op == 1 and total < 1:
        raise ValueError("INIT requires at least one event")
    if len(events) > MAX_BATCH:
        raise ValueError("music batches contain at most four events")
    slots: list[int] = []
    for event in events:
        if len(event) != 4 or any(type(x) is not int or not 0 <= x <= 0xFFFFFFFF for x in event):
            raise ValueError("event words must be four uint32 values")
        slots.extend(event)
    slots.extend([0] * (16 - len(slots)))
    words = [0, session, seq, op, first, count, total, end_tick, budget, 0, *slots]
    words[9] = fnv1a_words(words[1:9] + words[10:])
    return struct.pack("<26I", *words)


def unpack_music_report(raw: bytes) -> dict:
    if len(raw) != REPORT_BYTES:
        raise MusicError("music report must be exactly 64 bytes")
    words = struct.unpack("<16I", raw)
    result = dict(zip(REPORT_FIELDS, words))
    if result["magic"] != REPORT_MAGIC or result["abi"] != ABI:
        raise MusicError("music report magic or ABI mismatch")
    if result["generation"] & 1:
        raise MusicError("music report generation is odd")
    if (result['state'] not in range(6) or result["capacity"] != 16 or result['total']>MAX_EVENTS or
            result["loaded"] > result["total"] or result["consumed"] > result["loaded"] or
            result['loaded']-result['consumed']>result['capacity']):
        raise MusicError("music report counters are invalid")
    return result


def compile_events(rows, reduce: bool = False) -> dict:
    """Validate and compile normalized (tick, duration, mHz, velocity) rows."""
    events = replay.prepare(rows, reduce)
    if len(events) > MAX_EVENTS:
        raise ValueError(f"event limit is {MAX_EVENTS}")
    end_tick = max(start + duration for start, duration, _, _ in events)
    if end_tick > MAX_END_TICK:
        raise ValueError(f"score end tick exceeds {MAX_END_TICK}")
    active: list[tuple[int, int]] = []
    budget = 127
    for start, duration, _, velocity in events:
        active = [(end, vel) for end, vel in active if end > start]
        active.append((start + duration, velocity))
        budget = max(budget, sum(vel for _, vel in active))
    if budget > MAX_BUDGET:
        raise ValueError("score current budget exceeds 508")
    duration_ms = (end_tick + 19) // 20 + 10 + 20
    if duration_ms > 600000:
        raise ValueError("score plus 10 ms tail and 20 ms scheduling pad exceeds command limit")
    return {"abi": ABI, "clock_hz": 20000, "events": [list(event) for event in events],
            "total": len(events), "end_tick": end_tick, "budget": budget,
            "duration_ms": duration_ms, "omitted": len(rows) - len(events)}


def load_score(path, reduce=False):
    """Read the user's local score or a previously compiled local JSON file."""
    path=Path(path)
    if path.suffix.lower()!='.json':
        return compile_events(replay.read_events(path),reduce)
    if path.stat().st_size>2*1024*1024:
        raise MusicError('compiled score exceeds 2 MiB')
    source=json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(source,dict) or not isinstance(source.get('events'),list):
        raise MusicError('invalid compiled score')
    checked=compile_events(source['events'])
    if any(source.get(key)!=checked[key] for key in ('abi','clock_hz','total','end_tick','budget','duration_ms')):
        raise MusicError('compiled score metadata mismatch')
    omitted=source.get('omitted',0)
    if type(omitted) is not int or omitted<0:raise MusicError('invalid omitted event count')
    checked['omitted']=omitted
    return checked


class MotionMusicClient:
    """Serializes music queue writes and motion heartbeats over one transport."""
    def __init__(self, transport, layout: dict, *, motion=None,
                 clock=time.monotonic, sleep=time.sleep,mode_name='music'):
        self.transport, self.layout = transport, layout
        self.motion = motion if motion is not None else transport.client()
        self.clock, self.sleep = clock, sleep
        for key in ("music_upload", "music_report", "snapshot"):
            if type(layout.get(key)) is not int:
                raise MusicError(f"manifest lacks {key} address")
        if not getattr(transport, "verified", False):
            raise MusicError("verified transport is required")
        self.active = False
        if mode_name not in ('music','stator_music','rotating_music'):raise MusicError('invalid music frame')
        self.mode_name=mode_name
        self.mode_id=motion_command.MODES[mode_name]
        self._music_state = None

    def _heartbeat(self):
        if self.active:
            self.motion.heartbeat()

    def _io(self, operation, *args):
        self._heartbeat()
        result = operation(*args)
        self._heartbeat()
        return result

    def _read_report(self, motion=None) -> tuple[dict, dict]:
        if motion is None:
            motion = self._io(self.motion.report)
        raw = self._io(self.transport.read, self.layout["music_report"], REPORT_BYTES)
        music = unpack_music_report(raw)
        if music["generation"] != motion["snapshot_seq"]:
            raise MusicError("motion and music report generations differ")
        if music["fault"] or music["state"] == FAULT:
            raise MusicError(f"music target fault {music['fault']}")
        self._music_state = music
        return motion, music

    def _upload(self, packet: bytes, expected_loaded: int, *, wait_ack: bool = True) -> dict:
        if len(packet) != UPLOAD_BYTES:
            raise MusicError("music upload packet must be exactly 104 bytes")
        address = self.layout["music_upload"]
        self._io(self.transport.write, address, packet)
        readback = self._io(self.transport.read, address, UPLOAD_BYTES)
        if readback != packet:
            raise MusicError("music packet readback mismatch; commit withheld")
        self._io(self.transport.write, address, struct.pack("<I", COMMIT))
        if not wait_ack:
            return self._music_state or {}
        deadline = self.clock() + 0.5
        for _ in range(100):
            _, report = self._read_report()
            if report["state"] == STOPPED:
                raise MusicError("board stopped during score upload, inspect the final board report")
            seq = struct.unpack_from("<I", packet, 8)[0]
            session=struct.unpack_from('<I',packet,4)[0]
            if report["seq"] == seq and report['session']==session and report["loaded"] == expected_loaded:
                return report
            if self.clock() >= deadline:
                break
            self.sleep(0.005)
        raise MusicError("music queue packet acknowledgement timed out")

    def _push(self, events, metadata, report, *, wait_ack=True):
        loaded = report["loaded"]
        free = report["capacity"] - (loaded - report["consumed"])
        count = min(MAX_BATCH, free, len(events) - loaded)
        if count <= 0:
            return report
        batch = [tuple(row) for row in events[loaded:loaded + count]]
        packet = upload_packet(session=metadata["session"], seq=metadata["next_seq"],
                               op=2, first=loaded, count=count, total=metadata["total"],
                               end_tick=metadata["end_tick"], budget=metadata["budget"], events=batch)
        updated = self._upload(packet, loaded + count, wait_ack=wait_ack)
        metadata["next_seq"] = (metadata["next_seq"] + 1) & 0xFFFFFFFF
        return updated

    def play(self, compiled: dict, peak_ma: int, *, session: int | None = None,
             cancelled=None, on_report=None) -> dict:
        if not isinstance(compiled, dict) or not compiled.get("events"):
            raise MusicError("compiled score is empty")
        if type(peak_ma) is not int or not 1 <= peak_ma <= 120:
            raise MusicError("peak current must be in 1..120 mA")
        if self.mode_name=='music' and not getattr(self.transport, "layout", {}).get("commissioned") is True:
            raise MusicError("manifest must be commissioned")
        events = [tuple(row) for row in compiled["events"]]
        # Revalidate data handed across the compile/live API boundary.
        verified = compile_events(events)
        if any(verified[key]!=compiled.get(key) for key in ('total','end_tick','budget','duration_ms','abi','clock_hz')):
            raise MusicError("compiled score metadata mismatch")
        motion = None
        execute_started = False
        try:
            motion, music = self._read_report()
            if motion["mode"] or motion["motion_fault"] or motion["runtime_fault"]:
                raise MusicError("motion target must be idle and fault-free")
            required=CAP_REAL if self.mode_name=='music' else 4
            if not (motion["capabilities"] & required):
                raise MusicError("target lacks real-output capability")
            if motion["session"] and music["session"] and motion["session"] != music["session"]:
                raise MusicError("motion and music sessions differ")
            chosen_session = (session if session is not None else
                              motion["session"] or music["session"] or secrets.randbits(32) or 1)
            if type(chosen_session) is not int or not 0 < chosen_session <= 0xFFFFFFFF:
                raise MusicError("invalid session")
            if any(value and value!=chosen_session for value in (motion['session'],music['session'])):
                raise MusicError('requested session differs from the active installation session')
            init_seq = ((music["seq"] + 1)&0xffffffff) if music["session"] else 1
            metadata = {"session": chosen_session, "next_seq": init_seq,
                        "total": compiled["total"], "end_tick": compiled["end_tick"],
                        "budget": compiled["budget"]}
            init = upload_packet(session=chosen_session, seq=init_seq, op=1,
                                 first=0, count=0, total=metadata["total"],
                                 end_tick=metadata["end_tick"], budget=metadata["budget"])
            music = self._upload(init, 0)
            metadata["next_seq"] = (init_seq + 1) & 0xFFFFFFFF
            # Prefill the queue before START; it must never begin empty.
            while music["loaded"] < min(16, metadata["total"]):
                if cancelled is not None and cancelled():
                    self.motion.stop()
                    return self.motion.report()
                music = self._push(events, metadata, music)
            if self.mode_name=='rotating_music':
                # Wait in Hi-Z for the rotor to settle after the phase probe.
                # Firmware independently rechecks the live speed at admission.
                stable=0
                for _ in range(20):
                    if cancelled is not None and cancelled():
                        self.motion.stop()
                        return self.motion.report()
                    sample=self.motion.report()
                    if sample["mode"] or sample["motion_fault"] or sample["runtime_fault"]:
                        raise MusicError("fault or competing run before rotation")
                    stable=stable+1 if abs(sample["speed"])<=128 else 0
                    if stable>=3:break
                    self.sleep(.025)
                else:raise MusicError("encoder speed did not settle before rotation")
            command_seq = ((motion["seq"] + 1) & 0xFFFFFFFF) if motion["accepted"] else 1
            self.active = True
            cancel_seen = False

            def check_cancelled():
                nonlocal cancel_seen
                cancel_seen = cancel_seen or (cancelled is not None and bool(cancelled()))
                return cancel_seen

            def pump(report):
                nonlocal music
                if report["mode"] != self.mode_id:
                    if on_report is not None:
                        on_report(report, music)
                    return
                if check_cancelled():
                    return
                # The motion callback already holds an acknowledged snapshot.
                # Music belongs to that same generation until the next request.
                motion_now, current = self._read_report(report)
                if check_cancelled():
                    return
                free=current["capacity"]-(current["loaded"]-current["consumed"])
                remaining=current["total"]-current["loaded"]
                if current["state"] in (PLAYING, 1) and remaining and free>=min(remaining,MAX_BATCH):
                    music = self._push(events, metadata, current)
                else:
                    music = current
                if on_report is not None:
                    on_report(motion_now, current)

            execute_started = True
            result = self.motion.execute(self.mode_name, peak_ma, compiled["duration_ms"],
                                         session=chosen_session, seq=command_seq, drive=True,
                                         cancelled=check_cancelled if cancelled is not None else None,
                                         on_report=pump)
            if cancel_seen:
                self.active=False
                final_motion,final_music=self._read_report()
                if on_report is not None:on_report(final_motion,final_music)
                return final_motion
            self.active = False
            final_motion, final_music = self._read_report()
            if (final_music["state"] != DONE or final_music["consumed"] != final_music["total"]
                    or final_music["tick"] != final_music["end_tick"] or final_music["reserved"]):
                raise MusicError("motion stopped before every queued event was consumed")
            if on_report is not None:
                on_report(final_motion,final_music)
            return final_motion
        except BaseException:
            if not execute_started:
                try:
                    self.motion.stop()
                except BaseException:
                    pass
            raise
        finally:
            self.active = False


def _write_compiled(path: Path, score: dict) -> None:
    with path.open("x", encoding="utf-8", newline="\n") as output:
        json.dump(score, output, indent=2)
        output.write("\n")


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="local MusicXML, MIDI, or normalized event CSV")
    parser.add_argument("--output", type=Path, help="write compiled score JSON (offline default)")
    parser.add_argument("--check-score", action="store_true", help="validate and print score metadata offline")
    parser.add_argument("--reduce", action="store_true", help="omit excess simultaneous note attacks")
    parser.add_argument("--manifest", type=Path, help="commissioned motion image manifest")
    parser.add_argument("--play", action="store_true", help="connect and play through commissioned motion ABI")
    parser.add_argument("--peak-ma", type=int, help="requested positive peak, 1..120 mA")
    args = parser.parse_args(argv)
    try:
        score = load_score(args.input,args.reduce)
        if not args.play:
            if not args.check_score and args.output is None:
                parser.error("offline mode requires --check-score or --output")
            if args.output:
                _write_compiled(args.output, score)
            print(json.dumps({key: score[key] for key in ("total", "end_tick", "budget", "duration_ms", "omitted")}, indent=2))
            return 0
        if not args.manifest or args.peak_ma is None:
            parser.error("--play requires --manifest and --peak-ma")
        image, layout = motion_stlink.load_manifest(args.manifest)
        if layout.get("commissioned") is not True:
            raise MusicError("manifest must be commissioned before live play")
        # File validation completes before any device connection.
        import motor_lab
        with motor_lab.connect() as probe:
            transport = motion_stlink.StlinkMotionTransport(probe, image, layout)
            transport.verify()
            result = MotionMusicClient(transport, layout).play(score, args.peak_ma)
        print(json.dumps({"motion": result}, indent=2))
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, csv.Error, MusicError, MotionError,
            motion_stlink.MotionError) as exc:
        print(f"motion_music: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
