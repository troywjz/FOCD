"""Explicit encoderless electrical control over a verified Mini motion image.

All motion here is open-loop stator excitation. Reports contain no mechanical
position or measured rotor speed.
"""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import secrets
import struct
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
import motion_stlink
import motor_lab
from motion_console import MotionError

MAGIC = 0x314C504F
ABI = 1
REPORT_BYTES = 64
MATRIX_BYTES = 72
CAP_ENCODERLESS = 4
MOL1 = 0x314C4F4D
MODES = {"openloop": 6, "stator_music": 7, "current_probe": 8}

class EncoderlessError(RuntimeError):
    pass

def unpack_report(raw: bytes) -> dict:
    if len(raw) != REPORT_BYTES:
        raise EncoderlessError("encoderless report must be exactly 64 bytes")
    w = struct.unpack("<16I", raw)
    r = dict(zip(("magic abi generation state fault qualified polarity order_packed counter phase electrical_mhz target_ma probe_stage peak_ma primary_min_ma primary_max_ma".split()), w))
    r["phase"] = struct.unpack_from("<i", raw, 36)[0]
    r["electrical_mhz"] = struct.unpack_from("<i", raw, 40)[0]
    r['polarity']=struct.unpack_from('<i',raw,24)[0]
    if r["magic"] != MAGIC or r["abi"] != ABI:
        raise EncoderlessError("encoderless report magic or ABI mismatch")
    if r["generation"] & 1:
        raise EncoderlessError("encoderless report generation is odd")
    if r["state"] not in range(7) or r["fault"] > 8 or r["qualified"] not in (0, 1):
        raise EncoderlessError("encoderless report fields are invalid")
    if r['polarity'] not in (-1,0,1) or r["order_packed"] & 0xFF000000:
        raise EncoderlessError("encoderless phase mapping is invalid")
    if not 0<=r['phase']<=65535:raise EncoderlessError('invalid commanded electrical phase')
    return r

def encode_jog(ehz: float, ma: int, duration_ms: int) -> int:
    if isinstance(ehz, bool) or not isinstance(ehz, (int, float)) or not 0.001 <= abs(ehz) <= 2:
        raise ValueError("electrical frequency must be signed and 0.001..2 Hz")
    if type(ma) is not int or not 1 <= ma <= 100:
        raise ValueError("current target must be an integer in 1..100 mA")
    if type(duration_ms) is not int or not 500 <= duration_ms <= 3000:
        raise ValueError("duration must be 500..3000 ms")
    mhz = int(round(abs(ehz) * 1000))
    if not 1 <= mhz <= 2000:
        raise ValueError("rounded electrical frequency must be 1..2000 mHz")
    value = (ma << 16) | mhz
    return -value if ehz < 0 else value

def _current_target(mv: int) -> int:
    if type(mv) is not int or not 100 <= mv <= 200:
        raise ValueError("probe voltage must be 100..200 mV")
    return mv

class EncoderlessClient:
    """Board protocol over an injected, verified ST-LINK transport."""
    def __init__(self, transport, layout: dict, *, clock=time.monotonic, sleep=time.sleep):
        self.transport, self.layout, self.clock, self.sleep = transport, layout, clock, sleep
        self.motion = transport.client()
        for key in ("board_report", "encoderless_report", "encoderless_matrix"):
            if type(layout.get(key)) is not int:
                raise EncoderlessError(f"manifest lacks {key} address")
        if not getattr(transport, "verified", False):
            raise EncoderlessError("verified transport is required")

    def read_report(self) -> dict:
        motion = self.motion.report()  # requests and acknowledges the shared snapshot
        enc = unpack_report(self.transport.read(self.layout["encoderless_report"], REPORT_BYTES))
        matrix_raw = self.transport.read(self.layout["encoderless_matrix"], MATRIX_BYTES)
        if len(matrix_raw) != MATRIX_BYTES:
            raise EncoderlessError("encoderless matrix must be exactly 72 bytes")
        matrix = list(struct.unpack("<18i", matrix_raw))
        if enc["generation"] != motion.get("snapshot_seq"):
            raise EncoderlessError("motion and encoderless snapshot generations differ")
        return {"motion": motion, "encoderless": enc, "matrix": matrix,
                "mechanical_feedback": False}

    def prepare(self, timeout=2.0) -> dict:
        if not 0 < timeout <= 2:
            raise ValueError("preparation timeout must be in (0, 2] seconds")
        board_addr = self.layout["board_report"]
        raw = self.transport.read(board_addr, 64)
        if len(raw) != 64:
            raise EncoderlessError("board report must be exactly 64 bytes")
        w = struct.unpack("<16I", raw)
        if w[0] != 1 or w[1] or w[2] != 0 or w[3] or w[15]:
            raise EncoderlessError("board must start at ABI 1 IDLE, fault-free and high-Z")
        motion = self.motion.report()
        if motion.get("mode") != 0 or motion.get("motion_fault") or motion.get("runtime_fault") or motion.get("capabilities", 0) != 0:
            raise EncoderlessError("motion endpoint must be idle, fault-free and disabled")
        attempted = False
        try:
            attempted = True
            self.transport.write(board_addr + 4, struct.pack("<I", MOL1))
            deadline = self.clock() + timeout
            for _ in range(201):
                board = struct.unpack("<16I", self.transport.read(board_addr, 64))
                if board[0] != 1 or board[2] not in range(7):
                    raise EncoderlessError("board report ABI or state changed")
                if board[3] or board[15] or board[2] == 6:
                    raise EncoderlessError(f"board preparation fault {board[3]}/{board[15]}")
                if board[2] == 5:
                    raise EncoderlessError("board stopped before ACTIVE")
                if board[2] == 4:
                    motion = self.motion.report()
                    if motion.get("mode") or motion.get("motion_fault") or motion.get("runtime_fault") or not (motion.get("capabilities", 0) & CAP_ENCODERLESS):
                        raise EncoderlessError("ACTIVE board lacks idle CAP_ENCODERLESS report")
                    final=self.read_report()
                    current=final['motion']
                    if current.get('runtime_fault') or current.get('motion_fault') or not current.get('capabilities',0)&CAP_ENCODERLESS:
                        raise EncoderlessError('board faulted while reading preparation snapshot')
                    return final
                if self.clock() >= deadline:
                    break
                self.sleep(min(.010, max(0, deadline-self.clock())))
            raise EncoderlessError("board did not reach ACTIVE within 2 seconds")
        except BaseException:
            if attempted:
                try: self.motion.stop()
                except BaseException: pass
            raise

    def probe(self, *, session: int, seq: int, voltage_mv=150) -> dict:
        target = _current_target(voltage_mv)
        result = self.motion.execute("current_probe", target, 200, session=session, seq=seq, drive=True)
        report = self.read_report()
        if report["encoderless"]["qualified"] != 1 or report["encoderless"]["fault"] != 0:
            raise EncoderlessError("probe did not qualify phase mapping; inspect raw matrix and fault")
        report["command_result"] = result
        return report

    def jog(self, *, session: int, seq: int, ehz=.5, ma=80, duration_ms=1500) -> dict:
        target = encode_jog(ehz, ma, duration_ms)
        if not self.read_report()['encoderless']['qualified']:
            raise EncoderlessError('electrical current response must be qualified before jogging')
        result = self.motion.execute("openloop", target, duration_ms, session=session, seq=seq, drive=True)
        report = self.read_report()
        report["command_result"] = result
        report["command"] = {"electrical_hz": ehz, "current_ma": ma, "duration_ms": duration_ms}
        return report

    def tone(self, *, session: int, seq: int) -> dict:
        from motion_music import MotionMusicClient, compile_events
        compiled = compile_events([(0, 16000, 440000, 96)])
        report = self.read_report()
        if report["encoderless"]["qualified"] != 1:
            raise EncoderlessError("electrical phase mapping must be qualified before tone")
        result = MotionMusicClient(self.transport, self.layout, motion=self.motion,
                                   mode_name="stator_music").play(compiled, 30, session=session)
        out = self.read_report()
        out["command_result"] = result
        return out

    def stop(self) -> dict:
        self.motion.stop()
        for _ in range(20):
            state = self.read_report()
            if state["motion"].get("mode") == 0:
                return state
            self.sleep(.010)
        raise EncoderlessError("target did not acknowledge stop")

def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("manifest", type=Path)
    p.add_argument("action", choices=("prepare", "status", "probe", "jog", "tone", "music", "stop"))
    p.add_argument("--drive", action="store_true")
    p.add_argument("--check-files", action="store_true")
    p.add_argument("--ehz", type=float, default=.5)
    p.add_argument("--ma", type=int, default=80)
    p.add_argument("--duration-ms", type=int, default=1500)
    p.add_argument("--voltage-mv", type=int, default=150)
    p.add_argument("--score", type=Path)
    p.add_argument("--reduce", action="store_true")
    a = p.parse_args(argv)
    try:
        active = a.action in ("probe", "jog", "tone", "music")
        if a.drive != active:
            raise ValueError("explicit --drive is required for probe, jog, tone and music only")
        if a.action == "jog": encode_jog(a.ehz, a.ma, a.duration_ms)
        if a.action == "probe": _current_target(a.voltage_mv)
        if a.action == "music" and a.score is None: raise ValueError("music requires --score")
        score=None
        if a.action=='music':
            if not 1<=a.ma<=100:raise ValueError('stator music current must be 1..100 mA')
            score=compile_events_local(a.score,a.reduce)
        image, layout = motion_stlink.load_manifest(a.manifest)
        required = {"encoderless_report", "encoderless_matrix", "encoderless_abi"}
        if not required.issubset(layout) or layout["encoderless_abi"] != ABI:
            raise EncoderlessError("manifest lacks encoderless report ABI")
        if a.check_files:
            print("Encoderless image, interface and command inputs checked offline. No hardware accessed.")
            return 0
        with motor_lab.connect() as probe:
            transport = motion_stlink.StlinkMotionTransport(probe, image, layout)
            transport.verify()
            client = EncoderlessClient(transport, layout)
            if a.action == "prepare": result = client.prepare()
            elif a.action == "status": result = client.read_report()
            elif a.action == "stop": result = client.stop()
            else:
                state = client.motion.report()
                session = state["session"] or secrets.randbits(32) or 1
                seq = ((state["seq"] + 1) & 0xffffffff) if state["accepted"] else 1
                if a.action == "probe": result = client.probe(session=session, seq=seq, voltage_mv=a.voltage_mv)
                elif a.action == "jog": result = client.jog(session=session, seq=seq, ehz=a.ehz, ma=a.ma, duration_ms=a.duration_ms)
                elif a.action == "tone":result=client.tone(session=session,seq=seq)
                else:
                    from motion_music import MotionMusicClient, load_score
                    if not client.read_report()["encoderless"]["qualified"]: raise EncoderlessError("electrical phase mapping must be qualified before music")
                    result = MotionMusicClient(transport, layout, motion=client.motion, mode_name="stator_music").play(score, a.ma, session=session)
                    result = {"motion": result, "mechanical_feedback": False}
        print(json.dumps(result, ensure_ascii=False, indent=2))
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError, ValueError, EncoderlessError, MotionError, motion_stlink.MotionError, motor_lab.LabError) as exc:
        print(f"encoderless_control: {exc}", file=sys.stderr)
        return 1

def compile_events_local(path, reduce):
    from motion_music import load_score
    return load_score(path, reduce)

if __name__ == "__main__": raise SystemExit(main())


