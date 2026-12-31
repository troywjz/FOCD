"""Offline-first MotionClient for an upper-layer verified target manifest."""
from __future__ import annotations

import argparse
import json
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import motion_command

STATE_MAGIC = 0x314E544D
ABI = 1
COMMIT = 0x314F544D
CAP_REAL = 1
CAP_SIM = 2
FIELDS = ("magic abi snapshot_seq mode motion_fault runtime_fault position speed iq target "
          "session seq accepted rejected elapsed_ms capabilities").split()


class MotionError(RuntimeError):
    pass


class MotionClient:
    """Uses an injected read/write transport; never discovers devices itself."""
    def __init__(self, transport, upload_addr, state_addr, *, clock=time.monotonic,
                 sleep=time.sleep, calibrated=False, demo=False, snapshot_addr=None,encoderless=False):
        self.transport, self.upload_addr, self.state_addr = transport, upload_addr, state_addr
        self.clock, self.sleep, self.calibrated, self.demo = clock, sleep, calibrated, demo
        self.snapshot_addr = snapshot_addr
        self._last_seq = None
        self._heartbeat_value = 0
        self._snapshot_lease = None
        self.encoderless=encoderless

    def report(self):
        if self.snapshot_addr is not None:
            return self._snapshot_report()
        for _ in range(3):
            before = self.transport.read(self.state_addr + 8, 4)
            data = self.transport.read(self.state_addr, 64)
            after = self.transport.read(self.state_addr + 8, 4)
            if len(before) != 4 or len(data) != 64 or len(after) != 4:
                raise MotionError("state report must be exactly 64 bytes")
            first, words, last = struct.unpack("<I", before)[0], struct.unpack("<16I", data), struct.unpack("<I", after)[0]
            if first == words[2] == last and first % 2 == 0:
                result = dict(zip(FIELDS, words))
                result["position"], result["speed"], result["iq"], result["target"] = struct.unpack_from("<4i", data, 24)
                if result["magic"] != STATE_MAGIC or result["abi"] != ABI:
                    raise MotionError("state report magic or ABI mismatch")
                return result
        raise MotionError("unstable seqlock state report after 3 attempts")

    def _snapshot_report(self):
        base = self.snapshot_addr
        next_renew = self.clock() + 0.020

        def service_lease():
            nonlocal next_renew
            if self._snapshot_lease is None or self.clock() < next_renew:
                return
            deadline, cancelled = self._snapshot_lease
            if cancelled is not None and cancelled():
                raise InterruptedError("STOP during snapshot")
            if self.clock() < deadline:
                self.heartbeat()
                next_renew = self.clock() + 0.020

        ack_data = self.transport.read(base + 4, 4)
        if len(ack_data) != 4:
            raise MotionError("snapshot acknowledgement must be exactly 4 bytes")
        request = (struct.unpack("<I", ack_data)[0] + 1) & 0xffffffff
        self.transport.write(base, struct.pack("<I", request))
        service_lease()
        for _ in range(20):
            ack_data = self.transport.read(base + 4, 4)
            if len(ack_data) != 4:
                raise MotionError("snapshot acknowledgement must be exactly 4 bytes")
            ack = struct.unpack("<I", ack_data)[0]
            if ack == request:
                break
            if ack != ((request - 1) & 0xffffffff):
                raise MotionError("competing snapshot request")
            service_lease()
            self.sleep(0.005)
        else:
            raise MotionError("snapshot request timed out")
        service_lease()
        data = self.transport.read(self.state_addr, 64)
        if len(data) != 64:
            raise MotionError("state report must be exactly 64 bytes")
        service_lease()
        words = struct.unpack("<16I", data)
        request_after = self.transport.read(base, 4)
        ack_after = self.transport.read(base + 4, 4)
        if len(request_after) != 4 or len(ack_after) != 4:
            raise MotionError("snapshot control word must be exactly 4 bytes")
        if struct.unpack("<I", request_after)[0] != request or struct.unpack("<I", ack_after)[0] != request:
            raise MotionError("competing snapshot request")
        result = dict(zip(FIELDS, words))
        result["position"], result["speed"], result["iq"], result["target"] = struct.unpack_from("<4i", data, 24)
        if result["magic"] != STATE_MAGIC or result["abi"] != ABI:
            raise MotionError("state report magic or ABI mismatch")
        if result["snapshot_seq"] & 1:
            raise MotionError("state report generation is odd")
        return result

    def heartbeat(self):
        """Write the next uint32 heartbeat for an active, caller-owned command."""
        self._heartbeat_value = (self._heartbeat_value + 1) & 0xffffffff
        self.transport.write(self.upload_addr + 24, struct.pack("<I", self._heartbeat_value))
        return self._heartbeat_value

    def _stop_once(self):
        try:
            self.transport.write(self.upload_addr, motion_command.packet("stop", 0, 1, 1, 0))
        except Exception:
            pass

    def stop(self):
        self.transport.write(self.upload_addr, motion_command.packet("stop", 0, 1, 1, 0))

    def execute(self, mode, target, duration_ms, *, session, seq, drive=False,
                cancelled=None, on_report=None):
        if mode not in motion_command.MODES:
            raise MotionError("invalid mode")
        if mode == "stop":
            self.stop()
            return self.report()
        if not 0 < session < 2**32 or not 0 <= seq < 2**32:
            raise MotionError("invalid session or sequence")
        if self._last_seq is not None and seq != ((self._last_seq + 1) & 0xffffffff):
            raise MotionError("sequence must increment by one")
        stop_sent = False
        try:
            before = self.report()
            if before["motion_fault"] or before["runtime_fault"] or before["mode"]:
                raise MotionError("target must be idle and free of latched faults")
            if before["session"] and before["session"] != session:
                raise MotionError("session mismatch")
            if before["accepted"] and seq != ((before["seq"]+1)&0xffffffff):
                raise MotionError("target sequence mismatch")
            caps = before["capabilities"]
            if drive:
                if mode in ('openloop','stator_music','rotating_music','current_probe','align','voltage_openloop'):
                    if not caps&4 or not self.encoderless:
                        raise MotionError('commanded-frame output requires encoderless capability')
                elif not (caps & CAP_REAL) or not self.calibrated:
                    raise MotionError("real output requires capability bit0 and calibrated configuration")
            elif not (caps & CAP_SIM):
                raise MotionError("non-drive command requires capability bit1")
            if on_report is not None:
                on_report(before)
            if cancelled is not None and cancelled():
                self.stop()
                return self.report()
            payload = bytearray(motion_command.packet(mode, target, duration_ms, session, seq))
            # Initial heartbeat is part of the read-back verified 32-byte payload.
            self._heartbeat_value = 1
            struct.pack_into("<I", payload, 24, self._heartbeat_value)
            self.transport.write(self.upload_addr, bytes(payload))
            if self.transport.read(self.upload_addr, 32) != bytes(payload):
                raise MotionError("mailbox payload readback mismatch")
            self.transport.write(self.upload_addr, struct.pack("<I", COMMIT))
            self._last_seq = seq
            deadline, next_beat = self.clock() + duration_ms / 1000, self.clock()
            if mode in ("rotating_music", "stator_music"):
                # The foreground mixer can delay a coherent snapshot. Renew
                # only for our committed command, including its upload ACKs.
                self._snapshot_lease = (deadline, cancelled)
            acked = False
            interrupted = False
            while self.clock() < deadline:
                if cancelled is not None and cancelled():
                    interrupted = True
                    break
                now = self.clock()
                if now >= next_beat:
                    self.heartbeat()
                    next_beat = now + 0.020
                report = self.report()
                if on_report is not None:
                    # SWD snapshots and observer reads share one worker.
                    # Renew between these bounded I/O stages so their total
                    # latency cannot consume the board's 100 ms lease.
                    observing_active=(report['mode'] and not report['motion_fault'] and not report['runtime_fault'])
                    if observing_active:self.heartbeat()
                    on_report(report)
                    if observing_active:self.heartbeat()
                if report["motion_fault"] or report["runtime_fault"]:
                    raise MotionError(f"target fault {report['motion_fault']}/{report['runtime_fault']}")
                if report["accepted"] != before["accepted"] and report["session"] != session:
                    raise MotionError("target session changed")
                if (report["seq"] == seq and report["accepted"] != before["accepted"] and
                        report["mode"] == motion_command.MODES[mode]):
                    acked = True
                # A short, board-timed current pulse can finish between SWD
                # snapshots. Require a fresh, matching command receipt.
                if (mode == "current" and duration_ms <= 20 and report["mode"] == 0
                        and report["session"] == session and report["seq"] == seq
                        and report["target"] == target and report["rejected"] == before["rejected"]
                        and report["accepted"] == ((before["accepted"] + 1) & 0xffffffff)):
                    acked = True
                    break
                self.sleep(min(0.010, max(0, deadline-self.clock())))
            if not acked and not interrupted:
                raise MotionError("command was not acknowledged")
            self._snapshot_lease = None
            self._stop_once()
            stop_sent = True
            for _ in range(10):
                report = self.report()
                if report["motion_fault"] or report["runtime_fault"]:
                    raise MotionError("target stopped with a latched fault")
                if report["mode"] == 0:
                    if on_report is not None:
                        on_report(report)
                    return report
                self.sleep(0.010)
            raise MotionError("target did not return to idle after stop")
        except BaseException:
            self._snapshot_lease = None
            if not stop_sent:
                self._stop_once()
            raise


class DemoTransport:
    """Pure in-memory simulation, capability bit1 only."""
    def __init__(self):
        self.upload = bytearray(32)
        self.words = [STATE_MAGIC, ABI, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, CAP_SIM]

    def read(self, addr, n):
        if addr == 0x20000108 and n == 4:
            return struct.pack("<I", self.words[2])
        if addr == 0x20000000 and n == 32:
            return bytes(self.upload)
        if addr == 0x20000100 and n == 64:
            return struct.pack("<16I", *(word & 0xffffffff for word in self.words))
        raise MotionError("demo transport address mismatch")

    def write(self, addr, data):
        if addr == 0x20000000:
            if len(data) == 32:
                self.upload[:] = data
            elif len(data) == 4 and struct.unpack("<I", data)[0] == COMMIT:
                sess, seq, mode, target, dur, _, _ = struct.unpack_from("<7I", self.upload, 4)
                self.words[3], self.words[9], self.words[10], self.words[11] = mode, target, sess, seq
                self.words[12] += 1
                self.words[14] = dur
                self.words[2] += 2
            elif len(data) == 4 and struct.unpack("<I", data)[0] == 0x504F5453:
                self.words[3] = 0
            elif len(data) == 4:
                self.upload[24:28] = data
        elif addr == 0x20000018 and len(data) == 4:
            self.upload[24:28] = data
        else:
            raise MotionError("demo transport address mismatch")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--demo", action="store_true", help="运行纯内存模拟，不连接设备")
    p.add_argument("mode", choices=("current", "velocity", "position", "relative"))
    p.add_argument("target", type=int)
    p.add_argument("--duration-ms", type=int, default=500)
    a = p.parse_args(argv)
    if not a.demo:
        p.error("真实连接尚未集成；本工具当前只接受 --demo")
    client = MotionClient(DemoTransport(), 0x20000000, 0x20000100, demo=True)
    result = client.execute(a.mode, a.target, a.duration_ms, session=1, seq=1)
    print(json.dumps({"demo": True, "report": result}, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
