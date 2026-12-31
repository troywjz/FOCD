import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import motion_console as mc
import motion_command


class FakeClock:
    def __init__(self):
        self.t = 0.0
        self.cancel = False

    def now(self):
        return self.t

    def sleep(self, dt):
        if self.cancel:
            raise KeyboardInterrupt()
        self.t += dt


class FakeTransport:
    U, S = 0x1000, 0x2000

    def __init__(self, caps=mc.CAP_SIM):
        self.upload = bytearray(32)
        self.words = [mc.STATE_MAGIC, mc.ABI, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, caps]
        self.writes = []
        self.corrupt_readback = False
        self.raise_read = False
        self.unstable = False

    def read(self, addr, n):
        if self.raise_read:
            raise OSError("offline")
        if addr == self.U and n == 32:
            result = bytes(self.upload)
            if self.corrupt_readback:
                return result[:-1] + bytes([result[-1] ^ 1])
            return result
        if addr == self.S + 8 and n == 4:
            generation = self.words[2] + (1 if self.unstable else 0)
            return struct.pack("<I", generation)
        if addr == self.S and n == 64:
            words = self.words.copy()
            if self.unstable:
                words[2] += 1
            return struct.pack("<16I", *(word & 0xffffffff for word in words))
        raise AssertionError("unexpected probe/address")

    def write(self, addr, data):
        self.writes.append((addr, bytes(data)))
        if addr == self.U and len(data) == 32:
            self.upload[:] = data
        elif addr == self.U and data == struct.pack("<I", mc.COMMIT):
            sess, seq, mode = struct.unpack_from("<3I", self.upload, 4)
            target = struct.unpack_from("<i", self.upload, 16)[0]
            dur, heartbeat, check = struct.unpack_from("<3I", self.upload, 20)
            self.assert_packet(sess, seq, mode, target, dur, check)
            self.words[3], self.words[9], self.words[10], self.words[11] = mode, target, sess, seq
            self.words[12] += 1
            self.words[14] = dur
        elif addr == self.U and data == b"STOP":
            self.words[3] = 0
        elif addr == self.U + 24 and len(data) == 4:
            self.upload[24:28] = data
        else:
            raise AssertionError("unexpected write/address")

    @staticmethod
    def assert_packet(sess, seq, mode, target, dur, check):
        expected = motion_command.packet({v: k for k, v in motion_command.MODES.items()}[mode],
                                         target, dur, sess, seq)
        assert struct.unpack_from("<I", expected, 28)[0] == check


class SnapshotTransport(FakeTransport):
    R = 0x3000

    def __init__(self, caps=mc.CAP_SIM):
        super().__init__(caps)
        self.request = self.ack = 0
        self.auto_ack = True
        self.compete = False
        self.frames = 0

    def read(self, addr, n):
        if addr == self.R and n == 4:
            return struct.pack("<I", self.request)
        if addr == self.R + 4 and n == 4:
            return struct.pack("<I", self.ack)
        if addr == self.S and n == 64:
            # Model the 20 kHz publisher changing live RAM on every SWD transfer.
            self.frames += 1
            self.words[2] = (self.words[2] + 2) & 0xffffffff
            return struct.pack("<16I", *(word & 0xffffffff for word in self.words))
        return super().read(addr, n)

    def write(self, addr, data):
        if addr == self.R and len(data) == 4:
            self.request = struct.unpack("<I", data)[0]
            if self.auto_ack:
                self.ack = ((self.request + 1) & 0xffffffff) if self.compete else self.request
            return
        super().write(addr, data)

class MotionConsoleTests(unittest.TestCase):
    def test_current_pulse_finished_between_snapshots(self):
        for valid in (True,False):
            client,t,clock=self.make()
            write=t.write
            def pulse(addr,data):
                write(addr,data)
                if addr==t.U and data==struct.pack("<I",mc.COMMIT):
                    t.words[3]=0
                    if not valid:t.words[9]+=1
            t.write=pulse
            if valid:
                self.assertEqual(client.execute("current",10,20,session=1,seq=1)["mode"],0)
            else:
                with self.assertRaises(mc.MotionError):
                    client.execute("current",10,20,session=1,seq=1)
            self.assertIn((t.U,b"STOP"),t.writes)

    def make(self, caps=mc.CAP_SIM, **kwargs):
        clock = FakeClock()
        transport = FakeTransport(caps)
        return mc.MotionClient(transport, transport.U, transport.S, clock=clock.now,
                               sleep=clock.sleep, calibrated=kwargs.get("calibrated", False)), transport, clock

    def make_snapshot(self):
        clock = FakeClock()
        transport = SnapshotTransport()
        return mc.MotionClient(transport, transport.U, transport.S, clock=clock.now,
                               sleep=clock.sleep, snapshot_addr=transport.R), transport, clock

    def test_recital_snapshot_renewal_is_bounded_and_cancellable(self):
        c, t, clock = self.make_snapshot()
        t.auto_ack = False
        c._snapshot_lease = (0.050, None)
        with self.assertRaisesRegex(mc.MotionError, "timed out"):
            c.report()
        self.assertEqual([addr for addr, _ in t.writes], [t.U + 24] * 2)
        c._snapshot_lease = (clock.t + .100, lambda: True)
        with self.assertRaises(InterruptedError):
            c.report()
        self.assertEqual(len(t.writes), 2)

    def test_recital_renews_during_slow_acknowledged_read(self):
        c, t, clock = self.make_snapshot()
        read = t.read
        def slow_read(addr, n):
            if addr == t.S:
                clock.sleep(0.035)
            return read(addr, n)
        t.read = slow_read
        c._snapshot_lease = (0.100, None)
        c.report()
        self.assertEqual([addr for addr, _ in t.writes], [t.U + 24])
        c._snapshot_lease = (0.100, lambda: True)
        with self.assertRaises(InterruptedError):
            c.report()
        self.assertEqual(len(t.writes), 1)

    def test_all_motion_modes_submit_ack_and_stop(self):
        for mode in ("current", "velocity", "position", "relative"):
            with self.subTest(mode=mode):
                c, t, clock = self.make()
                result = c.execute(mode, -25, 40, session=17, seq=8)
                self.assertEqual(result["seq"], 8)
                self.assertEqual(result["target"], -25)
                self.assertGreaterEqual(clock.t, .040)
                self.assertEqual(t.writes[0][0], t.U)
                self.assertEqual(struct.unpack("<I", t.writes[1][1])[0], mc.COMMIT)
                self.assertEqual(t.writes[-1][1], b"STOP")

    def test_sequence_is_consecutive_and_first_sequence_is_arbitrary(self):
        c, _, _ = self.make()
        c.execute("current", 1, 10, session=1, seq=77)
        with self.assertRaises(mc.MotionError):
            c.execute("current", 1, 10, session=1, seq=79)

    def test_payload_corruption_stops_and_does_not_commit(self):
        c, t, _ = self.make()
        t.corrupt_readback = True
        with self.assertRaisesRegex(mc.MotionError, "readback"):
            c.execute("position", 2, 20, session=1, seq=1)
        self.assertEqual(t.writes[-1][1], b"STOP")
        self.assertFalse(any(data == struct.pack("<I", mc.COMMIT) for _, data in t.writes))

    def test_capability_gates_and_calibration(self):
        c, t, _ = self.make(caps=mc.CAP_REAL, calibrated=True)
        with self.assertRaisesRegex(mc.MotionError, "bit1"):
            c.execute("current", 1, 10, session=1, seq=1)
        c, t, _ = self.make(caps=mc.CAP_REAL)
        with self.assertRaisesRegex(mc.MotionError, "calibrated"):
            c.execute("current", 1, 10, session=1, seq=1, drive=True)
        c, t, _ = self.make(caps=mc.CAP_REAL, calibrated=True)
        c.execute("current", 1, 10, session=1, seq=1, drive=True)
        c, t, _ = self.make(caps=mc.CAP_SIM | mc.CAP_REAL, calibrated=True)
        c.execute("current", 1, 10, session=1, seq=1)

    def test_unstable_report_is_bounded(self):
        c, t, _ = self.make()
        t.unstable = True
        with self.assertRaisesRegex(mc.MotionError, "3 attempts"):
            c.report()

    def test_read_loss_sends_stop_once_without_retry(self):
        c, t, _ = self.make()
        t.raise_read = True
        with self.assertRaises(OSError):
            c.execute("current", 1, 10, session=1, seq=1)
        self.assertEqual([data for _, data in t.writes], [b"STOP"])

    def test_cancel_sends_stop_once(self):
        c, t, clock = self.make()
        clock.cancel = True
        with self.assertRaises(KeyboardInterrupt):
            c.execute("relative", 10, 100, session=1, seq=1)
        self.assertEqual(t.writes[-1][1], b"STOP")
        self.assertEqual(sum(data == b"STOP" for _, data in t.writes), 1)

    def test_stop_needs_no_capability(self):
        c, t, _ = self.make(caps=0)
        c.stop()
        self.assertEqual(t.writes, [(t.U, b"STOP")])

    def test_panel_cancel_keeps_one_writer_and_waits_for_idle(self):
        c, t, clock = self.make()
        reports=[]
        result=c.execute("velocity",20,500,session=1,seq=1,
                         cancelled=lambda:clock.t>=.020,on_report=reports.append)
        self.assertEqual(result["mode"],0)
        self.assertLess(clock.t,.050)
        self.assertTrue(any(r["mode"] for r in reports))
        self.assertEqual(reports[-1]["mode"],0)
        self.assertEqual(sum(data==b"STOP" for _,data in t.writes),1)

    def test_cancel_before_upload_does_not_commit_motion(self):
        c,t,_=self.make()
        result=c.execute("current",20,500,session=1,seq=1,cancelled=lambda:True)
        self.assertEqual(result["mode"],0)
        self.assertEqual(t.writes,[(t.U,b"STOP")])

    def test_callback_failure_requests_shutdown(self):
        c,t,_=self.make()
        def broken(report):
            if report["mode"]:raise ValueError("display receiver failed")
        with self.assertRaisesRegex(ValueError,"display receiver"):
            c.execute("current",20,500,session=1,seq=1,on_report=broken)
        self.assertEqual(t.writes[-1][1],b"STOP")
        self.assertEqual(sum(data==b"STOP" for _,data in t.writes),1)

    def test_snapshot_report_freezes_and_reads_at_wrap(self):
        c, t, _ = self.make_snapshot()
        t.ack = 0xffffffff
        result = c.report()
        self.assertEqual(result["magic"], mc.STATE_MAGIC)
        self.assertEqual(t.request, 0)
        self.assertEqual(t.ack, 0)
        self.assertEqual(t.frames, 1)

    def test_snapshot_timeout_is_bounded(self):
        c, t, clock = self.make_snapshot()
        t.auto_ack = False
        with self.assertRaisesRegex(mc.MotionError, "timed out"):
            c.report()
        self.assertAlmostEqual(clock.t, .100)
        self.assertEqual(t.frames, 0)

    def test_snapshot_rejects_competing_ack_bad_magic_odd_generation_and_short_read(self):
        c, t, _ = self.make_snapshot()
        t.compete = True
        with self.assertRaisesRegex(mc.MotionError, "competing"):
            c.report()
        t.compete = False
        t.words[0] = 0
        with self.assertRaisesRegex(mc.MotionError, "magic or ABI"):
            c.report()
        t.words[0], t.words[2] = mc.STATE_MAGIC, 3
        with self.assertRaisesRegex(mc.MotionError, "odd"):
            c.report()

        class ShortReport(SnapshotTransport):
            def read(self, addr, n):
                if addr == self.S and n == 64:
                    return b"short"
                return super().read(addr, n)
        short = ShortReport()
        client = mc.MotionClient(short, short.U, short.S, snapshot_addr=short.R)
        with self.assertRaisesRegex(mc.MotionError, "exactly 64"):
            client.report()

    def test_snapshot_report_failure_sends_one_stop_during_execute(self):
        c, t, _ = self.make_snapshot()
        t.compete = True
        with self.assertRaisesRegex(mc.MotionError, "competing"):
            c.execute("current", 1, 10, session=1, seq=1)
        self.assertEqual(sum(data == b"STOP" for _, data in t.writes), 1)

    def test_heartbeat_counter_is_monotonic_and_wraps(self):
        c, t, _ = self.make_snapshot()
        c._heartbeat_value = 0xfffffffe
        self.assertEqual(c.heartbeat(), 0xffffffff)
        self.assertEqual(c.heartbeat(), 0)
        self.assertEqual(c.heartbeat(), 1)
        self.assertEqual([struct.unpack("<I", data)[0] for _, data in t.writes],
                         [0xffffffff, 0, 1])

    def test_heartbeat_separates_slow_snapshot_and_observer_io(self):
        c,t,clock=self.make();beats=[]
        read,write=t.read,t.write
        def slow_read(addr,n):
            if addr==t.S and n==64:clock.sleep(.060)
            return read(addr,n)
        def record_write(addr,data):
            if addr==t.U+24:beats.append(clock.t)
            return write(addr,data)
        t.read,t.write=slow_read,record_write
        def observe(report):
            if report['mode']:clock.sleep(.060)
        c.execute('velocity',100,500,session=1,seq=1,on_report=observe)
        self.assertGreater(len(beats),5)
        self.assertLessEqual(max(b-a for a,b in zip(beats,beats[1:])),.071)


if __name__ == "__main__":
    unittest.main()
