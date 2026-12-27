"""Slow-SWD client integration against the production C endpoint snapshot."""
import ctypes
from pathlib import Path
import sys
import unittest
import math

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
from motion_console import MotionClient
from motion_music import MotionMusicClient, compile_events, DONE, MOTION_MUSIC_MODE

LIB = None


class SlowSwDTransport:
    UPLOAD, REPORT, SNAPSHOT = 0x20000100, 0x20000200, 0x20000300

    def __init__(self):
        self.now = 0.0
        self.byte_ms = 0.0
        self.lib = LIB
        self.lib.snapshot_model_reset()
        self.u = self.lib.snapshot_model_buffer(0)
        self.r = self.lib.snapshot_model_buffer(1)
        self.s = self.lib.snapshot_model_buffer(2)
        self.mu = self.lib.snapshot_model_buffer(3)
        self.mr = self.lib.snapshot_model_buffer(4)
        self.layout = {"music_upload": self.mu, "music_report": self.mr,
                       "snapshot": self.s, "commissioned": True}
        self.verified = True
        self.reads = 0
        self.writes = []

    def _advance(self, byte_count=0):
        # Every SWD transfer costs 2 ms: 40 control frames at the 20 kHz loop.
        ms=max(2,math.ceil(2+self.byte_ms*byte_count))
        self.now += ms/1000
        self.lib.snapshot_model_tick(ms)

    def read(self, addr, size):
        if self.u <= addr <= self.u + 32 - size:
            data = ctypes.string_at(addr, size)
        elif self.r <= addr <= self.r + 64 - size:
            data = ctypes.string_at(addr, size)
        elif self.s <= addr <= self.s + 8 - size:
            data = ctypes.string_at(addr, size)
        elif self.mu <= addr <= self.mu + 104 - size:
            data = ctypes.string_at(addr, size)
        elif self.mr <= addr <= self.mr + 64 - size:
            data = ctypes.string_at(addr, size)
        else:
            raise ValueError("model read address")
        self.reads += 1
        self._advance(size)
        return data

    def write(self, addr, data):
        if not (self.u <= addr <= self.u + 32 - len(data) or
                self.s <= addr <= self.s + 8 - len(data) or
                self.mu <= addr <= self.mu + 104 - len(data)):
            raise ValueError("model write address")
        self.writes.append((addr, bytes(data)))
        ctypes.memmove(addr, data, len(data))
        self._advance(len(data))

    def sleep(self, seconds):
        ms = max(1, round(seconds * 1000))
        self.now += ms / 1000
        self.lib.snapshot_model_tick(ms)

    def client(self):
        return MotionClient(self, self.u, self.r, clock=lambda: self.now,
                            sleep=self.sleep, snapshot_addr=self.s, calibrated=True)


class NativeSnapshotClient(unittest.TestCase):
    def test_cancel_updates_music_state_and_disables_model_output(self):
        t,motion=self.transport()
        score=compile_events([(n*1200,800,440000,96) for n in range(48)])
        music=MotionMusicClient(t,t.layout,motion=motion,clock=lambda:t.now,sleep=t.sleep)
        started=[None];seen=[]
        def progress(m,s):
            seen.append((m,s))
            if m['mode']==MOTION_MUSIC_MODE and started[0] is None:started[0]=t.now
        result=music.play(score,30,session=88,on_report=progress,
                          cancelled=lambda:started[0] is not None and t.now-started[0]>=.15)
        self.assertEqual(result['mode'],0)
        self.assertEqual(seen[-1][1]['state'],4)
        self.assertLess(seen[-1][1]['consumed'],48)
        self.assertFalse(t.lib.snapshot_model_outputs_enabled())

    def transport(self):
        t = SlowSwDTransport()
        return t, t.client()

    def test_report_stays_frozen_while_20khz_endpoint_keeps_running(self):
        t, client = self.transport()
        first = client.report()
        frozen = ctypes.string_at(t.r, 64)
        frames = t.lib.snapshot_model_frames()
        t.lib.snapshot_model_tick(10)
        self.assertGreaterEqual(t.lib.snapshot_model_frames() - frames, 200)
        self.assertEqual(ctypes.string_at(t.r, 64), frozen)
        self.assertEqual(client.report()["snapshot_seq"], first["snapshot_seq"] + 2)

    def test_commands_complete_through_snapshot_transport_and_idle_disables_model_output(self):
        t, client = self.transport()
        for seq, (mode, target) in enumerate((("current", 10), ("velocity", 0), ("relative", 0)), 1):
            report = client.execute(mode, target, 100, session=51, seq=seq, drive=True)
            self.assertEqual((report["mode"], report["accepted"], report["motion_fault"], report["runtime_fault"]),
                             (0, seq, 0, 0))
            self.assertFalse(t.lib.snapshot_model_outputs_enabled())
        self.assertGreater(t.lib.snapshot_model_applies(), 0)
        self.assertGreaterEqual(t.lib.snapshot_model_frames(), 6000)

    def test_snapshot_control_words_are_real_endpoint_memory(self):
        t, client = self.transport()
        before_ack = struct_u32(t.read(t.s + 4, 4))
        client.report()
        request = struct_u32(ctypes.string_at(t.s, 4))
        ack = struct_u32(ctypes.string_at(t.s + 4, 4))
        self.assertEqual(request, (before_ack + 1) & 0xffffffff)
        self.assertEqual(ack, request)

    def test_music_stream_uses_real_c_mailbox_snapshot(self):
        t, motion = self.transport()
        rows = [(index * 1200, 800, (330000, 440000, 550000)[index % 3], 20)
                for index in range(32)]
        score = compile_events(rows)
        self.assertEqual(score["total"], 32)
        music = MotionMusicClient(t, t.layout, motion=motion,
                                  clock=lambda: t.now, sleep=t.sleep)
        seen = []
        result = music.play(score, 30, session=51,
                            on_report=lambda m, s: seen.append((m, s)))
        done = seen[-1][1]
        self.assertEqual((done["state"], done["consumed"], done["total"]),
                         (DONE, 32, 32))
        self.assertTrue(any(m["mode"] == MOTION_MUSIC_MODE for m, _ in seen))
        self.assertGreater(t.lib.snapshot_model_applies(), 0)
        self.assertFalse(t.lib.snapshot_model_outputs_enabled())

    def test_music_with_size_dependent_slow_debug_transfers_and_replays(self):
        t,motion=self.transport()
        # Approximate 100 kbit/s with 16 protocol bits/byte and 2 ms USB cost.
        # This is a transfer-time model, not a measured probe throughput.
        t.byte_ms=.16
        score=compile_events([(n*1200,800,440000,96) for n in range(48)])
        music=MotionMusicClient(t,t.layout,motion=motion,clock=lambda:t.now,sleep=t.sleep)
        result=music.play(score,30,session=77)
        self.assertEqual(result['mode'],0)
        self.assertEqual(music._music_state['consumed'],48)
        self.assertEqual(music._music_state['state'],DONE)
        self.assertFalse(t.lib.snapshot_model_outputs_enabled())
        self.assertEqual(result["mode"], 0)
        first_motion_seq = result["seq"]
        heartbeat_beats = [struct_u32(data) for addr, data in t.writes
                           if addr == t.u + 24]
        self.assertGreater(len(heartbeat_beats), 2)
        self.assertEqual(heartbeat_beats, sorted(heartbeat_beats))

        replay_result = music.play(score, 30, session=77)
        self.assertEqual(replay_result["mode"], 0)
        self.assertEqual(replay_result["seq"], first_motion_seq + 1)
        self.assertFalse(t.lib.snapshot_model_outputs_enabled())


def struct_u32(data):
    return int.from_bytes(data, "little")


if __name__ == "__main__":
    LIB = ctypes.CDLL(str(Path(sys.argv.pop(1)).resolve()))
    LIB.snapshot_model_buffer.argtypes = [ctypes.c_uint]
    LIB.snapshot_model_buffer.restype = ctypes.c_void_p
    LIB.snapshot_model_tick.argtypes = [ctypes.c_uint]
    LIB.snapshot_model_frames.restype = ctypes.c_uint32
    LIB.snapshot_model_applies.restype = ctypes.c_uint32
    LIB.snapshot_model_outputs_enabled.restype = ctypes.c_bool
    unittest.main()
