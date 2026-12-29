import struct
import sys
import unittest
import json
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import motion_music as mm
from motion_console import CAP_REAL


def independent_fnv(words):
    value = 2166136261
    for word in words:
        for byte in struct.pack("<I", word):
            value = ((value ^ byte) * 16777619) & 0xFFFFFFFF
    return value


def packed_report(state):
    return struct.pack("<16I", *(state[k] for k in mm.REPORT_FIELDS))


class FakeTransport:
    U, R = 0x3000, 0x4000

    def __init__(self, events_total=0, corrupt=False):
        self.verified = True
        self.layout = {"music_upload": self.U, "music_report": self.R,
                       "snapshot": 0x5000, "commissioned": True}
        self.upload = bytearray(mm.UPLOAD_BYTES)
        self.corrupt, self.events_total = corrupt, events_total
        self.writes = []
        self.committed = []
        self.music = dict(zip(mm.REPORT_FIELDS, [
            mm.REPORT_MAGIC, 1, 0, 0, 0, 77, 0, 0, 0,
            events_total, 0, 0, 127, 16, 0, 0]))
        self.motion = None

    def read(self, addr, size):
        if addr == self.U and size == mm.UPLOAD_BYTES:
            raw = bytes(self.upload)
            if self.corrupt:
                self.corrupt = False
                return raw[:-1] + bytes([raw[-1] ^ 1])
            return raw
        if addr == self.R and size == mm.REPORT_BYTES:
            return packed_report(self.music)
        raise AssertionError((hex(addr), size))

    def write(self, addr, data):
        data = bytes(data)
        self.writes.append((addr, data))
        if addr != self.U:
            raise AssertionError((hex(addr), data))
        if len(data) == mm.UPLOAD_BYTES:
            self.upload[:] = data
            return
        if len(data) != 4 or struct.unpack("<I", data)[0] != mm.COMMIT:
            raise AssertionError((hex(addr), data))
        words = list(struct.unpack("<26I", self.upload))
        self.committed.append(bytes(self.upload))
        assert words[0] == 0
        assert words[9] == independent_fnv(words[1:9] + words[10:])
        self.music["session"], self.music["seq"] = words[1], words[2]
        if words[3] == 1:
            self.music.update(state=1, fault=0, loaded=0, consumed=0,
                              total=words[6], end_tick=words[7], budget=words[8])
        else:
            assert words[4] == self.music["loaded"]
            assert 1 <= words[5] <= mm.MAX_BATCH
            self.music["loaded"] += words[5]


class FakeMotion:
    def __init__(self, transport, caps=CAP_REAL):
        self.transport = transport
        self.transport.motion = self
        self.heartbeats = 0
        self.stops = 0
        self.words = {"mode": 0, "motion_fault": 0, "runtime_fault": 0,
                      "session": 0, "seq": 0, "accepted": 0,
                      "capabilities": caps, "snapshot_seq": 0}

    def report(self):
        self.words["snapshot_seq"] += 2
        self.transport.music["generation"] = self.words["snapshot_seq"]
        return dict(self.words)

    def heartbeat(self):
        self.heartbeats += 1

    def stop(self):
        self.stops += 1
        self.words["mode"] = 0

    def execute(self, mode, target, duration_ms, *, session, seq, drive,
                cancelled=None, on_report=None):
        assert (mode, target, drive) == ("music", 100, True)
        assert duration_ms >= 30
        if on_report:
            on_report(dict(self.words))  # PRECHECK must not issue a heartbeat.
        if cancelled and cancelled():
            self.stop()
            return dict(self.words)
        self.words.update(mode=5, session=session, seq=seq, accepted=1)
        total = self.transport.music["total"]
        for consumed in range(1, total + 1):
            if cancelled and cancelled():
                self.stop()
                return dict(self.words)
            self.transport.music.update(state=2, consumed=consumed,
                                        tick=min(self.transport.music["end_tick"], consumed * 10))
            if on_report:
                on_report(dict(self.words))
        self.transport.music.update(state=3, consumed=total, loaded=total,
                                    tick=self.transport.music["end_tick"])
        self.words["mode"] = 0
        return dict(self.words)


def sample_rows(count=1):
    return [(i * 100, 80, 440000 + i, 70) for i in range(count)]


class MotionMusicHostTests(unittest.TestCase):
    def test_saved_score_and_metadata_are_revalidated(self):
        score=mm.compile_events(sample_rows(3))
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'score.json';path.write_text(json.dumps(score),encoding='utf-8')
            self.assertEqual(mm.load_score(path),score)
            for key in ('budget','end_tick','total','duration_ms'):
                broken=dict(score);broken[key]+=1
                path.write_text(json.dumps(broken),encoding='utf-8')
                with self.assertRaises(mm.MusicError):mm.load_score(path)
    def test_packet_offsets_check_and_zero_unused_slots(self):
        event = (11, 23, 440000, 99)
        raw = mm.upload_packet(session=0x11223344, seq=3, op=2, first=7,
                               count=1, total=10, end_tick=400, budget=254,
                               events=[event])
        self.assertEqual(len(raw), 104)
        words = struct.unpack("<26I", raw)
        self.assertEqual(words[:10], (0, 0x11223344, 3, 2, 7, 1, 10, 400, 254,
                                      independent_fnv(list(words[1:9] + words[10:]))))
        self.assertEqual(words[10:14], event)
        self.assertEqual(words[14:], (0,) * 12)

    def test_compile_budget_end_and_duration(self):
        rows = [(0, 20, 440000, 80), (0, 30, 660000, 100), (31, 2, 550000, 30)]
        score = mm.compile_events(rows)
        self.assertEqual(score["budget"], 180)
        self.assertEqual(score["end_tick"], 33)
        self.assertEqual(score["duration_ms"], 32)
        with self.assertRaises(ValueError):
            mm.compile_events([(0, 2, 440000, 1)] * 5)

    def test_stream_batches_in_order_and_interleaves_heartbeats(self):
        rows = sample_rows(23)
        score = mm.compile_events(rows)
        transport = FakeTransport(events_total=len(rows))
        motion = FakeMotion(transport)
        client = mm.MotionMusicClient(transport, transport.layout, motion=motion)
        result = client.play(score, 100)
        self.assertEqual(result["mode"], 0)
        self.assertEqual([struct.unpack_from("<I", packet, 16)[0]
                          for packet in transport.committed],
                         [0, 0, 4, 8, 12, 16, 20])
        self.assertEqual(sum(struct.unpack_from("<I", p, 5 * 4)[0]
                             for p in transport.committed[1:]), 23)
        self.assertEqual(transport.music["consumed"], 23)
        self.assertGreater(motion.heartbeats, 0)
        self.assertFalse(client.active)

    def test_bad_readback_withholds_commit_and_requests_stop(self):
        score = mm.compile_events(sample_rows(1))
        transport = FakeTransport(events_total=1, corrupt=True)
        motion = FakeMotion(transport)
        client = mm.MotionMusicClient(transport, transport.layout, motion=motion)
        with self.assertRaisesRegex(mm.MusicError, "readback"):
            client.play(score, 100)
        self.assertEqual(transport.committed, [])
        self.assertEqual(motion.stops, 1)

    def test_missing_real_capability_stops_before_upload(self):
        score = mm.compile_events(sample_rows(1))
        transport = FakeTransport(events_total=1)
        motion = FakeMotion(transport, caps=0)
        client = mm.MotionMusicClient(transport, transport.layout, motion=motion)
        with self.assertRaisesRegex(mm.MusicError, "capability"):
            client.play(score, 100)
        self.assertFalse(transport.committed)
        self.assertEqual(motion.stops, 1)

    def test_cancellation_requests_stop_and_returns(self):
        score = mm.compile_events(sample_rows(3))
        transport = FakeTransport(events_total=3)
        motion = FakeMotion(transport)
        client = mm.MotionMusicClient(transport, transport.layout, motion=motion)
        result = client.play(score, 100, cancelled=lambda: True)
        self.assertEqual(result["mode"], 0)
        self.assertEqual(motion.stops, 1)


if __name__ == "__main__":
    unittest.main()
