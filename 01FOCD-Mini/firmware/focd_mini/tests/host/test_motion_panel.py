"""Desktop panel logic tests; all transport and worker interactions are fake."""
from pathlib import Path
import queue
import sys
import threading
import time
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import motion_panel as panel


class FakeClient:
    def __init__(self, outcome=None): self.outcome = outcome; self.stop_calls = 0
    def stop(self): self.stop_calls += 1
    def report(self): return {"mode": 0, "capabilities": 0}
    def execute(self, mode, target, duration, **kwargs):
        kwargs["on_report"]({"position": target, "capabilities": 1})
        if self.outcome: raise self.outcome
        return {"mode": mode, "target": target}


class FakeTransport:
    def __init__(self, report, client=None):
        self.verified = True
        self.report_value = report
        self._client = client or FakeClient()
    def verify(self): return dict(self.report_value)
    def client(self): return self._client


class MotionPanelTests(unittest.TestCase):
    def test_validation_matches_packet_bounds(self):
        self.assertEqual(panel.validate_command("relative", "-23", "60000"), (-23, 60000))
        for args in (("stop", "0", "2"), ("velocity", "x", "2"),
                     ("current", str(2**31), "2"), ("position", "1", "0"),
                     ("position", "1", "60001")):
            with self.subTest(args=args), self.assertRaises(ValueError):
                panel.validate_command(*args)

    def test_music_validation_uses_peak_only_and_ignores_manual_duration(self):
        self.assertEqual(panel.validate_command("music", "30", "duration is ignored"), (30, 0))
        for peak in ("0", "121", "nope"):
            with self.subTest(peak=peak), self.assertRaises(ValueError):
                panel.validate_command("music", peak, "500")

    def test_drive_policy_checks_commissioning_verification_caps_and_faults(self):
        good = {"capabilities": 1, "motion_fault": 0, "runtime_fault": 0}
        t = FakeTransport(good)
        self.assertTrue(panel.drive_eligible({"commissioned": True}, t, good)[0])
        for layout, transport, report in (
                ({"commissioned": False}, t, good),
                ({"commissioned": True}, type("T", (), {"verified": False})(), good),
                ({"commissioned": True}, t, {**good, "capabilities": 2}),
                ({"commissioned": True}, t, {**good, "motion_fault": 1})):
            self.assertFalse(panel.drive_eligible(layout, transport, report)[0])

    def test_controller_rejects_uncommissioned_before_execute_and_status_is_allowed(self):
        report = {"capabilities": 2, "motion_fault": 0, "runtime_fault": 0, "accepted": 0, "seq": 0, "session": 0}
        transport = FakeTransport(report)
        class Context:
            def __enter__(self): return object()
            def __exit__(self, *_): pass
        c = panel.MotionPanelController("unused", connect_fn=Context,
                         transport_factory=lambda *_: transport)
        with patch.object(panel.motion_stlink, "load_manifest", return_value=(b"image", {"commissioned": False})):
            self.assertEqual(c.run("status", 0, 0, drive=False)["capabilities"], 2)
            with self.assertRaises(panel.motion_stlink.MotionError):
                c.run("velocity", 5, 10, drive=True)

    def test_music_score_loads_before_connect_and_streams_through_verified_motion_client(self):
        report = {"capabilities": 1, "motion_fault": 0, "runtime_fault": 0,
                  "accepted": 0, "seq": 0, "session": 0}
        layout = {"commissioned": True}
        transport = FakeTransport(report)
        transport.layout = layout
        order = []

        class Context:
            def __enter__(self): order.append("connect"); return object()
            def __exit__(self, *_): pass

        instances = []
        class MusicClient:
            def __init__(self, actual_transport, actual_layout, *, motion):
                self.args = (actual_transport, actual_layout, motion)
                instances.append(self)
            def play(self, score, peak, *, cancelled, on_report):
                self.args += (score, peak, cancelled)
                on_report({"mode": 5, "position": 3}, {"state": 2, "consumed": 4, "total": 8})
                return {"mode": 0, "seq": 2}

        score = {"events": [(0, 20, 440000, 20)],"omitted":48}
        c = panel.MotionPanelController("unused", connect_fn=Context,
                         transport_factory=lambda *_: transport)
        def load(path,reduce=False):
            order.append(("load", str(path),reduce))
            return score
        reports = []
        cancelled = lambda: False
        with patch.object(panel.motion_stlink, "load_manifest", return_value=(b"image", layout)), \
             patch.object(panel.motion_music, "load_score", side_effect=load), \
             patch.object(panel.motion_music, "MotionMusicClient", MusicClient):
            result = c.run("music", 30, 0, drive=True, score_path="song.csv",
                           cancelled=cancelled, on_report=reports.append,reduce_score=True)
        self.assertEqual(order, [("load", "song.csv",True), "connect"])
        self.assertEqual(result, {"mode": 0, "seq": 2})
        self.assertEqual(instances[0].args[:5], (transport, layout, transport._client, score, 30))
        self.assertIs(instances[0].args[5], cancelled)
        self.assertEqual(reports[-1]["music"], {"state": 2, "consumed": 4, "total": 8})
        self.assertEqual(reports[-1]['arrangement_omitted'],48)
        self.assertEqual(len(reports), 2)

    def test_music_parse_failure_happens_before_connect(self):
        connected = []
        class Context:
            def __enter__(self): connected.append(True); return object()
            def __exit__(self, *_): pass
        c = panel.MotionPanelController("unused", connect_fn=Context)
        with patch.object(panel.motion_music, "load_score", side_effect=ValueError("bad score")):
            with self.assertRaisesRegex(ValueError, "bad score"):
                c.run("music", 20, 0, drive=True, score_path="bad.musicxml")
        self.assertEqual(connected, [])

    def test_stop_works_without_motion_capability_and_times_out_safely(self):
        report = {"capabilities": 0, "motion_fault": 0, "runtime_fault": 0,
                  "accepted": 0, "seq": 0, "session": 0, "mode": 1}
        client = FakeClient()
        transport = FakeTransport(report, client)
        class Context:
            def __enter__(self): return object()
            def __exit__(self, *_): pass
        c = panel.MotionPanelController("unused", connect_fn=Context,
                         transport_factory=lambda *_: transport)
        with patch.object(panel.motion_stlink, "load_manifest", return_value=(b"image", {"commissioned": False})):
            self.assertEqual(c.run("stop", 0, 0, drive=False)["mode"], 0)
            self.assertEqual(client.stop_calls, 1)
            client.report = lambda: {"mode": 1}
            with patch.object(panel.time, "sleep"):
                with self.assertRaisesRegex(panel.motion_stlink.MotionError, "200 毫秒"):
                    c.run("stop", 0, 0, drive=False)
            self.assertEqual(client.stop_calls, 2)

    def test_single_worker_stop_callbacks_queue_and_exception_cleanup(self):
        events = queue.Queue()
        runner = panel.MotionJobRunner(events)
        entered, release = threading.Event(), threading.Event()
        def job(cancelled, on_report):
            entered.set()
            on_report({"position": 7})
            while not cancelled():
                release.wait(.01)
            return "cancelled"
        self.assertTrue(runner.start(job))
        self.assertTrue(entered.wait(1))
        self.assertFalse(runner.start(lambda *_: None))
        self.assertTrue(runner.request_stop())
        deadline = time.monotonic() + 1
        while not runner.finished() and time.monotonic() < deadline: time.sleep(.005)
        kinds = []
        while not events.empty(): kinds.append(events.get_nowait()[0])
        self.assertIn("report", kinds)
        self.assertIn("done", kinds)
        self.assertEqual(kinds[-1], "idle")
        self.assertTrue(runner.finished())

        self.assertTrue(runner.start(lambda *_: (_ for _ in ()).throw(RuntimeError("boom"))))
        deadline = time.monotonic() + 1
        while not runner.finished() and time.monotonic() < deadline: time.sleep(.005)
        errors = []
        while not events.empty(): errors.append(events.get_nowait())
        self.assertTrue(any(kind == "error" and "boom" in value for kind, value in errors))
        self.assertEqual(errors[-1][0], "idle")

    def test_close_requests_cancellation_then_poll_waits_for_worker(self):
        class FakeRunner:
            busy = True
            def __init__(self): self.stopped = False
            def request_stop(self): self.stopped = True; return True
        class Root:
            def __init__(self): self.destroyed = False
            def destroy(self): self.destroyed = True
            def after(self, *_): pass
        class Status:
            def set(self, _): pass
        obj = panel.MotionPanel.__new__(panel.MotionPanel)
        obj.root, obj.runner, obj.closing, obj.status = Root(), FakeRunner(), False, Status()
        obj.close()
        self.assertTrue(obj.closing)
        self.assertTrue(obj.runner.stopped)
        self.assertFalse(obj.root.destroyed)

    def test_close_poll_keeps_window_until_worker_exits(self):
        class FakeRunner:
            events = queue.Queue()
            done = False
            def finished(self): return self.done
        class Root:
            destroyed = False
            def destroy(self): self.destroyed = True
            def after(self, *_): pass
        class Status:
            value = ""
            def set(self, value): self.value = value
        obj = panel.MotionPanel.__new__(panel.MotionPanel)
        obj.root, obj.runner, obj.closing, obj.status = Root(), FakeRunner(), True, Status()
        obj._poll()
        self.assertFalse(obj.root.destroyed)
        self.assertIn("等待", obj.status.value)
        obj.runner.done = True
        obj._poll()
        self.assertTrue(obj.root.destroyed)

    def test_closing_rejects_new_operations(self):
        obj=panel.MotionPanel.__new__(panel.MotionPanel)
        obj.closing=True
        self.assertIsNone(obj._start('velocity',10,500,True))

    def test_hidden_window_initializes_without_probe_access(self):
        try:
            root=panel.tk.Tk()
        except panel.tk.TclError as exc:
            self.skipTest(str(exc))
        root.withdraw()
        try:
            with patch.object(panel.motor_lab,'connect') as connect:
                view=panel.MotionPanel(root,'unused_offline_manifest.json')
                root.update_idletasks()
                connect.assert_not_called()
                frame=root.winfo_children()[0]
                cells=[child.grid_info() for child in frame.winfo_children()]
                self.assertEqual({int(c['column']) for c in cells if int(c['row'])==6},set(range(5)))
                view.mode.set('relative')
                self.assertIn('16384',view.unit_hint.get())
                view.mode.set('music')
                self.assertIn('时长由曲谱决定',view.unit_hint.get())
                self.assertEqual(str(view.duration_entry.cget('state')), 'disabled')
                self.assertEqual(view.music_progress.get(), '曲谱未加载')
                self.assertFalse(view.runner.busy)
        finally:
            root.destroy()


if __name__ == "__main__": unittest.main()
