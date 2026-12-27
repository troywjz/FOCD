"""Chinese Tk desktop panel for verified motion images (no startup USB access)."""
from __future__ import annotations

import queue
import secrets
import threading
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
from pathlib import Path

import motion_command
from motion_console import CAP_REAL, CAP_SIM
import motion_stlink
import motion_music
import motor_lab


def validate_command(mode: str, target_text: str, duration_text: str) -> tuple[int, int]:
    """Validate command fields using the same wire-format bounds as the CLI."""
    if mode not in ("current", "velocity", "position", "relative", "music"):
        raise ValueError("请选择有效的运动模式")
    try:
        target = int(target_text, 10)
    except (TypeError, ValueError) as exc:
        raise ValueError("目标值必须是整数") from exc
    if not -(2**31) <= target < 2**31:
        raise ValueError("目标值超出有符号 32 位范围")
    if mode == "music":
        if not 1 <= target <= 120:
            raise ValueError("音乐峰值电流范围为 1 至 120 mA")
        return target, 0
    try:
        duration = int(duration_text, 10)
    except (TypeError, ValueError) as exc:
        raise ValueError("持续时间必须是整数") from exc
    if not 1 <= duration <= 60000:
        raise ValueError("持续时间范围为 1 至 60000 毫秒")
    return target, duration


def drive_eligible(layout: dict, transport, report: dict) -> tuple[bool, str]:
    """Require release commissioning, exact-image verification, and live safety."""
    if layout.get("commissioned") is not True:
        return False, "请先完成安装记录和设备准备"
    if not getattr(transport, "verified", False):
        return False, "目标镜像核对未通过"
    if not report.get("capabilities", 0) & CAP_REAL:
        return False, "目标尚未准备好执行运动"
    if report.get("motion_fault") or report.get("runtime_fault"):
        return False, "目标存在锁存故障"
    return True, ""


class MotionPanelController:
    """No Tk dependency: one verified connection and operation per worker job."""
    def __init__(self, manifest_path, *, connect_fn=None, transport_factory=None):
        self.manifest_path = Path(manifest_path)
        self.connect_fn = connect_fn or motor_lab.connect
        self.transport_factory = transport_factory or motion_stlink.StlinkMotionTransport

    def run(self, mode, target, duration_ms, *, drive, cancelled=lambda: False,
            on_report=lambda report: None, score_path=None, reduce_score=False):
        score = None
        if mode == "music":
            if not 1 <= target <= 120:
                raise ValueError("音乐峰值电流范围为 1 至 120 mA")
            if not score_path:
                raise ValueError("请选择本地音乐曲谱文件")
            # Parse and validate the local file before opening a device connection.
            score = motion_music.load_score(score_path,reduce=reduce_score)
        image, layout = motion_stlink.load_manifest(self.manifest_path)
        with self.connect_fn() as probe:
            transport = self.transport_factory(probe, image, layout)
            report = transport.verify()
            on_report(report)
            if mode == "status":
                return report
            if mode == "stop":
                client = transport.client()
                client.stop()
                for _ in range(20):
                    report = client.report()
                    on_report(report)
                    if report.get("mode") == 0:
                        return report
                    time.sleep(0.010)
                raise motion_stlink.MotionError("目标未在 200 毫秒内确认停止")
            if mode not in motion_command.MODES or mode == "stop":
                raise ValueError("无效的运动操作")
            if mode == "music" and not drive:
                raise motion_stlink.MotionError("音乐播放需要显式启用真实驱动")
            if drive:
                allowed, reason = drive_eligible(layout, transport, report)
                if not allowed:
                    raise motion_stlink.MotionError("驱动已锁定：" + reason)
            elif not (report.get("capabilities", 0) & CAP_SIM):
                raise motion_stlink.MotionError("目标未报告仿真能力 CAP_SIM")
            session = report.get("session") or secrets.randbits(32) or 1
            seq = ((report.get("seq", 0) + 1) & 0xffffffff) if report.get("accepted") else 1
            client = transport.client()
            if mode == "music":
                def music_report(motion_report, music_report):
                    on_report({**motion_report, "music": music_report,"arrangement_omitted":score['omitted']})
                return motion_music.MotionMusicClient(transport, layout, motion=client).play(
                    score, target, cancelled=cancelled, on_report=music_report)
            # MotionClient owns stop-on-error and samples the cancellation hook.
            return client.execute(mode, target, duration_ms, session=session, seq=seq,
                                  drive=drive, cancelled=cancelled, on_report=on_report)


class MotionJobRunner:
    """Single worker and queue boundary, independently testable without Tk."""
    def __init__(self, event_queue=None, thread_factory=threading.Thread):
        self.events = event_queue or queue.Queue()
        self.thread_factory = thread_factory
        self.lock = threading.Lock()
        self.thread = None
        self.cancel_event = None

    @property
    def busy(self):
        with self.lock:
            return self.thread is not None and self.thread.is_alive()

    def start(self, job):
        with self.lock:
            if self.thread is not None and self.thread.is_alive():
                return False
            cancel = threading.Event()
            self.cancel_event = cancel

            def work():
                try:
                    result = job(cancel.is_set,
                                 lambda report: self.events.put(("report", report)))
                    self.events.put(("done", result))
                except BaseException as exc:
                    self.events.put(("error", f"{type(exc).__name__}: {exc}"))
                finally:
                    self.events.put(("idle", None))

            thread = self.thread_factory(target=work, name="motion-panel-worker", daemon=False)
            self.thread = thread
            thread.start()
            return True

    def request_stop(self):
        with self.lock:
            if self.thread is None or not self.thread.is_alive():
                return False
            self.cancel_event.set()
            return True

    def finished(self):
        with self.lock:
            return self.thread is None or not self.thread.is_alive()


class MotionPanel:
    def __init__(self, root, manifest_path):
        self.root = root
        self.controller = MotionPanelController(manifest_path)
        self.runner = MotionJobRunner()
        self.closing = False
        root.title("FOCD Mini 运动控制台")
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.status = tk.StringVar(value="离线就绪；点击“读取状态”后才连接 ST-LINK")
        self.drive = tk.BooleanVar(value=False)
        self.mode = tk.StringVar(value="velocity")
        self.unit_hint = tk.StringVar(value="目标单位：counts/s")
        self.target = tk.StringVar(value="0")
        self.duration = tk.StringVar(value="500")
        self.score_path = tk.StringVar(value="")
        self.music_progress = tk.StringVar(value="曲谱未加载")
        self.telemetry = {k: tk.StringVar(value="—") for k in
                          ("position", "speed", "iq", "mode", "fault")}
        self.points = []
        self.reduce_score = tk.BooleanVar(value=True)
        self._build()
        root.after(40, self._poll)

    def _build(self):
        frame = ttk.Frame(self.root, padding=12)
        frame.grid(sticky="nsew")
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        ttk.Label(frame, textvariable=self.status, wraplength=760).grid(row=0, column=0, columnspan=5, sticky="w")
        ttk.Button(frame, text="读取状态 / 连接", command=self.read_status).grid(row=1, column=0, pady=8, sticky="ew")
        ttk.Label(frame, text="模式").grid(row=2, column=0, sticky="w")
        ttk.Combobox(frame, textvariable=self.mode, values=("current", "velocity", "position", "relative", "music"),
                     state="readonly", width=14).grid(row=2, column=1, sticky="ew")
        self.mode.trace_add("write", self._update_unit_hint)
        ttk.Label(frame, text="目标值").grid(row=2, column=2, sticky="w", padx=(10, 0))
        ttk.Entry(frame, textvariable=self.target, width=14).grid(row=2, column=3, sticky="ew")
        ttk.Label(frame, textvariable=self.unit_hint).grid(row=2, column=4, sticky="w", padx=(8, 0))
        ttk.Label(frame, text="持续时间 (ms)").grid(row=3, column=0, sticky="w", pady=5)
        self.duration_entry = ttk.Entry(frame, textvariable=self.duration, width=14)
        self.duration_entry.grid(row=3, column=1, sticky="ew")
        ttk.Checkbutton(frame, text="已确认台架安全，允许真实驱动", variable=self.drive).grid(row=3, column=2, columnspan=2, sticky="w")
        self.run_button = ttk.Button(frame, text="执行一次", command=self.execute)
        self.run_button.grid(row=4, column=0, pady=7, sticky="ew")
        self.stop_button = ttk.Button(frame, text="停止", command=self.stop)
        self.stop_button.grid(row=4, column=1, sticky="ew")
        labels = (("位置 (counts)", "position"), ("速度 (counts/s)", "speed"),
                  ("iq 参考 (mA)", "iq"), ("模式码", "mode"), ("故障", "fault"))
        for i, (title, key) in enumerate(labels):
            ttk.Label(frame, text=title).grid(row=5, column=i, sticky="w", pady=(8, 0))
            ttk.Label(frame, textvariable=self.telemetry[key]).grid(row=6, column=i, sticky="w")
        ttk.Label(frame, text="位置趋势 (counts)").grid(row=7, column=0, sticky="w")
        self.plot = tk.Canvas(frame, width=600, height=120, background="#101820", highlightthickness=0)
        self.plot.grid(row=8, column=0, columnspan=5, pady=6, sticky="ew")
        ttk.Label(frame, text="本地曲谱").grid(row=9, column=0, sticky="w", pady=(6, 0))
        ttk.Entry(frame, textvariable=self.score_path).grid(row=9, column=1, columnspan=3, sticky="ew", pady=(6, 0))
        ttk.Button(frame, text="浏览…", command=self.browse_score).grid(row=9, column=4, sticky="ew", pady=(6, 0))
        ttk.Label(frame, textvariable=self.music_progress).grid(row=10, column=0, columnspan=5, sticky="w")
        ttk.Checkbutton(frame,text="四声部编配（省略超出的起音，并显示数量）",variable=self.reduce_score).grid(
            row=11,column=0,columnspan=5,sticky="w")
        for col in range(5): frame.columnconfigure(col, weight=1)

    def _update_unit_hint(self, *_):
        units = {"current": "目标单位：mA", "velocity": "目标单位：counts/s",
                 "position": "目标单位：counts", "relative": "目标单位：counts (16384 counts/turn)",
                 "music": "目标值：音乐峰值 mA；时长由曲谱决定"}
        music_mode = self.mode.get() == "music"
        self.duration_entry.configure(state="disabled" if music_mode else "normal")
        self.unit_hint.set(units.get(self.mode.get(), "目标单位：—"))

    def browse_score(self):
        path = filedialog.askopenfilename(parent=self.root, title="选择本地曲谱",
            filetypes=(("音乐文件", "*.musicxml *.xml *.mid *.midi *.csv *.json"), ("所有文件", "*.*")))
        if path:
            self.score_path.set(path)

    def read_status(self):
        self._start("status", 0, 0, False)

    def execute(self):
        mode = self.mode.get()
        score_path = self.score_path.get() if mode == "music" else None
        try:
            target, duration = validate_command(mode, self.target.get(), self.duration.get())
        except ValueError as exc:
            messagebox.showerror("输入无效", str(exc), parent=self.root)
            return
        if not self.drive.get():
            messagebox.showerror("真实驱动未启用", "运动命令需要显式勾选真实驱动确认框。", parent=self.root)
            return
        self._start(mode, target, duration, True, score_path=score_path,reduce_score=self.reduce_score.get())

    def _start(self, mode, target, duration, drive, *, score_path=None,reduce_score=False):
        if self.closing:
            return
        job = lambda cancelled, on_report: self.controller.run(mode, target, duration,
                      drive=drive, cancelled=cancelled, on_report=on_report, score_path=score_path,reduce_score=reduce_score)
        if self.runner.start(job):
            self.active_operation = mode
            self.status.set("正在连接并验证目标；请保持设备稳定")
            self.run_button.configure(state="disabled")
            self.stop_button.configure(state="normal")
        else:
            self.status.set("已有操作正在运行")

    def stop(self):
        if self.runner.request_stop():
            self.status.set("已请求取消；等待当前工作线程安全停止")
        else:
            self._start("stop", 0, 0, False)

    def _update_report(self, report):
        self.telemetry["position"].set(str(report.get("position", "—")))
        self.telemetry["speed"].set(str(report.get("speed", "—")))
        self.telemetry["iq"].set(str(report.get("iq", "—")))
        self.telemetry["mode"].set(str(report.get("mode", "—")))
        self.telemetry["fault"].set(f"{report.get('motion_fault', 0)}/{report.get('runtime_fault', 0)}")
        music = report.get("music")
        if music is not None:
            states = ("空闲", "缓冲", "播放中", "完成", "已停止", "故障")
            state = music.get("state", -1)
            name = states[state] if isinstance(state, int) and 0 <= state < len(states) else "未知"
            seconds=music.get('tick',0)/20000
            total_seconds=music.get('end_tick',0)/20000
            self.music_progress.set(f"曲谱{name}：{seconds:.1f}/{total_seconds:.1f} 秒，"
                                    f"起音 {music.get('consumed',0)}/{music.get('total',0)}，"
                                    f"缩编省略 {report.get('arrangement_omitted',0)} 个起音")
        self.points.append(report.get("position", 0))
        self.points = self.points[-100:]
        self.plot.delete("all")
        if len(self.points) > 1:
            lo, hi = min(self.points), max(self.points)
            span = max(1, hi - lo)
            coords = []
            for i, value in enumerate(self.points):
                coords.extend((i * 600 / max(1, len(self.points)-1), 110 - (value-lo)*100/span))
            self.plot.create_line(*coords, fill="#53d6a5", width=2)

    def _poll(self):
        while True:
            try: kind, payload = self.runner.events.get_nowait()
            except queue.Empty: break
            if kind == "report": self._update_report(payload)
            elif kind == "done":
                if self.active_operation == "status": self.status.set("状态读取完成")
                elif self.active_operation == "stop": self.status.set("目标已确认停止")
                elif self.active_operation == "music": self.status.set("曲谱播放已结束；目标已回到空闲")
                else: self.status.set("运动命令已结束；目标已回到空闲")
            elif kind == "error": self.status.set("操作停止：" + payload)
            elif kind == "idle":
                self.run_button.configure(state="normal")
                self.stop_button.configure(state="normal")
        if self.closing:
            if self.runner.finished():
                self.root.destroy()
                return
            self.status.set("正在等待工作线程退出；设备操作仍受控")
        self.root.after(40, self._poll)

    def close(self):
        if self.runner.busy:
            self.closing = True
            self.runner.request_stop()
            self.status.set("正在取消操作并等待安全退出…")
        else:
            self.root.destroy()


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    args = parser.parse_args(argv)
    # Validate files offline before showing a UI; this does not enumerate USB.
    try:
        motion_stlink.load_manifest(args.manifest)
    except Exception as exc:
        parser.error(str(exc))
    root = tk.Tk()
    MotionPanel(root, args.manifest)
    root.mainloop()


if __name__ == "__main__":
    main()
