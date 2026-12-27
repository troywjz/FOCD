#!/usr/bin/env python3
"""FOCD-Mini 演奏台。启动时保持离线。"""
from __future__ import annotations

import os
from pathlib import Path
import signal
import subprocess
import sys
import time


HERE = Path(__file__).resolve().parent
DEFAULT_SCORE = HERE / "recital.csv"
WARNING = "只在独立限流、无桨固定、可立即断电且有人看护的台架上出力。手远离转轴。"


def ask_choice(prompt: str, choices: tuple[str, ...], default: str) -> str:
    while True:
        value = input(f"{prompt} [{'/'.join(choices)}，回车={default}]: ").strip().upper()
        if not value:
            return default
        if value in choices:
            return value
        print("输入无效，请按提示选择。")


def ask_score(current: Path) -> Path:
    value = input(f"本地 CSV / MIDI / MusicXML 路径（回车保持 {current.name}） > ").strip().strip('"')
    if not value:
        return current
    candidate = Path(value).expanduser()
    if not candidate.is_absolute():
        candidate = HERE / candidate
    if candidate.suffix.lower() not in {".csv", ".mid", ".midi", ".xml", ".musicxml"}:
        print("格式需为 CSV、MIDI 或未压缩 MusicXML，保留当前曲谱。")
        return current
    if not candidate.is_file():
        print("找不到这个本地文件，保留当前曲谱。")
        return current
    return candidate.resolve()


class PlayerMenu:
    def __init__(self, python: str | None = None, root: Path = HERE):
        self.python = python or sys.executable
        self.root = Path(root)
        self.score = self.root / "recital.csv"
        self.axis = "U"
        self.level = "1"

    def command(self, *args: str) -> list[str]:
        return [self.python, "-B", str(self.root / "motor_lab.py"), *map(str, args)]

    @staticmethod
    def _wait_child(proc: subprocess.Popen) -> int:
        try:
            return proc.wait()
        except KeyboardInterrupt:
            print("\n收到 Ctrl+C，正在中断当前操作并返回菜单……")
            try:
                if os.name == "nt":
                    proc.send_signal(signal.CTRL_C_EVENT)
                else:
                    proc.send_signal(signal.SIGINT)
            except (OSError, ValueError):
                # The child may have exited while the interrupt was delivered.
                pass
            try:
                return proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.terminate()
                return proc.wait()

    def run(self, *args: str) -> int:
        code = self.run_script("motor_lab.py", *args)
        if code:
            print(f"操作结束，返回码 {code}，未自动重试。")
        return code

    def run_action(self, action: str, *, drive: bool = False,
                   confirm: str | None = None) -> int:
        args = [action, "--score", str(self.score), "--axis", self.axis,
                "--level", self.level]
        if drive:
            args.append("--drive")
        if confirm == "program":
            args.append("--confirm-program")
        elif confirm == "reset":
            args.append("--confirm-reset")
        return self.run(*args)

    def _drive_confirm(self) -> bool:
        print(WARNING)
        return input("确认台架条件并允许绕组通电，请输入 START > ").strip() == "START"

    def menu(self) -> None:
        while True:
            print("\nFOCD Mini  |  定子发声台架     启动和选曲保持离线")
            print(f"当前曲谱 {self.score.name}   定子轴 {self.axis}   档位 {self.level}")
            print("1 本机离线校验   2 选择本地曲谱        3 选择轴和档位")
            print("4 状态           5 烧录               6 预演")
            print("7 正反电流检查   8 播放当前曲谱一次   9 软件复位")
            print("10 验收录音      11 选择内置曲目      12 导出单声部曲谱")
            print("13 检查现场软件（离线）  14 将长曲拆成独立乐句")
            print("15 按编号选已转换的乐句")
            print("16 编码器手转验收（须拔下三相线，锁定本次启动的功率输出）")
            print("0 退出")
            choice = input("请选择 > ").strip()
            if choice == "0":
                return
            if choice == "1":
                self.run_action("offline")
            elif choice == "2":
                self.score = ask_score(self.score)
            elif choice == "3":
                self.axis = ask_choice("轴", ("U", "V", "W"), self.axis)
                self.level = ask_choice("档位", ("1", "2"), self.level)
            elif choice == "4":
                self.run_action("status")
            elif choice == "5":
                print("将覆盖 FOCD-Mini 应用区并软件复位。烧录期间请勿断电或中断。")
                if input("确认目标设备和固件后输入 FLASH > ").strip() == "FLASH":
                    self.run_action("program", confirm="program")
                else:
                    print("已取消烧录。")
            elif choice == "6":
                self.run_action("prepare")
            elif choice == "7":
                if self._drive_confirm():
                    self.run_action("pilot", drive=True)
                else:
                    print("已取消正反电流检查。")
            elif choice == "8":
                if self._drive_confirm():
                    # One process performs prepare -> pilot -> one full playback.
                    self.run_action("play", drive=True)
                else:
                    print("已取消整首播放。")
            elif choice == "9":
                if input("确认电机已关断，排除故障后输入 RESET > ").strip() == "RESET":
                    self.run_action("reset", confirm="reset")
                else:
                    print("已取消复位。")
            elif choice == "10":
                wav = input("录音 WAV 路径：").strip().strip('"')
                if wav:
                    wav_path = Path(wav).expanduser()
                    if not wav_path.is_absolute():
                        wav_path = self.root / wav_path
                    self.run_script("check_recording.py", str(wav_path), str(self.score), "--auto-offset")
                else:
                    print("未选择录音文件。")
            elif choice == "11":
                selected = ask_choice("1 单音   2 六音   3 Glass Steps", ("1","2","3"), "2")
                self.score = self.root / {"1":"tone.csv","2":"recital.csv","3":"glass_steps.csv"}[selected]
            elif choice == "12":
                print("此操作只在本机生成新文件。MusicXML 选第一谱表最高音，其他格式选同拍强音，并按八度适配。")
                if ask_choice("确认转换当前曲谱", ("N","Y"), "N") == "Y":
                    folder = self.root / "scores"
                    try:
                        folder.mkdir(exist_ok=True)
                    except OSError as exc:
                        print(f"创建曲谱目录失败 {exc}")
                        continue
                    dest = folder / f"melody_{time.time_ns()}.csv"
                    if not self.run_script("motor_score.py", str(self.score), "--melody", "--octave-fit",
                                           "--output", str(dest.with_suffix(".bin")), "--csv", str(dest)):
                        self.score = dest
            elif choice == "13":
                self.run("doctor")
            elif choice == "14":
                print("保留原文件。每个乐句最多 30 秒和 128 个音符，超过 1 秒的延音会分开起音。")
                args = []
                if ask_choice("提取单声部并按八度移入音域", ("N","Y"), "N") == "Y":
                    args += ["--melody", "--octave-fit"]
                if ask_choice("略去短于 60 ms 的音符", ("N","Y"), "N") == "Y":
                    args += ["--omit-short"]
                folder = self.root / "scores" / f"parts_{time.time_ns()}"
                if not self.run_script("motor_score.py", str(self.score), "--parts", str(folder), *args):
                    self.score = folder / "part_001.csv"
                    print("已选第一段。使用菜单 2 可选择其他乐句，不会自动连播。")
            elif choice == "15":
                paths = sorted((self.root/"scores").glob("*/part_*.csv"))
                if not paths:
                    print("尚无已转换乐句，请先选择文件，再用菜单 14 转换。")
                    continue
                for i, path in enumerate(paths, 1):
                    print(f"{i:3}   {path.parent.name} / {path.stem}")
                pick = input("乐句编号，回车取消 > ").strip()
                if pick.isascii() and pick.isdigit() and len(pick) <= 5 and 1 <= int(pick) <= len(paths):
                    self.score = paths[int(pick)-1]
                    print("已选曲，尚未播放。")
            elif choice == "16":
                print("须先断开全部电源和调试连接，拔下电机三相线，再单独给板卡限流供电并接入 ST-LINK。")
                if input("确认三相线已经拔下，请输入 SENSOR > ").strip() == "SENSOR":
                    self.run("encoder","--phases-unplugged")
            else:
                print("输入无效，请输入菜单编号。")

    def run_script(self, script: str, *args: str) -> int:
        argv = [self.python, "-B", str(self.root / script), *map(str, args)]
        print("\n执行：", " ".join(str(x) for x in argv[1:]))
        try:
            proc = subprocess.Popen(argv, cwd=self.root)
        except OSError as exc:
            print(f"启动失败：{exc}")
            return 127
        return self._wait_child(proc)


def main() -> int:
    try:
        if (HERE / "manifest.json").is_file():
            import motor_lab
            motor_lab.doctor(HERE)
        PlayerMenu().menu()
    except (ValueError, KeyError, OSError, RuntimeError, ImportError) as exc:
        print("启动检查失败，请重新解压完整便携包。", exc, file=sys.stderr)
        return 1
    except (EOFError, KeyboardInterrupt):
        print("\n已退出控制台。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
