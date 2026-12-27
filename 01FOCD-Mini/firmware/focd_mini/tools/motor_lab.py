"""FOCD-Mini fixed-axis player. Offline is the default. No automatic retries."""
from __future__ import annotations

import argparse
import contextlib
import hashlib
from importlib import metadata
import json
import os
from pathlib import Path
import secrets
import shutil
import struct
import subprocess
import sys
import tempfile
import time

from motor_score import compile_score, decode_score

HERE = Path(__file__).resolve().parent
ROOT = HERE
if not (HERE / "manifest.json").is_file():
    build = HERE.parent / "build"
    pointer = build / "PLAYER_KIT.txt"
    if pointer.is_file():
        selected = (build/pointer.read_text(encoding="ascii").strip()).resolve()
        if selected.is_relative_to(build.resolve()):
            ROOT = selected
MAGIC = 0x31594C50
SYNC, PREVIEW, PROBE, PLAY = 0x42524B31, 0x50525631, 0x50524231, 0x504C5931
CANCEL = 0x43414E31
PRIOR_BYTES = 18640
PRIOR_SHA = "1bc79ce39b115808a1e9c236884ce58da14a57fdbe3da8f5d9c23a4294dfcd9d"
SIZES = dict(player_report=128, player_last=64, player_input=2088, player_hw=248,
             sync_report=300, brake_report=64, bench_status=24, encoder_audit=84)
ENC_FIELDS = ("request state elapsed_ms samples valid_frames crc_errors ambiguous_frames weak_field "
              "strong_field lost_track communication_errors min_angle max_angle coverage max_step "
              "jumps complete_turn stationary displacement coverage_mask max_backtrack").split()
STATES = ("idle", "previewing", "ready", "probing", "qualified", "playing", "done", "fault")
FAULTS = ("none", "order", "score", "expired", "cancel", "host_lost", "late", "plan",
          "board", "feedback", "digest", "gate")
BOARD = ("idle", "running", "done", "precondition", "driver", "timing", "adc",
         "current", "gpio", "response")
FIELDS = ("magic abi state fault session axis level score_crc note_count end_tick started_ms "
          "elapsed_ms stage_ms note part windows pulses positive negative peak_adc max_late_us "
          "bus_raw hw_status failed_cell digest preview_digest preview_windows preview_pulses "
          "last_mask last_window_us min_bus_raw max_bus_raw").split()


class LabError(RuntimeError):
    pass


def require(test, message):
    if not test:
        raise LabError(message)


def load_kit(root):
    require((root/"manifest.json").is_file(), "请解压完整便携包，或运行 tools/package_player.py 构建")
    manifest = json.loads((root / "manifest.json").read_text(encoding="utf-8"))
    require(manifest["abi"] == 1 and manifest["target"] == "STM32F103TBU6", "镜像清单型号或协议版本错误")
    for name in ("player.bin", "song_trace.exe", "motor_lab.py", "motor_score.py",
                 "player_menu.py", "simulate_motor.py", "midi_events.py", "musicxml_events.py", "replay.py"):
        digest = hashlib.sha256((root / name).read_bytes()).hexdigest()
        require(digest == manifest["sha256"][name], f"{name} 与发布清单不匹配")
        if name.endswith(".py") and root != HERE:
            require(hashlib.sha256((HERE/name).read_bytes()).hexdigest() == digest,
                    "源码与便携包版本不同，请从已验证的便携包运行")
    image = (root / "player.bin").read_bytes()
    require(1024 <= len(image) <= 131072 and len(image) % 4 == 0, "固件尺寸异常")
    stack, reset = struct.unpack_from("<2I", image)
    require(stack == 0x20005000 and reset & 1 and 0x08000000 < reset < 0x08000000+len(image),
            "固件向量表不匹配")
    syms = manifest["symbols"]
    occupied = set()
    for name, size in SIZES.items():
        addr = syms[name]
        require(isinstance(addr, int) and addr % 4 == 0 and 0x20000000 <= addr <= 0x20005000-size,
                f"{name} 地址超出 SRAM")
        words = set(range(addr, addr+size, 4))
        require(not occupied.intersection(words), "清单中存在重叠的 RAM 区域")
        occupied.update(words)
    return syms, image


def probe_context():
    try:
        from pyocd.probe.stlink.stlink import STLink
        from pyocd.probe.stlink.usb import STLinkUSBInterface
    except ImportError as exc:
        raise LabError("请使用已装有 pyOCD 的 Python 环境运行现场命令") from exc
    probes = list(STLinkUSBInterface.get_all_connected_devices())
    require(len(probes) == 1, "只允许连接一支目标 ST-LINK")
    return STLink(probes[0])


@contextlib.contextmanager
def connect():
    p = probe_context()
    p.open()
    try:
        p.set_swd_frequency(100000)
        p.enter_debug(p.Protocol.SWD)
        yield p
    finally:
        p.close()


class Board:
    def __init__(self, probe, syms, image, clock=time.monotonic, sleep=time.sleep):
        self.p, self.syms, self.image = probe, syms, image
        self.clock, self.sleep = clock, sleep
        self.verified = False
        self.session = None

    def read(self, addr, size):
        out = bytearray()
        for off in range(0, size, 512):
            n = min(512, size - off)
            block = self.p.read_mem32(addr+off, n, 0, 0)
            require(len(block) == n, "SWD 读回长度异常")
            out.extend(block)
        return bytes(out)

    def words(self, addr, count=1):
        return struct.unpack(f"<{count}I", self.read(addr, count*4))

    def rd(self, addr):
        return self.words(addr)[0]

    def identify(self):
        require(self.rd(0xE0042000) == 0x20036410 and self.rd(0x1FFFF7E0) & 65535 == 128,
                "芯片 ID、版本或容量与目标板不符")
        require(self.words(0x4002201C, 2) == (0x03FFFFFC, 0xFFFFFFFF), "选项字节状态不匹配")
        require(not self.rd(0xE000EDF0) & 0x000A0000, "MCU 处于暂停或锁死状态")
        require(not self.rd(0xE0042004) & 0xD00, "调试器冻结了保护计时器或看门狗")

    def inhibited(self):
        require(self.rd(0x40010808) & 0x7A0 == 0x20 and
                self.rd(0x4001080C) & 0x7A0 == 0x20 and
                not (self.rd(0x40010C08) | self.rd(0x40010C0C)) & 3,
                "DRV_OFF 或三相输入未关断")
        require(not self.rd(0x40012C00) & 1 and not self.rd(0x40012C44) & 0x8000 and
                not self.rd(0x40012C20) and not any(self.words(0x40012C34, 3)),
                "TIM1 输出未关断，禁止烧录、复位和下一阶段")

    def verify(self):
        self.verified = False
        self.identify()
        self.inhibited()
        require(self.read(0x08000000, len(self.image)) == self.image, "板上镜像与本工具不匹配")
        self.verified = True
        report = self.report()
        require(report["state"] not in (1, 3, 5), "板上任务正在执行，禁止打开第二个控制会话")
        w = self.words(self.syms["bench_status"], 6)
        self.sleep(.13)
        z = self.words(self.syms["bench_status"], 6)
        require(z[5] == 1 and z[3] > w[3] and self.words(0x40003004, 3) == (4, 624, 0),
                "主循环或独立看门狗未通过检查")
        self.inhibited()
        return self.report()

    def prior_idle(self):
        """The only known migration source. No writes, including in gaps."""
        self.identify()
        self.inhibited()
        if hashlib.sha256(self.read(0x08000000, PRIOR_BYTES)).hexdigest() != PRIOR_SHA:
            return False
        for attempt in range(2):
            if attempt:
                self.sleep(.15)
            self.inhibited()
            req, status = self.words(0x200008B0, 2)
            require(not req and status in (0,2,9) and
                    self.rd(0x20000C6C) == self.rd(0x20001380) == self.rd(0x20002A74) == 0,
                    "原台架程序有未完成的请求")
        return True

    def report(self):
        fields = self.words(self.syms["player_report"], len(FIELDS))
        require(fields[:2] == (MAGIC, 1) and fields[2] < len(STATES) and fields[3] < len(FAULTS),
                "播放器 RAM 协议异常或目标已重启")
        r = dict(zip(FIELDS, fields))
        r["stage"], r["reason"] = STATES[r["state"]], FAULTS[r["fault"]]
        r["board"] = BOARD[r["hw_status"]] if r["hw_status"] < len(BOARD) else "unknown"
        return r

    def snapshot(self):
        r = self.report()
        s = self.words(self.syms["sync_report"], 75)
        b = self.words(self.syms["brake_report"], 16)
        d = self.read(self.syms["player_hw"], SIZES["player_hw"])
        hw = struct.unpack_from("<24I", d)
        r.update(sync=s[1], zero=list(s[50:53]), vbus_mv=s[11], vdda_mv=s[10],
                 brake=b[0], break_sr=b[7], shutdown_bdtr=b[6], driver=list(hw[15:24]),
                 before=list(struct.iter_unpack("<3H", d[96:144])),
                 after=list(struct.iter_unpack("<3H", d[144:192])),
                 starts_us=struct.unpack_from("<8H", d, 192), masks=struct.unpack_from("<8H", d, 208),
                 hw_count=hw[2], gpio_seen=self.words(self.syms["player_hw"]+240, 2),
                 response=struct.unpack("<12I4i", self.read(self.syms["player_last"], 64)))
        r["encoder"] = self.encoder_report()
        return r

    def encoder_report(self):
        return dict(zip(ENC_FIELDS, struct.unpack("<18Ii2I",self.read(self.syms["encoder_audit"],84))))

    def audit_encoder(self):
        """Sensor-only boot. No calibration request or motor command is written."""
        r = self.verify()
        addr = self.syms["encoder_audit"]
        require(r["state"] == 0 and not any(self.words(addr,2)) and
                not any(self.words(self.syms["sync_report"],3)) and
                not any(self.words(self.syms["player_input"],6)), "请在专用空闲启动周期检查编码器")
        self.inhibited()
        print("请在 8 秒内同向缓慢手转约 1.1 圈。三相线必须已与驱动板断开。", flush=True)
        try:
            self.p.write_mem32(addr, list(struct.pack("<I",0x454E4331)),0,0)
            deadline = self.clock()+11
            while self.clock() < deadline:
                self.sleep(.25)
                self.inhibited()
                a = self.encoder_report()
                if a["state"] in (2,3,4):
                    print(f"有效 {a['valid_frames']}/{a['samples']}，弱磁 {a['weak_field']}，"
                          f"强磁 {a['strong_field']}，失跟 {a['lost_track']}，CRC 错误 {a['crc_errors']}，"
                          f"净位移 {a['displacement']/16384:.3f} 圈。")
                    require(a["state"] == 2 and a["complete_turn"] == 1 and
                            a["valid_frames"] == a["samples"] >= 1584 and
                            abs(a["displacement"]) >= 16384 and a["coverage_mask"] == 0xffffffff and
                            a["max_backtrack"] <= 256 and not a["jumps"], "手转验收未通过，请检查磁铁、接线及转动范围")
                    return a
            raise LabError("手转检查超时")
        finally:
            # A zero clears the request only. Firmware keeps this boot locked.
            self.p.write_mem32(addr,[0,0,0,0],0,0)

    def _input(self, offset, data):
        require(self.verified and offset in (0, 4, 16, 20) and (offset == 4 or len(data) == 4) and
                len(data) % 4 == 0 and
                offset + len(data) <= SIZES["player_input"], "拒绝镜像未核对或越界的播放器命令")
        for n in range(0, len(data), 256):
            self.p.write_mem32(self.syms["player_input"]+offset+n, list(data[n:n+256]), 0, 0)

    def calibrate(self):
        require(self.verified and self.report()["state"] == 0, "校零要求新启动的空闲镜像")
        self.inhibited()
        addr = self.syms["sync_report"]
        require(not any(self.words(self.syms["encoder_audit"],2)),
                "本次启动用于手转检测，必须先关机并安全恢复接线，再重新启动")
        require(not any(self.words(addr, 3)) and not any(self.words(self.syms["player_input"], 6)),
                "之前的预检尚未清理，先读回诊断并检查台架")
        self.p.write_mem32(addr, list(struct.pack("<I", SYNC)), 0, 0)
        self.sleep(.22)
        self.inhibited()
        s = self.words(addr, 75)
        b = self.words(self.syms["brake_report"], 16)
        require(s[:3] == (0, 5, 400) and s[12] == 0 and 6900 <= s[11] <= 8400 and
                3000 <= s[10] <= 3550 and all(1920 <= v <= 2176 for v in s[50:53]) and
                s[65] >= 46 and s[66] <= 54 and s[68] == 400, f"校零或供电异常，sync={s[1]}")
        require(s[31:40] == s[22:31] and (s[31]&255) in (8,9) and
                [v&255 for v in s[32:40]] == [0,0,6,100,70,16,1,0], "DRV 寄存器回读异常")
        require(b[0] == 3 and b[4] == 0x9000 and b[6] == 0x1000 and b[7] & 128 and
                b[9] == 0 and b[11] == 1, "PA6 硬件关断检查失败")

    def match(self, score, axis, level):
        r = self.report()
        tag = r["session"]
        header = struct.pack("<III", tag, axis, level)
        addr = self.syms["player_input"]
        require(tag and self.rd(addr) == 0 and self.rd(addr+20) == 0 and
                self.read(addr+4, 12) == header and self.read(addr+24, len(score)) == score and
                r["axis"] == axis and r["level"] == level and
                r["score_crc"] == struct.unpack_from("<I", score, 12)[0],
                "现场曲谱、档位或会话与预演不一致")
        self.session = tag

    def command(self, key, expected, limit):
        self.inhibited()
        self.identify()
        require(self.verified and self.session and key in (PREVIEW, PROBE, PLAY), "命令被拒绝")
        deadline = self.clock() + limit
        beat = 0
        try:
            self._input(0, struct.pack("<I", key))
            while self.clock() < deadline:
                self.sleep(.075)
                r = self.report()
                require(r["session"] == self.session, "会话丢失或 MCU 复位")
                require(r["state"] != 7, f"已停机，原因 {r['reason']}，硬件 {r['board']}")
                if r["state"] == expected:
                    self.inhibited()
                    return r
                beat += 1
                self._input(16, struct.pack("<I", beat))
            raise LabError("等待阶段结束超时")
        except BaseException:
            # One bounded stop request only. A link failure is not retried.
            with contextlib.suppress(Exception):
                self._input(20, struct.pack("<I", CANCEL))
            raise

    def execute(self, action, score, axis, level, drive=False):
        require(action in ("prepare", "pilot", "play") and
                (action == "prepare" or drive), "试音和播放需要明确的出力命令")
        rows = decode_score(score)
        require(axis in (1,2,4) and level in (1,2), "轴或档位错误")
        r = self.verify()
        duration = (rows[-1][0]+rows[-1][1])/20000
        if r["state"] == 0:
            self.calibrate()
            self.session = secrets.randbits(32) or 1
            payload = struct.pack("<5I", self.session, axis, level, 0, 0)+score
            self._input(4, payload)
            require(self.read(self.syms["player_input"]+4, len(payload)) == payload, "曲谱回读不一致")
            r = self.command(PREVIEW, 2, duration+3)
        require(r["state"] in (2, 4), "当前阶段禁止出力，请先读取记录并排除故障")
        self.match(score, axis, level)
        if action == "prepare":
            require(r["state"] == 2, "试音已经完成，不能倒退到预演")
            return r
        if action == "pilot" and r["state"] == 4:
            print("本次会话的正反检查已完成，未重复出力。", flush=True)
            return r
        # Count down only after the full silent rehearsal. A long score can
        # take 30 s to preview. Never start the countdown before attachment.
        print("预检已通过。请现在开始录音，手远离转轴，按 Ctrl+C 可取消。", flush=True)
        for seconds in (3, 2, 1):
            print(seconds, flush=True)
            self.sleep(1)
        self.match(score, axis, level)
        if r["state"] == 2:
            print("高阻预演通过。即将进行 12 个正反脉冲的电流检查。", flush=True)
            r = self.command(PROBE, 4, 2)
        if action == "pilot":
            return r
        self.match(score, axis, level)
        require(r["state"] == 4 and r["pulses"] == 12 and r["positive"] == r["negative"] == 6 and
                r["peak_adc"] <= 40 and r["hw_status"] == 2, "带电对照未通过")
        print("正反电流检查通过。即将播放一遍，按 Ctrl+C 请求停止。", flush=True)
        r = self.command(PLAY, 6, duration+3)
        require(r["pulses"] == r["preview_pulses"] and r["digest"] == r["preview_digest"] and
                r["positive"] == r["negative"] and r["note"] == len(rows), "演奏记录与预演不一致")
        return r


def programmer():
    name = "STM32_Programmer_CLI.exe"
    override = os.environ.get("FOCD_CUBE_CLI")
    if override:
        chosen = Path(override)
        require(chosen.is_file(), "FOCD_CUBE_CLI 指向的程序不存在，请检查路径")
        return chosen.resolve()
    locations = [Path("D:/dev/STM32Cube/STM32CubeProgrammer/bin") / name,
                 Path("D:/dev/STM32CubeProgrammer/bin") / name,
                 Path(os.environ.get("ProgramFiles", "C:/Program Files")) /
                 "STMicroelectronics/STM32Cube/STM32CubeProgrammer/bin" / name]
    if os.environ.get("LOCALAPPDATA"):
        bundles = Path(os.environ["LOCALAPPDATA"]) / "stm32cube/bundles/programmer"
        locations += sorted(bundles.glob("*/bin/" + name), reverse=True)
    found = shutil.which(name)
    if found:
        locations.append(Path(found))
    available = [path for path in locations if path.is_file()]
    if available:
        for path in available:
            marker = path.with_name("version")
            if marker.is_file() and marker.read_text(encoding="ascii", errors="replace").strip() == "2.23.0":
                return path.resolve()
        return available[0].resolve()
    raise LabError("找不到 STM32CubeProgrammer CLI。可用 FOCD_CUBE_CLI 指向已安装的程序。")


def environment():
    """Inspect installed files only. Never enumerate hardware or start a programmer."""
    try:
        driver = metadata.version("pyocd")
    except metadata.PackageNotFoundError:
        driver = None
    try:
        path = programmer()
        version = path.with_name("version")
        cube_version = version.read_text(encoding="ascii", errors="replace").strip().splitlines()[0] \
            if version.is_file() and version.stat().st_size else "已找到，版本未读取"
    except (LabError, OSError, IndexError):
        cube_version = None
    return {"python": ".".join(map(str, sys.version_info[:3])),
            "pyocd": driver, "programmer": cube_version}


def doctor(root):
    syms, image = load_kit(root)
    versions = environment()
    print(f"离线检查完成，Python {versions['python']}，镜像 {len(image)} 字节，{len(syms)} 个接口地址。")
    print("pyOCD", versions["pyocd"] or "当前解释器未找到，现场命令不可用")
    print("CubeProgrammer", versions["programmer"] or "未找到，烧录与软件复位不可用")
    if versions["pyocd"] and versions["pyocd"] != "0.45.1":
        print("台架记录使用 pyOCD 0.45.1，当前版本需另行核实。")
    if versions["programmer"] and versions["programmer"] != "2.23.0":
        print("台架记录使用 CubeProgrammer 2.23.0，当前版本需另行核实。")
    if not (versions["pyocd"] and versions["programmer"]):
        print("仍可使用离线检查和模拟试听。请查看 README.md 中的环境说明。")
    return versions


def cube(action, root):
    """No erase-all, unprotect, option byte, or probe firmware commands."""
    cli = str(programmer())
    if action == "program":
        args = ["-c", "port=SWD", "mode=NORMAL", "reset=SWrst", "freq=100",
                "-w", str(root / "player.bin"), "0x08000000", "-v"]
        marker = b"Download verified successfully"
    elif action == "reset":
        args = ["-c", "port=SWD", "mode=HOTPLUG", "freq=100", "-rst"]
        marker = b"Software reset is performed"
    else:
        raise LabError("未支持的编程操作")
    result = subprocess.run([cli, *args], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=120)
    require(not result.returncode and marker in result.stdout and b"Error:" not in result.stdout,
            f"CubeProgrammer {action} 未通过校验，停止，先检查探针与供电")


def install_or_reset(action, root, syms, image):
    with connect() as p:
        board = Board(p, syms, image)
        board.identify()
        board.inhibited()
        if action == "reset":
            board.verify()
        else:
            # The currently deployed, inhibited two-turn fixture is the only
            # non-player migration source for this board.
            installed = board.read(0x08000000, len(image))
            if installed == image:
                print("板上已是同一版本，不重复写 Flash。")
                return board.verify()
            require(board.prior_idle(), "目标镜像未登记，禁止覆盖")
    if action == "program":
        print("将用软件复位烧录演奏镜像，只改应用区。写入时请保持供电和 USB 连接。", flush=True)
        cube("program", root)
    cube("reset", root)
    time.sleep(1.2)
    with connect() as p:
        b = Board(p, syms, image)
        r = b.verify()
        require(r["state"] == 0 and not any(b.words(syms["player_input"], 6)) and
                not any(b.words(syms["sync_report"], 3)), "复位后未进入等待状态")
        return r


def offline(root, binary, axis, level):
    with tempfile.TemporaryDirectory(prefix="motor_score_") as temp:
        score = Path(temp) / "score.bin"
        score.write_bytes(binary)
        # The same production C planner is compiled for Windows in the kit.
        proc = subprocess.run([sys.executable, "-B", str(HERE / "simulate_motor.py"), str(score),
                               "--exe", str(root / "song_trace.exe"), "--axis", str(axis),
                               "--level", str(level)], timeout=90)
        require(proc.returncode == 0, "曲谱或电气模型验证失败")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", nargs="?", default="offline",
                        choices=("offline", "doctor", "status", "program", "reset", "prepare", "pilot", "play", "encoder"))
    parser.add_argument("--score", type=Path, default=ROOT / "recital.csv")
    parser.add_argument("--axis", choices=("U","V","W"), default="U")
    parser.add_argument("--level", type=int, choices=(1,2), default=1)
    parser.add_argument("--drive", action="store_true", help="operator present, bench limited, motor secured")
    parser.add_argument("--confirm-program", action="store_true")
    parser.add_argument("--confirm-reset", action="store_true")
    parser.add_argument("--phases-unplugged", action="store_true", help="all motor phase leads physically disconnected")
    parser.add_argument("--log", type=Path)
    args = parser.parse_args(argv)
    record = {"action": args.action}
    try:
        action = args.action
        require(args.drive == (action in ("pilot", "play")), "只有 pilot 和 play 需要且允许 --drive")
        require(args.confirm_program == (action == "program"), "烧录必须显式使用 --confirm-program")
        require(args.confirm_reset == (action == "reset"), "复位必须显式使用 --confirm-reset")
        require(args.phases_unplugged == (action == "encoder"), "手转检查须确认三相线已拔下")
        if action == "doctor":
            versions = doctor(ROOT)
            record["environment"] = versions
            return 0 if versions["pyocd"] and versions["programmer"] else 2
        syms, image = load_kit(ROOT)
        record["image"] = hashlib.sha256(image).hexdigest()
        axis = {"U": 1, "V": 2, "W": 4}[args.axis]
        if action not in ("status", "program", "reset", "encoder"):
            binary, rows, notes = compile_score(args.score)
            record.update(events=len(rows), axis=args.axis, level=args.level,
                          score_crc=struct.unpack_from("<I", binary, 12)[0])
            print(notes[-1], flush=True)
            if action == "offline":
                offline(ROOT, binary, axis, args.level)
                return 0
        if action in ("program", "reset"):
            record["result"] = install_or_reset(action, ROOT, syms, image)
        else:
            if args.drive:
                print("电机可能抖动。限流供电，电机固定无桨，手远离轴，保持可立即断电。", flush=True)
            with connect() as p:
                board = Board(p, syms, image)
                try:
                    if action == "encoder":
                        board.audit_encoder()
                    elif action == "status":
                        if board.prior_idle():
                            print("已识别上次的开环换相镜像，输出关断。安装演奏版请使用菜单 5。")
                            record["previous_inhibited"] = True
                            return 0
                        board.verify()
                    else:
                        board.execute(action, binary, axis, args.level, args.drive)
                finally:
                    if board.verified:
                        with contextlib.suppress(Exception):
                            record["result"] = board.snapshot()
        require("result" in record, "运行结束，未读到最终状态")
        r = record["result"]
        print(f"阶段 {r['stage']}，故障 {r['reason']}，硬件 {r['board']}，"
              f"窗口 {r['windows']}，脉冲 {r['pulses']}，ADC 偏移峰值 {r['peak_adc']} 码。")
        if action == "status" and r["state"] == 7:
            return 1
        return 0
    except KeyboardInterrupt:
        record["error"] = "interrupted"
        print("操作被中断。请确认输出已关断，异常时立即切断电源。", file=sys.stderr)
        return 130
    except Exception as exc:
        # Log no probe identifiers, raw serial numbers or absolute paths.
        reason = str(exc) if isinstance(exc, (LabError, ValueError)) else type(exc).__name__
        record["error"] = type(exc).__name__
        print(f"停止操作，{reason}。请检查现场，无自动重试。", file=sys.stderr)
        r = record.get("result", {})
        if "sync" in r:
            print(f"母线估算 {r['vbus_mv']} mV，校零状态 {r['sync']}，刹车状态 {r['brake']}，"
                  f"最后阶段 {r['stage']}，故障 {r['reason']}/{r['board']}，"
                  f"窗口 {r['windows']}，已发脉冲 {r['failed_cell']}，峰值偏移 {r['peak_adc']} 码。", file=sys.stderr)
        return 1
    finally:
        if args.action not in ("offline", "doctor") or args.log:
            try:
                dest = args.log or (HERE / "logs" / f"{time.strftime('%Y%m%d_%H%M%S')}_{args.action}_{time.time_ns()%1000000}.json")
                dest.parent.mkdir(parents=True, exist_ok=True)
                with dest.open("x", encoding="utf-8") as log:
                    json.dump(record, log, ensure_ascii=False, indent=2)
                print("记录已保存到", dest)
            except OSError as exc:
                print(f"现场记录写入失败 {type(exc).__name__}", file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())
