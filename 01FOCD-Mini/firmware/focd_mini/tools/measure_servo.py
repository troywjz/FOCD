"""Compare two mock-board Cortex-M3 workloads. Instruction counts are NOT cycles.

Optional dependencies are only used on the development PC. Both images use
RAM-backed mock registers from test_motion_board.c. Never flash these fixtures.
"""

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import statistics
import subprocess
import sys

from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE, UC_HOOK_MEM_WRITE
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_SP, UC_ARM_REG_PC, UC_ARM_REG_R1, UC_ARM_REG_R0

from verify_offline import ROOT, tool_paths
from verify_resources import POLICY, check

BUILD = ROOT / "build/servo_test"
UNITS = """motion_runtime motion_mailbox motor_motion mini_adc mini_frames mini_foc
motion_service motion_endpoint motion_commission motion_guard motion_cadence
current_stats motion_supply motion_music mini_score mini_tone encoderless""".split()


def compile_fixture(env, servo):
    elf = BUILD / ("servo.elf" if servo else "adaptive.elf")
    cmd = [
        shutil.which("arm-none-eabi-gcc", path=env["PATH"]),
        "-mcpu=cortex-m3",
        "-mthumb",
        "-O3",
        "-flto",
        "-ffunction-sections",
        "-fdata-sections",
        "-DFOCD_MOTION=1",
        "-DFOCD_MOTION_CONTROL_DIVIDER=2",
        "-DFOCD_MOTION_RAM=1",
        "-DFOCD_MOTION_ALLOW_WEAK_MAGNET=0",
        "-DSTM32F103xB",
        "-DUSE_HAL_DRIVER",
        "-ICore/Inc",
        "-IDrivers/STM32F1xx_HAL_Driver/Inc",
        "-IDrivers/CMSIS/Device/ST/STM32F1xx/Include",
        "-IDrivers/CMSIS/Include",
        "-nostartfiles",
        "--specs=nano.specs",
        "--specs=nosys.specs",
        "-Wl,--gc-sections,-e,main,-Ttext=0x08000000,-Tdata=0x20000000,--section-start=.RamFunc=0x20008000",
    ]
    if servo:
        cmd.append("-DFOCD_MOTION_SERVO=1")
    cmd += ["tests/host/test_servo_frames.c", *[f"Core/Src/{s}.c" for s in UNITS], "-o", elf]
    result = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True)
    check(result.returncode == 0, result.stderr[-2000:])
    return elf


def measure(path):
    machine = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    machine.mem_map(0x08000000, 0x20000)
    machine.mem_map(0x20000000, 0x10000)
    with open(path, "rb") as stream:
        elf = ELFFile(stream)
        symbols = {s.name: s["st_value"] for s in elf.get_section_by_name(".symtab").iter_symbols()}
        for section in elf.iter_sections():
            if section["sh_flags"] & 2 and section["sh_type"] != "SHT_NOBITS" and section.data():
                machine.mem_write(section["sh_addr"], section.data())
    assert_pc = symbols["__assert_func"] & ~1
    irq = symbols["MotionBoard_AdcIRQ"] & ~1
    end = 0x801F000
    machine.reg_write(UC_ARM_REG_SP, 0x20010000)
    machine.reg_write(UC_ARM_REG_LR, end | 1)
    frames = []
    sample = []
    ret = None
    total = 0

    def count(cpu, pc, size, data):
        nonlocal ret, total
        if pc == assert_pc:
            raise ValueError("test assertion failed at line " + str(cpu.reg_read(UC_ARM_REG_R1)))
        if pc == irq:
            ret = cpu.reg_read(UC_ARM_REG_LR) & ~1
            total = 0
        elif pc == ret:
            frames.append(total)
            ret = None
        total += 1

    obs = symbols["servo_observation"]

    def record(cpu, access, address, size, value, data):
        check(value == len(sample), "observation out of order")
        sample.append(bytes(cpu.mem_read(obs, 20)))

    machine.hook_add(UC_HOOK_CODE, count)
    machine.hook_add(UC_HOOK_MEM_WRITE, record, begin=obs + 20, end=obs + 23)
    machine.emu_start(symbols["main"] | 1, end, count=5000000)
    if (
        machine.reg_read(UC_ARM_REG_PC) != end
        or machine.reg_read(UC_ARM_REG_R0)
        or len(frames) != 984
        or len(sample) != 584
    ):
        raise ValueError(f"fixture did not finish cleanly: {len(frames)} IRQs, {len(sample)} outputs")
    return frames, sample


def summarize(frames):
    run = frames[400:]
    return {
        "zero_peak": max(frames[:400]),
        "run_peak": max(run),
        "run_mean": round(statistics.mean(run), 2),
        "ssi_peak": max(run[::2]),
        "control_peak": max(run[1::2]),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host-gcc")
    args = parser.parse_args()
    env, _ = tool_paths(args.host_gcc)
    BUILD.mkdir(exist_ok=True, parents=True)
    before, ref = measure(compile_fixture(env, False))
    after, samples = measure(compile_fixture(env, True))
    check(ref == samples, "PWM, enable or endpoint states differ")
    stats = summarize(after)
    report = {
        "unit": "emulated Thumb instructions, not cycles",
        "reference": summarize(before),
        "servo": stats,
        "matched_frames": len(samples),
        "output_sha256": hashlib.sha256(b"".join(samples)).hexdigest(),
    }
    print(json.dumps(report, indent=2))
    # Both builds share the controller. Catch a common regression in both.
    check(report["output_sha256"] == POLICY["simulated_output_sha256"], "reference waveform changed")
    check(stats["run_peak"] <= POLICY["max_simulated_run_instructions"], "active IRQ instruction budget")
    check(
        stats["zero_peak"] <= POLICY["max_simulated_zero_instructions"], "calibration IRQ instruction budget"
    )
    (BUILD / "instructions.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, KeyError, OSError) as exc:
        sys.exit(f"servo instruction regression: {exc}")
