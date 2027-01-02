"""Build and verify on the host only. No flashing or debug server commands."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build"


def tool_paths(host_gcc):
    # Reuse the paths already selected by the VS Code workspace on Windows.
    paths = []
    if os.name == "nt":
        ws = json.loads((ROOT / "focd_mini.code-workspace").read_text(encoding="utf-8"))
        tasks = ws["tasks"]
        paths.append(str(Path(tasks["tasks"][0]["command"]).parent))
        paths.extend(tasks["options"]["env"]["PATH"].split(";")[:-1])
        paths = [p.replace("${env:LOCALAPPDATA}", os.environ["LOCALAPPDATA"]) for p in paths]
    cache = BUILD / "play_host/CMakeCache.txt"
    if not host_gcc and cache.exists():
        match = re.search(r"^CMAKE_C_COMPILER:[^=]+=(.+)$", cache.read_text(encoding="utf-8"), re.M)
        if match and Path(match[1]).is_file():
            host_gcc = match[1]
    gcc = shutil.which(host_gcc or "gcc")
    if not gcc:
        raise ValueError("provide --host-gcc with the path to an installed native GCC")
    native = Path(gcc).resolve()
    paths.append(str(native.parent))
    # Only subprocesses from this invocation see the temporary tool paths.
    env = dict(os.environ, PATH=os.pathsep.join([*paths, os.environ["PATH"]]))
    for name in ["cmake", "ctest", "ninja", "arm-none-eabi-gcc", "arm-none-eabi-nm", "arm-none-eabi-size", "arm-none-eabi-objcopy", "arm-none-eabi-objdump"]:
        if not shutil.which(name, path=env["PATH"]):
            raise ValueError(f"missing installed tool: {name}")
    return env, native


def verify_ram_layout(section_text, symbol_text, *, recital=False):
    """Check that startup's one contiguous data copy includes SRAM code."""
    sections = {}
    for row in section_text.splitlines():
        match = re.match(r"\s*\d+\s+(\S+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s", row)
        if match:
            sections[match[1]] = tuple(int(match[i], 16) for i in (2, 3, 4))
    symbols = {}
    for row in symbol_text.splitlines():
        fields = row.split()
        if len(fields) >= 3:
            symbols[re.sub(r"\.(?:constprop|isra|part)\.\d+$", "", fields[-1])] = int(fields[0], 16)
    for name in (".data", ".RamFunc"):
        if name not in sections or not sections[name][0]:
            raise ValueError("missing initialized SRAM section " + name)
    data_size, data_vma, data_lma = sections[".data"]
    ram_size, ram_vma, ram_lma = sections[".RamFunc"]
    if (symbols.get("_sdata") != data_vma or symbols.get("_sidata") != data_lma or
            ram_vma != data_vma + data_size or ram_lma != data_lma + data_size or
            symbols.get("_edata") != ram_vma + ram_size):
        raise ValueError("SRAM code is outside the contiguous startup load image")
    if (not 0x20000000 <= data_vma < ram_vma + ram_size <= symbols.get("_ebss", 0) <= 0x20004A00 or
            not 0x08000000 <= data_lma < ram_lma + ram_size <= 0x08020000 or
            symbols.get("_estack") != 0x20005000):
        raise ValueError("SRAM layout exceeds the 20 KiB device or minimum heap/stack reserve")
    for name in ("TIM2_IRQHandler", "MotionBoard_AdcIRQ", "MotionEndpoint_Step",
                 "MotionRuntime_Step", "MotionPwm_SampleBeginAt", "MotionPwm_SetDeadline",
                 *(("Encoderless_RotateStep",) if not recital else ()), "pwm_arm", "pwm_apply",
                 "calculate", "MiniFoc_SinQ15", "MiniSpi_StreamRead"):
        address = symbols.get(name, 0)
        if not ram_vma <= address < ram_vma + ram_size:
            raise ValueError("critical control function missing from SRAM: " + name)


def verify_symbols(text, variant, mode, *, servo=False):
    names = {line.split()[-1] for line in text.splitlines() if line.strip()}
    if variant == "motion":
        # GCC LTO emits specialized clones and folds board helpers into the
        # actual IRQ/main entries. SRAM ABI objects remain exact symbols.
        names = {re.sub(r"\.(?:constprop|isra|part)\.\d+$", "", n) for n in names}
        required = {"Drive_ForceOff", "HAL_IWDG_Refresh", "BenchSafety_Poll",
                    "HAL_GPIO_EXTI_Callback", "ADC1_2_IRQHandler", "TIM2_IRQHandler",
                    "MotionBoard_Init", "MotionBoard_Poll", "MotionBoard_AdcIRQ",
                    "MotionBoard_FaultIRQ", "MotionBoard_TimerIRQ", "MotionEndpoint_Step",
                    "MotionPwm_SetDeadline", "MotionGuard_Poll", "motion_upload", "motion_report",
                    "motion_installation", "motion_board_report", "MiniSpi_StreamRead",
                    "MiniSpi_SyncDriver", "HAL_ADCEx_Calibration_Start", "motion_snapshot",
                    "MotionEndpoint_Publish", "motion_music_upload", "motion_music_report", "MotionMusic_Next",
                    "encoderless_report", "encoderless_matrix", "motion_sensor_report",
                    "MiniFoc_StepElectrical", "MiniFoc_VoltageElectrical"}
        if mode == "Release":
            required -= {"MiniSpi_SyncDriver", "MotionEndpoint_Publish", "MotionBoard_AdcIRQ",
                         "MotionBoard_Init", "MotionBoard_FaultIRQ", "MotionGuard_Poll",
                         "MiniFoc_VoltageElectrical", "MiniSpi_StreamRead", "MiniFoc_StepElectrical",
                         "MotionBoard_TimerIRQ"}
            required |= {"main", "MotionRuntime_Step", "MotionPwm_SampleBeginAt",
                         "pwm_arm", "pwm_apply", "calculate"}
        forbidden = names & {"logic_bench_report", "motion_cpu_bench_report", "LogicBench_Poll",
                             "logic_ssi_timing_report", "LogicSsiTiming_Start", "LogicSsiTiming_Frame", "LogicSsiTiming_Finish",
                             "logic_ssi_dma_report", "LogicSsiDma_Begin", "LogicSsiDma_Launch", "LogicSsiDma_Collect",
                             "logic_ssi_compare_report",
                             "logic_adc_profile",
                             "CurrentSync_Poll", "BenchJog_Poll", "MotorPlayer_Poll",
                             "BoardCheck_Poll", "Shadow_Poll", "HAL_TIM_PWM_Start",
                             "HAL_FLASH_Program", "HAL_FLASHEx_Erase"}
        if servo:
            audio = {"motion_music_upload", "motion_music_report", "MotionMusic_Next"}
            required -= audio
            if "servo_idle_env" in names:
                required |= {"servo_workspace", "servo_zero_peak", "servo_field_profile", "servo_ssi_idle",
                             "motion_voltage_residual_events", "motion_adc_trip"}
                forbidden |= names & {"servo_zero"}
            else:
                required.add("servo_zero")
            forbidden |= names & (audio | {"zero_samples", "MotionMusic_Render", "MotionMusic_Poll"})
        if forbidden or required - names:
            raise ValueError(f"motion symbol boundary: missing={required-names}, forbidden={forbidden}")
        return
    required = {"Drive_ForceOff", "HAL_IWDG_Refresh", "BenchSafety_Poll", "HAL_GPIO_EXTI_Callback"}
    replay = {"MiniPlayback_Step", "MiniFoc_Step", "MiniScore_Next"}
    boundary = {"Shadow_Poll", "shadow_report", "frames", "stimulus"}
    forbidden = {n for n in names if re.search(
        r"^HAL_(TIM.*Start|ADC_Start|ADCEx_InjectedStart|CAN_Start|FLASH(Ex)?_(Program|Erase))", n)}
    forbidden |= names & {"MotionBoard_Init", "MotionEndpoint_Step", "motion_installation",
                          "motion_upload", "motion_report", "motion_snapshot", "motion_music_upload", "motion_music_report",
                          "encoderless_report", "encoderless_matrix", "motion_sensor_report",
                          "logic_bench_report", "motion_cpu_bench_report", "LogicBench_Poll",
                          "logic_ssi_timing_report", "LogicSsiTiming_Start", "LogicSsiTiming_Frame", "LogicSsiTiming_Finish",
                          "logic_ssi_dma_report", "LogicSsiDma_Begin", "LogicSsiDma_Launch", "LogicSsiDma_Collect",
                          "logic_ssi_compare_report", "logic_adc_profile"}
    if variant in ("sync", "live", "music", "brake", "jog", "field", "step", "sweep", "player"):
        required |= {"CurrentSync_Poll", "sync_report", "TIM2_IRQHandler", "HAL_SPI_TransmitReceive",
                     "HAL_ADCEx_Calibration_Start"}
        forbidden |= names & {"MiniSpi_ReadDriver", "BoardCheck_ClearPor"}
        if variant != "player":
            forbidden |= names & {"MiniSpi_ReadEncoder"}
    else:
        forbidden |= names & {"CurrentSync_Poll", "sync_report"}
        forbidden |= {n for n in names if re.match("HAL_SPI_(Transmit|Receive)", n)}
    live = {"live_metrics", "live_frames"}
    brake = {"brake_report", "CurrentSync_FaultSnapshot"}
    jog = {"jog_once", "jog_preview", "jog_series", "jog_segments", "BenchJog_Poll"}
    player = {"player_report", "player_last", "player_input", "player_hw", "MotorPlayer_Poll",
              "MotorSong_Check", "MotorSong_Response", "MotorSong_Build"}
    if variant == "player":
        required |= player | {"BenchJog_Poll", "MiniSpi_ReadEncoder", "EncoderAudit_Poll", "encoder_audit"}
        forbidden |= names & (jog - {"BenchJog_Poll"})
    elif variant == "jog":
        required |= jog
    elif variant in ("field", "step", "sweep"):
        required |= {"jog_once", "jog_preview", "BenchJog_Poll"}
        forbidden |= names & {"jog_series", "jog_segments"}
    else:
        forbidden |= names & jog
    if variant != "player":
        forbidden |= names & player
    if variant in ("step", "sweep"):
        required |= {"step_report", "step_capture", "step_trace"}
    else:
        forbidden |= names & {"step_report", "step_capture", "step_trace"}
    if variant in ("brake", "jog", "field", "step", "sweep", "player"):
        required |= brake
    else:
        forbidden |= names & brake
    pulse = {"pulse_report", "PulseCheck_Poll", "StatorPulse_Next"}
    if variant == "pulse":
        required |= pulse | {"MiniScore_Next"}
        forbidden |= names & {"MiniFoc_Step", "MiniPlayback_Step", "MiniSpi_SyncDriver"}
    else:
        forbidden |= names & pulse
    music = {"music_report", "MiniSpi_StreamBegin", "MiniSpi_StreamRead", "MiniSpi_StreamEnd"}
    if variant == "music":
        required |= music
    else:
        forbidden |= names & music
    if variant in ("live", "music"):
        required.add("live_window")
    elif "live_window" in names:
        forbidden.add("live_window")
    if variant == "live":
        required |= live
    else:
        forbidden |= names & live
    forbidden |= names & {"BoardCheck_Poll", "BoardCheck_ClearPor", "board_check"}
    if variant != "shadow":
        forbidden |= names & boundary
        if variant == "pulse":
            forbidden |= names & (replay - {"MiniScore_Next"})
        elif variant != "music":
            forbidden |= names & (replay if variant != "live" else replay - {"MiniFoc_Step"})
        elif mode == "Debug":
            required |= replay | {"Recital_Start", "MusicCheck_Qualify", "RecitalModel_Tick"}
    else:
        required |= boundary
        # Release LTO may inline the entire controller into Shadow_Poll.
        if mode == "Debug":
            required |= replay
    if forbidden or required - names:
        raise ValueError(f"unexpected symbols {sorted(forbidden)}, missing {sorted(required - names)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host-gcc", help="native compiler, e.g. MinGW gcc.exe")
    parser.add_argument("--servo-instructions", action="store_true",
                        help="also run the Cortex-M3 mock-board comparison (Unicorn and pyelftools)")
    parser.add_argument("--input", type=Path, help="optional local MIDI or CSV in place of test stimuli")
    parser.add_argument("--reduce", action="store_true", help="allow explicitly reported voice reduction")
    args = parser.parse_args()
    env, native = tool_paths(args.host_gcc)
    BUILD.mkdir(exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="offline_", dir=BUILD))
    print(f"Evidence: {out}", flush=True)

    def run(*args, log="commands.log"):
        cmd = [os.fspath(arg) for arg in args]
        exe = shutil.which(cmd[0], path=env["PATH"])
        if exe is None:
            raise ValueError(f"missing tool {cmd[0]}")
        cmd[0] = exe
        proc = subprocess.run(cmd, cwd=ROOT, env=env, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, encoding="utf-8", errors="replace")
        with (out/log).open("a", encoding="utf-8") as f:
            f.write(f"$ {subprocess.list2cmdline(cmd)}\n{proc.stdout}\n")
        if proc.returncode:
            raise ValueError(proc.stdout[-2000:] + f"\nSee {out/log}")
        return proc.stdout

    host = BUILD / "play_host"
    run("cmake", "-S", "tests/host", "-B", host, "-G", "Ninja", f"-DCMAKE_C_COMPILER:FILEPATH={native}",
        "-DCMAKE_BUILD_TYPE=Release", f"-DPython3_EXECUTABLE={sys.executable}")
    run("cmake", "--build", host)
    tests = run("ctest", "--test-dir", host, "-V", "--no-tests=error", log="host.log")
    if not all(name in tests for name in ("servo_board", "servo_zero", "servo_frames", "servo_math", "servo_resources", "servo_runtime",
                                          "servo_field", "servo_monitor", "servo_reverse_adc",
                                          "servo_paired_adc", "servo_paired_field",
                                          "replay_pipeline", "midi_events", "playback", "shadow",
                                          "current_stats", "live_foc", "recital", "recording", "music_check",
                                          "stator_pulse", "jog_timing", "field_probe", "step_check", "sweep_check",
                                          "step_log", "motor_song", "motor_player", "motor_score",
                                          "diagnose_step", "player_menu", "motor_lab", "player_board",
                                          "encoder_audit", "alignment", "musicxml_events", "start_profile",
                                          "start_motion", "motor_motion", "motion_mailbox", "motion_runtime",
                                          "motion_command", "motion_service", "runtime_motion",
                                          "motion_client_native", "motion_console", "motion_stlink", "motion_manifest",
                                          "motion_endpoint", "motion_commission", "motion_cadence", "motion_pwm", "motion_guard",
                                          "motion_board", "motion_profile", "motion_panel", "motion_prepare",
                                          "encoder_stream", "motion_music", "music_runtime", "motion_music_host", "motion_snapshot_native", "motion_launcher",
                                          "electrical_phase", "encoderless", "encoderless_control",
                                          "sensored_tracking", "sensored_calibration", "mini_memory",
                                          "music_main_race", "motion_cpu_bench", "logic_ssi_timing",
                                          "logic_ssi_dma", "logic_ssi_timing_dma", "logic_adc_shutdown")):
        raise ValueError("required playback tests missing")
    print("\n".join(tests.strip().splitlines()[-3:]))
    digest = {}
    for variant in ("play", "shadow", "sync", "live", "music", "pulse", "brake", "jog", "field", "step", "sweep", "player", "motion"):
        for mode in ("Debug", "Release"):
            build = BUILD / (variant + "_" + mode.lower())
            elf = build / ("focd_mini.elf" if variant == "play" else f"focd_mini_{variant}.elf")
            opts = {"shadow": "FOCD_SHADOW", "live": "FOCD_LIVE_CHECK", "sync": "FOCD_SYNC_CHECK",
                    "music": "FOCD_MUSIC_CHECK", "pulse": "FOCD_PULSE_CHECK",
                    "brake": "FOCD_BRAKE_CHECK", "jog": "FOCD_JOG_CHECK",
                    "field": "FOCD_FIELD_CHECK", "step": "FOCD_STEP_CHECK", "sweep": "FOCD_SWEEP_CHECK",
                    "player": "FOCD_PLAYER", "motion": "FOCD_MOTION"}
            flags = [f"-D{flag}={'ON' if name == variant else 'OFF'}" for name, flag in opts.items()]
            run("cmake", "--preset", mode, "-B", build, *flags,
                "-DFOCD_BOARD_CHECK=OFF", "-DFOCD_POR_CHECK=OFF")
            run("cmake", "--build", build)
            if variant == "play":
                run("cmake", "--build", build, "--target", "focd_motion_stm32")
            verify_symbols(run("arm-none-eabi-nm", "--defined-only", elf, log="symbols.log"), variant, mode)
            if variant == "motion":
                if mode == "Release":
                    verify_ram_layout(run('arm-none-eabi-objdump', '-h', elf),
                                      run('arm-none-eabi-nm', '--defined-only', elf))
                candidate=out/('motion_'+mode.lower())
                candidate.mkdir()
                image=candidate/'focd_mini_motion.bin'
                listing=candidate/'symbols.txt'
                listing.write_text(run('arm-none-eabi-nm','-S','--defined-only',elf),encoding='utf-8')
                run('arm-none-eabi-objcopy','-O','binary',elf,image)
                manifest=candidate/'manifest.json'
                run(sys.executable,'-B','tools/motion_manifest.py',image,listing,'--output',manifest)
                run(sys.executable,'-B','tools/motion_stlink.py',manifest,'status','--check-files')
                template=run(sys.executable,'-B','tools/motion_profile.py','--template')
                (candidate/'installation_template.json').write_text(template,encoding='utf-8')
            digest[elf.relative_to(ROOT).as_posix()] = hashlib.sha256(elf.read_bytes()).hexdigest()
            print(run("arm-none-eabi-size", elf).strip().splitlines()[-1], flush=True)
    for preset, folder in (("MotionServo", "motion_servo"), ("MotionServoRipple", "motion_servo_ripple"),
                           ("MotionServoMonitor", "motion_servo_monitor"),
                           ("MotionServoField", "motion_servo_field"),
                           ("MotionRecital", "motion_recital")):
        build = BUILD / folder
        run("cmake", "--preset", preset, "-B", build, f"-DPython3_EXECUTABLE={sys.executable}")
        run("cmake", "--build", build)
        elf = build / "focd_mini_motion.elf"
        digest[elf.relative_to(ROOT).as_posix()] = hashlib.sha256(elf.read_bytes()).hexdigest()
        if preset == "MotionRecital":
            listing = run("arm-none-eabi-nm", "--defined-only", elf)
            verify_symbols(listing, "motion", "Release")
            verify_ram_layout(run("arm-none-eabi-objdump", "-h", elf), listing, recital=True)
            image = out / "motion_recital.bin"
            run("arm-none-eabi-objcopy", "-O", "binary", elf, image)
            if image.read_bytes() != (ROOT.parent/"motor_recital/focd_mini_motion.bin").read_bytes():
                raise ValueError("MotionRecital differs from the accepted recording image")
        else:
            report = (build/"resource_report.json").read_text(encoding="utf-8")
            stats = json.loads(report)
            if stats["profile"] != preset or hashlib.sha256((build/"focd_mini_motion.bin").read_bytes()).hexdigest() != stats["image_sha256"]:
                raise ValueError(f"{preset} BIN or compensation flag differs from the inspected ELF")
            if preset == "MotionServoMonitor":
                # Keep the three matching files together, separate from the frozen release.
                candidate = out / folder
                candidate.mkdir()
                image = candidate / "focd_mini_motion.bin"
                shutil.copyfile(build / image.name, image)
                listing = candidate / "symbols.txt"
                listing.write_text(run("arm-none-eabi-nm", "-S", "--defined-only", elf), encoding="utf-8")
                manifest = candidate / "manifest.json"
                run(sys.executable, "-B", "tools/motion_manifest.py", image, listing, "--output", manifest)
                run(sys.executable, "-B", "tools/motion_stlink.py", manifest, "status", "--check-files")
            name = {"MotionServo": "resource_report.json", "MotionServoRipple": "ripple_resources.json",
                    "MotionServoField": "field_resources.json", "MotionServoMonitor": "monitor_resources.json"}[preset]
            (out/name).write_text(report, encoding="utf-8")
            print(preset, stats["sram_bytes"], "bytes SRAM, offline checks only")
    if args.servo_instructions:
        print(run(sys.executable, "-B", "tools/measure_servo.py", "--host-gcc", native))
        shutil.copyfile(BUILD/"servo_test/instructions.json", out/"instructions.json")
    (out/"hashes.json").write_text(json.dumps(digest, indent=2), encoding="utf-8")
    replay = ["--input", args.input.resolve()] if args.input else ["--demo"]
    if args.reduce:
        replay.append("--reduce")
    print(run(sys.executable, "-B", "tools/replay.py", *replay, "--compare", "--fit",
              "--report", out/"report.html"))
    print(f"PASS (offline only) {out/'report.html'}")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as exc:
        sys.exit(f"offline verification failed: {exc}")
