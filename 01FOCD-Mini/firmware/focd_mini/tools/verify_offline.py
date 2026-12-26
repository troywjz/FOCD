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
    for name in ["cmake", "ctest", "ninja", "arm-none-eabi-gcc", "arm-none-eabi-nm", "arm-none-eabi-size"]:
        if not shutil.which(name, path=env["PATH"]):
            raise ValueError(f"missing installed tool: {name}")
    return env, native


def verify_symbols(text, shadow, mode):
    names = {line.split()[-1] for line in text.splitlines() if line.strip()}
    required = {"Drive_ForceOff", "HAL_IWDG_Refresh", "BenchSafety_Poll", "HAL_GPIO_EXTI_Callback"}
    replay = {"MiniPlayback_Step", "MiniFoc_Step", "MiniScore_Next"}
    boundary = {"Shadow_Poll", "shadow_report", "frames", "stimulus"}
    forbidden = {n for n in names if re.search(
        r"^HAL_((TIM|ADC).*_Start|CAN_Start|FLASH(Ex)?_(Program|Erase)|SPI_(Transmit|Receive))", n)}
    forbidden |= names & {"BoardCheck_Poll", "BoardCheck_ClearPor", "board_check"}
    if not shadow:
        forbidden |= names & (replay | boundary)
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
    if not all(name in tests for name in ("replay_pipeline", "midi_events", "playback", "shadow")):
        raise ValueError("required playback tests missing")
    print("\n".join(tests.strip().splitlines()[-3:]))
    digest = {}
    for shadow in (False, True):
        for mode in ("Debug", "Release"):
            build = BUILD / (("shadow_" if shadow else "play_") + mode.lower())
            elf = build / ("focd_mini_shadow.elf" if shadow else "focd_mini.elf")
            run("cmake", "--preset", mode, "-B", build, "-DFOCD_SHADOW=" + ("ON" if shadow else "OFF"),
                "-DFOCD_BOARD_CHECK=OFF", "-DFOCD_POR_CHECK=OFF")
            run("cmake", "--build", build)
            verify_symbols(run("arm-none-eabi-nm", "--defined-only", elf, log="symbols.log"), shadow, mode)
            digest[elf.relative_to(ROOT).as_posix()] = hashlib.sha256(elf.read_bytes()).hexdigest()
            print(run("arm-none-eabi-size", elf).strip().splitlines()[-1], flush=True)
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
