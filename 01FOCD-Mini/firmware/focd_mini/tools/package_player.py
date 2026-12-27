"""Build a portable Windows player kit. Never connects to a target."""
from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import zipfile

import motor_lab
from verify_offline import BUILD, ROOT, tool_paths, verify_symbols

FILES = ("motor_lab.py", "motor_score.py", "player_menu.py", "start_player.cmd", "musicxml_events.py",
         "midi_events.py", "replay.py", "simulate_motor.py", "check_recording.py", "render_score.py",
         "check_step.py", "analyze_alignment.py", "diagnose_step.py")


def write_kit(dest, env, native):
    def run(*args):
        executable = shutil.which(str(args[0]), path=env["PATH"])
        if not executable:
            raise ValueError(f"tool unavailable: {args[0]}")
        return subprocess.run([executable, *map(str, args[1:])], cwd=ROOT, env=env, check=True,
                              stdout=subprocess.PIPE, encoding="utf-8", errors="replace").stdout

    elf = BUILD / "player_release" / "focd_mini_player.elf"
    listing = run("arm-none-eabi-nm", "-S", "--defined-only", elf)
    verify_symbols(listing, "player", "Release")
    symbols = {}
    for line in listing.splitlines():
        parts = line.split()
        if len(parts) != 4 or parts[3] not in motor_lab.SIZES:
            continue
        a, length, kind, name = parts
        if int(length,16) != motor_lab.SIZES[name] or kind not in ("B","D"):
            raise ValueError(f"unexpected size or linkage for {name}")
        symbols[name] = int(a,16)
    if set(symbols) != set(motor_lab.SIZES):
        raise ValueError("incomplete player symbols")
    run("arm-none-eabi-objcopy", "-O", "binary", elf, dest/"player.bin")
    trace = BUILD / "play_host/song_trace.exe"
    strip = native.with_name("strip.exe")
    if strip.exists():
        run(strip, "--strip-all", "-o", dest/"song_trace.exe", trace)
    else:
        shutil.copyfile(trace, dest/"song_trace.exe")
    for name in FILES:
        source = ROOT / "tools" / name
        if name.endswith(".cmd"):
            (dest/name).write_bytes(source.read_text(encoding="utf-8").replace("\n", "\r\n").encode("ascii"))
        else:
            shutil.copyfile(source, dest/name)
    for source in (ROOT/"tests/host/recital.csv", ROOT/"scores/tone.csv", ROOT/"scores/glass_steps.csv"):
        shutil.copyfile(source, dest/source.name)
    shutil.copyfile(ROOT/"PLAYER.md", dest/"README.md")
    shutil.copyfile(ROOT.parents[1]/"docs"/"motor_player.drawio", dest/"motor_player.drawio")
    for name in ("encoder_rework.md","encoder_fixture.html","simplefoc_review.md"):
        shutil.copyfile(ROOT.parents[1]/"docs"/name, dest/name)
    shutil.copyfile(ROOT.parents[1]/"hardware"/"SCH_Schematic1_1-P1.png",dest/"schematic.png")
    guide = dest/"encoder_rework.md"
    guide.write_text(guide.read_text(encoding="utf-8").replace("../hardware/SCH_Schematic1_1-P1.png",
                                                            "schematic.png"),encoding="utf-8")
    licenses = dest/"licenses"
    licenses.mkdir()
    paths = {"project": ROOT.parents[2]/"LICENSE", "cmsis": ROOT/"Drivers/CMSIS/LICENSE.txt",
             "device": ROOT/"Drivers/CMSIS/Device/ST/STM32F1xx/LICENSE.txt",
             "hal": ROOT/"Drivers/STM32F1xx_HAL_Driver/LICENSE.txt"}
    for label, src in paths.items():
        shutil.copyfile(src, licenses/(label+".txt"))
    hashes = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
              for p in sorted(dest.iterdir()) if p.is_file()}
    manifest = dict(abi=1, target="STM32F103TBU6", symbols=symbols, sha256=hashes)
    (dest/"manifest.json").write_text(json.dumps(manifest, indent=2)+"\n", encoding="ascii")
    motor_lab.load_kit(dest)
    # Exercise the shipped, stripped binary from the portable folder only.
    preview = dest/"preview"
    preview.mkdir()
    for score in ("tone.csv", "recital.csv", "glass_steps.csv"):
        for level in ("1", "2"):
            print(run(sys.executable, "-B", dest/"motor_lab.py", "offline", "--score", dest/score,
                      "--level", level).strip().splitlines()[1])
        # Generate the audition from actual planner events. No recording or
        # playback APIs are invoked. The comparison audio is labelled as such.
        stem = Path(score).stem
        wav = preview/(stem+"_simulation.wav")
        with tempfile.TemporaryDirectory(prefix="song_") as tmp:
            data = Path(tmp)/"music.bin"
            run(sys.executable,"-B",dest/"motor_score.py",dest/score,"--output",data)
            report = Path(tmp)/"model.json"
            run(sys.executable,"-B",dest/"simulate_motor.py",data,"--exe",dest/"song_trace.exe",
                "--wav",wav,"--json",report)
            stats = json.loads(report.read_text(encoding="utf-8"))
        checks = json.loads(run(sys.executable,"-B",dest/"check_recording.py",wav,dest/score,"--auto-offset"))
        if not checks["pass"] or len(checks["notes"]) != stats["note_count"]:
            raise ValueError("simulated signal and expected pitches differ")
        public = {k: stats[k] for k in ("note_count", "window_count", "pulse_count",
                  "peak_phase_current_ma", "model_limit", "wav_note")}
        public["simulated_pitch_check"] = checks
        (preview/(stem+"_model.json")).write_text(json.dumps(public, indent=2)+"\n", encoding="ascii")
    # No interactive command and no real probe operation, even when connected.
    menu = subprocess.run([sys.executable, "-B", "player_menu.py"], input=b"0\n", cwd=dest,
                          env=env, capture_output=True, timeout=15)
    if menu.returncode:
        raise ValueError("portable console failed its no-hardware exit check")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host-gcc", help="path to native Windows GCC")
    parser.add_argument("--personal-score",type=Path,help="include a private local arrangement, never enabled by default")
    parser.add_argument("--label",default="personal",help="ASCII folder name for personal arrangement")
    args = parser.parse_args()
    env, native = tool_paths(args.host_gcc)
    env.update(PYTHONUTF8="1", PYTHONDONTWRITEBYTECODE="1")
    subprocess.run([sys.executable,"-B",ROOT/"tools/verify_offline.py","--host-gcc",native],
                   env=env, cwd=ROOT, check=True)
    # Version each delivery. Repackaging cannot overwrite a user's songs or logs.
    folder = Path(tempfile.mkdtemp(prefix="player_release_", dir=BUILD))
    dest = folder/"FOCD_Mini_Player"
    dest.mkdir()
    write_kit(dest, env, native)
    if args.personal_score:
        if not args.label.isascii() or not args.label.replace("_","").isalnum():
            raise ValueError("use a short ASCII label with letters, numbers and underscores")
        arranged = folder/"arrangement"
        subprocess.run([sys.executable,"-B",dest/"render_score.py",args.personal_score.resolve(),arranged,
                        "--melody","--octave-fit"],cwd=dest,env=env,check=True)
        shutil.copytree(arranged/"parts",dest/"scores"/args.label)
        shutil.copyfile(arranged/"simulation.wav",dest/"preview"/(args.label+"_simulation.wav"))
        shutil.copyfile(arranged/"verification.json",dest/"preview"/(args.label+"_verification.json"))
    archive = folder/"FOCD_Mini_Player.zip"
    with zipfile.ZipFile(archive, "x", compression=zipfile.ZIP_DEFLATED) as z:
        for p in sorted(dest.rglob("*")):
            if p.is_file():
                z.write(p, p.relative_to(folder))
    with zipfile.ZipFile(archive) as z:
        if z.testzip() is not None:
            raise ValueError("archive verification failed")
    (BUILD/"PLAYER_KIT.txt").write_text(dest.relative_to(BUILD).as_posix()+"\n", encoding="ascii")
    print(f"Verified portable player: {archive}")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, subprocess.SubprocessError, motor_lab.LabError) as e:
        sys.exit(str(e))
