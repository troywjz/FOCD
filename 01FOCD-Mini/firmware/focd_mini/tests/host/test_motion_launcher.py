"""Windows command wrappers: Python selection, argument quoting, and offline guard."""
from __future__ import annotations

import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / "tools"


def run_cmd(script: Path, *args: str, env: dict[str, str] | None = None) -> subprocess.CompletedProcess[str]:
    with tempfile.TemporaryDirectory(prefix="motion cmd runner ") as folder:
        runner = Path(folder) / "run.cmd"
        command = "call " + subprocess.list2cmdline([str(script), *args])
        runner.write_text("@echo off\r\n" + command + "\r\nexit /b %errorlevel%\r\n", encoding="ascii",newline="")
        return subprocess.run(
            [str(runner)], cwd=ROOT, env=env, text=True, capture_output=True, timeout=20,
        )


@unittest.skipUnless(os.name=='nt','Windows command launchers')
class MotionLauncherTests(unittest.TestCase):
    def environment(self, **overrides: str) -> dict[str, str]:
        env = os.environ.copy()
        env["FOCD_PYTHON"] = sys.executable
        env["FOCD_NO_PAUSE"] = "1"
        env.update(overrides)
        return env

    def test_explicit_python_preserves_quoted_arguments_and_exit_code(self) -> None:
        with tempfile.TemporaryDirectory(prefix="motion launcher ") as folder:
            script = Path(folder) / "argument probe.py"
            output = Path(folder) / "captured args.txt"
            script.write_text(
                "import pathlib, sys\n"
                "pathlib.Path(sys.argv[1]).write_text(sys.argv[2], encoding='utf-8')\n"
                "raise SystemExit(7)\n",
                encoding="utf-8",
            )
            result = run_cmd(TOOLS / "run_motion_python.cmd", str(script), str(output), "a value with spaces",
                             env=self.environment())
            self.assertEqual(result.returncode, 7, result.stdout + result.stderr)
            self.assertEqual(output.read_text(encoding="utf-8"), "a value with spaces")

    def test_invalid_explicit_python_fails_without_fallback(self) -> None:
        env = self.environment(FOCD_PYTHON=r"Z:\missing\python.exe")
        result = run_cmd(TOOLS / "run_motion_python.cmd", "-c", "raise SystemExit(19)", env=env)
        self.assertEqual(result.returncode, 2)
        self.assertIn("FOCD_PYTHON", result.stdout + result.stderr)

    def test_panel_manifest_with_spaces_reaches_python_without_starting_gui(self) -> None:
        with tempfile.TemporaryDirectory(prefix="motion manifest ") as folder:
            manifest = Path(folder) / "manifest name.json"
            result = run_cmd(TOOLS / "start_motion_panel.cmd", str(manifest),
                             env=self.environment(FOCD_NO_PAUSE="1"))
            self.assertEqual(result.returncode, 2, result.stdout + result.stderr)
            self.assertIn(manifest.name, result.stdout + result.stderr)

    def test_offline_check_rejects_missing_files_before_running_python(self) -> None:
        with tempfile.TemporaryDirectory(prefix="motion offline ") as folder:
            manifest = Path(folder) / "missing manifest.json"
            score = Path(folder) / "missing score.json"
            result = run_cmd(TOOLS / "check_motion_offline.cmd", str(manifest), str(score),
                             env=self.environment(FOCD_PYTHON=r"Z:\also_missing\python.exe"))
            self.assertEqual(result.returncode, 2)
            self.assertIn("Manifest file not found", result.stdout + result.stderr)


if __name__ == "__main__":
    unittest.main()
