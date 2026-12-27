"""Host-only console tests; subprocess creation is mocked throughout."""
from pathlib import Path
import signal
import subprocess
import sys
import unittest
from unittest.mock import Mock, call, patch

TOOLS = Path(__file__).resolve().parents[2] / "tools"
sys.path.insert(0, str(TOOLS))
import player_menu  # noqa: E402


class PlayerMenuTests(unittest.TestCase):
    def setUp(self):
        self.menu = player_menu.PlayerMenu(python="test-python", root=Path("portable"))
        self.menu.score = Path("portable/recital.csv")

    def test_command_is_argument_vector_without_shell(self):
        argv = self.menu.command("status", "--score", "a b.csv")
        self.assertEqual(argv[:2], ["test-python", "-B"])
        self.assertEqual(Path(argv[2]), Path("portable/motor_lab.py"))
        self.assertEqual(argv[3:], ["status", "--score", "a b.csv"])

    @patch.object(player_menu.subprocess, "Popen")
    def test_status_has_selected_parameters_and_no_drive(self, popen):
        child = Mock(); child.wait.return_value = 0; popen.return_value = child
        self.menu.axis, self.menu.level = "W", "2"
        self.menu.run_action("status")
        argv = popen.call_args.args[0]
        self.assertEqual(argv[:2], ["test-python", "-B"])
        self.assertEqual(Path(argv[2]), Path("portable/motor_lab.py"))
        self.assertEqual(argv[3:], ["status", "--score", str(Path("portable/recital.csv")),
                                    "--axis", "W", "--level", "2"])
        self.assertNotIn("--drive", argv)
        self.assertNotIn("shell", popen.call_args.kwargs)

    @patch.object(player_menu.subprocess, "Popen")
    def test_program_and_reset_confirmation_flags(self, popen):
        child = Mock(); child.wait.return_value = 0; popen.return_value = child
        self.menu.run_action("program", confirm="program")
        self.menu.run_action("reset", confirm="reset")
        self.assertIn("--confirm-program", popen.call_args_list[0].args[0])
        self.assertIn("--confirm-reset", popen.call_args_list[1].args[0])

    @patch.object(player_menu.subprocess, "Popen")
    def test_drive_actions_and_recording_use_single_local_process(self, popen):
        child = Mock(); child.wait.return_value = 0; popen.return_value = child
        self.menu.run_action("pilot", drive=True)
        self.menu.run_action("play", drive=True)
        self.menu.run_script("check_recording.py", "take.wav", "recital.csv", "--auto-offset")
        self.assertIn("--drive", popen.call_args_list[0].args[0])
        self.assertIn("--drive", popen.call_args_list[1].args[0])
        third = popen.call_args_list[2].args[0]
        self.assertEqual(Path(third[2]), Path("portable/check_recording.py"))
        self.assertEqual(third[3:], ["take.wav", "recital.csv", "--auto-offset"])
        self.assertEqual(popen.call_count, 3)

    @patch.object(player_menu.subprocess, "Popen")
    def test_ctrl_c_is_forwarded_and_child_is_waited(self, popen):
        child = Mock(); child.wait.side_effect = [KeyboardInterrupt(), 0]; popen.return_value = child
        self.assertEqual(self.menu.run("status"), 0)
        child.send_signal.assert_called_once_with(signal.CTRL_C_EVENT if sys.platform == "win32" else signal.SIGINT)
        self.assertEqual(child.wait.call_count, 2)

    @patch.object(player_menu.subprocess, "Popen")
    def test_failed_child_is_not_retried(self, popen):
        child = Mock(); child.wait.return_value = 3; popen.return_value = child
        self.assertEqual(self.menu.run("offline"), 3)
        self.assertEqual(popen.call_count, 1)

    def test_invalid_input_reprompts_then_accepts(self):
        with patch("builtins.input", side_effect=["x", "v"]), patch("builtins.print") as out:
            value = player_menu.ask_choice("轴", ("U", "V", "W"), "U")
        self.assertEqual(value, "V")
        self.assertTrue(any("输入无效" in str(c) for c in out.call_args_list))

    @patch.object(player_menu.subprocess, "Popen")
    def test_split_and_doctor_are_offline(self, popen):
        child = Mock()
        child.wait.return_value = 0
        popen.return_value = child
        with patch("builtins.input", side_effect=["13", "14", "Y", "N", "0"]):
            self.menu.menu()
        first, second = [entry.args[0] for entry in popen.call_args_list]
        self.assertEqual(first[-1],"doctor")
        self.assertIn("--parts", second)
        self.assertIn("--melody", second)
        self.assertNotIn("--omit-short", second)
        self.assertNotIn("--drive", first+second)
        self.assertEqual(self.menu.score.name,"part_001.csv")

    @patch.object(player_menu.subprocess, "Popen")
    def test_menu_requires_exact_confirmation_words(self, popen):
        child = Mock(); child.wait.return_value = 0; popen.return_value = child
        with patch("builtins.input", side_effect=["5", "flash", "9", "no", "0"]):
            self.menu.menu()
        popen.assert_not_called()


if __name__ == "__main__":
    unittest.main(verbosity=2)
