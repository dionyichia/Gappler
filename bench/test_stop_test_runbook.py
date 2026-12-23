"""T3.6 stopping test: the results maths, and a guide whose commands can be pasted as they stand (stdlib, static)."""
import html
from pathlib import Path
import re
import subprocess
import sys
import unittest

REPO = Path(__file__).resolve().parents[1]
FOLDER = REPO / "docs/sherman_docs/t3.6"
sys.path.insert(0, str(FOLDER))
from stop_results import KINDS, analyse  # noqa: E402

TEXT = (FOLDER / "T3.6_STOP_TEST.html").read_text()
BLOCKS = [html.unescape(b) for b in re.findall(r'<pre class="cmd">(.*?)</pre>', TEXT, re.S)]


def trials(**change) -> list:
    row = {"fps": "60", "frames": "30", "before_cm": "20", "command_cm": "25", "rest_cm": "27"}
    rows = [dict(row, kind=kind) for kind in KINDS for _ in range(5)]
    rows[0].update(change)
    return rows


class ResultTests(unittest.TestCase):
    def test_good_trials_pass_with_the_right_numbers(self):
        lines, passed = analyse(trials())
        self.assertTrue(passed, lines)
        self.assertIn("speed  5.0 cm/s  time  0.50 s  distance  2.0 cm", lines[0])
        self.assertIn("at least 10 cm", lines[-2])  # 5 x 1.5 + 2 x 1.5 = 10.5, printed without decimals

    def test_each_limit_fails_the_test(self):
        for change, reason in (({"frames": "61"}, "time over"), ({"rest_cm": "30.1"}, "distance over"), ({"before_cm": "22"}, "too slow")):
            with self.subTest(change=change):
                lines, passed = analyse(trials(**change))
                self.assertFalse(passed)
                self.assertIn(reason, lines[0])

    def test_missing_trials_and_bad_rows_never_pass(self):
        self.assertFalse(analyse([])[1])
        self.assertFalse(analyse(trials()[1:])[1])
        for change in ({"kind": "brake"}, {"fps": "0"}, {"rest_cm": "nan"}, {"frames": ""}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                analyse(trials(**change))


class GuideTests(unittest.TestCase):
    def test_commands_parse_and_hold_no_placeholders(self):
        self.assertGreater(len(BLOCKS), 10)
        for block in BLOCKS:
            self.assertNotRegex(block, r"\.\.\.|<[A-Za-z_ -]+>|TODO")
            result = subprocess.run(["bash", "-n"], input=block, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr + block)

    def test_every_step_with_a_command_has_expected_and_if_not(self):
        steps = re.findall(r'<section class="step".*?</section>', TEXT, re.S)
        self.assertGreater(len(steps), 10)
        for step in steps:
            self.assertIn("Expect", step)
            self.assertIn("If not", step)

    def test_the_smoother_keeps_the_tested_limits_and_nothing_autonomous_starts(self):
        commands = "\n".join(BLOCKS)
        for needle in ("max_velocity:=[0.05,0.0,0.15]", "min_velocity:=[-0.05,0.0,-0.15]", "max_decel:=[-0.2,0.0,-0.6]", "velocity_timeout:=0.25"):
            self.assertIn(needle, commands)
        self.assertEqual(re.findall(r"ros2 launch (\S+ \S+)", commands), ["xpkg_demo bringup_basic_ctrl.launch.py"])
        self.assertEqual(re.findall(r"ros2 run (\S+)", commands), ["nav2_velocity_smoother"])
        for banned in ("topic pub", "action send_goal", "goal_pose", "pkill", "killall"):
            self.assertNotIn(banned, commands)

    def test_the_guide_quotes_the_script_limits(self):
        for needle in ("1.0 s", "5.0 cm"):
            self.assertIn(needle, TEXT)


if __name__ == "__main__":
    unittest.main()
