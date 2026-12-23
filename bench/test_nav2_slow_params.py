"""T3.6: nav2_params_slow.yaml is nav2_params.yaml with only the speed settings changed (stdlib, static)."""
import difflib
import math
from pathlib import Path
import re
import unittest

CONFIG = Path(__file__).resolve().parents[1] / "nav/robot_slam/config"
# The T3.4 keyboard limits, which the T3.6 stopping test measures: forward m/s, sideways, turn rad/s.
SLOW = {"vx_max": "0.05", "vx_std": "0.05", "wz_max": "0.15", "wz_std": "0.1", "model_dt": "0.2",
        "max_rotational_vel": "0.15", "min_rotational_vel": "0.05", "rotational_acc_lim": "0.4",
        "max_velocity": "[0.05, 0.0, 0.15]", "min_velocity": "[-0.05, 0.0, -0.15]",
        "max_accel": "[0.1, 0.0, 0.3]", "max_decel": "[-0.2, 0.0, -0.6]"}


def settings(text: str) -> list:
    """Lines without comments or blanks."""
    return [line for line in (re.sub(r"\s*#.*", "", raw).rstrip() for raw in text.splitlines()) if line]


def differences(normal: str, slow: str) -> tuple:
    """(lines only in normal, lines only in slow)"""
    diff = list(difflib.ndiff(settings(normal), settings(slow)))
    return [d[2:].strip() for d in diff if d[0] == "-"], [d[2:].strip() for d in diff if d[0] == "+"]


class SlowParamsTests(unittest.TestCase):
    normal, slow = ((CONFIG / name).read_text() for name in ("nav2_params.yaml", "nav2_params_slow.yaml"))

    def test_only_the_speed_settings_differ(self):
        removed, added = differences(self.normal, self.slow)
        self.assertEqual(sorted(added), sorted(f"{key}: {value}" for key, value in SLOW.items()))
        self.assertEqual(sorted(line.split(":")[0] for line in removed), sorted(SLOW))

    def test_a_change_made_in_one_file_only_is_caught(self):
        drifted = self.normal.replace("xy_goal_tolerance: 0.15", "xy_goal_tolerance: 0.10")
        self.assertNotEqual(drifted, self.normal)
        self.assertNotEqual(differences(drifted, self.slow), differences(self.normal, self.slow))

    def test_mppi_looks_as_far_ahead_as_at_normal_speed(self):
        def reach(text):
            return math.prod(float(re.search(rf"^      {key}: ([\d.]+)", text, re.M)[1]) for key in ("time_steps", "model_dt", "vx_max"))
        self.assertAlmostEqual(reach(self.slow), reach(self.normal))


if __name__ == "__main__":
    unittest.main()
