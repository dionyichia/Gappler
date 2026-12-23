"""Nav2 frees a stuck MPPI plan (T3.10). Static, runs nothing.

MPPI on Humble keeps its last plan and only forgets it after reset_period (1.0 s) without a call. Nav2's stock recovery retries
within milliseconds, so a stuck plan survives it. Our behaviour tree pauses first. The settings and the pause only work together.
"""
from pathlib import Path
import re
import unittest
import xml.etree.ElementTree as ET

CONFIG = Path(__file__).resolve().parents[1] / "nav/robot_slam/config"
TREE = "nav_to_pose_stall_recovery.xml"
SLOWEST_TEST_SPEED = 0.05  # m/s, the attended test limit (T3.4)
MPPI_RESET_PERIOD = 1.0  # nav2_mppi_controller 1.1.20 default; our file does not set it


def settings(path):
    """{"node.ros__parameters.group.key": "text"} of a ROS parameter file. Stdlib, since PyYAML is not everywhere. Skips lists."""
    out, parents = {}, []
    for line in path.read_text().splitlines():
        m = re.match(r"^( *)([A-Za-z_]+):(?: +([^#\n]*?))? *(?:#.*)?$", line)
        if not m:
            continue
        indent, key, value = len(m[1]), m[2], m[3]
        parents = [p for p in parents if p[0] < indent] + [(indent, key)]
        if value:
            out[".".join(name for _, name in parents)] = value.strip("\"'")
    return out


class StallRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.params = settings(CONFIG / "nav2_params.yaml")

    def test_path_align_weight(self):
        self.assertEqual(self.params["controller_server.ros__parameters.FollowPath.PathAlignCritic.cost_weight"], "5.0")

    def test_progress_checker_uses_names_humble_reads(self):
        prefix = "controller_server.ros__parameters.progress_checker."
        self.assertEqual({k[len(prefix):]: v for k, v in self.params.items() if k.startswith(prefix)}, {
            "plugin": "nav2_controller::SimpleProgressChecker",
            "required_movement_radius": "0.5", "movement_time_allowance": "30.0"})

    def test_progress_limit_leaves_room_for_the_slow_first_robot_test(self):
        # 10 s needed 0.05 m/s without a pause, so Nav2 stopped a healthy robot 8 times in one drive (findings 2.12).
        prefix = "controller_server.ros__parameters.progress_checker."
        needed = float(self.params[prefix + "required_movement_radius"]) / SLOWEST_TEST_SPEED
        self.assertGreaterEqual(float(self.params[prefix + "movement_time_allowance"]), 2 * needed)

    def test_bt_navigator_loads_our_tree_from_the_installed_package(self):
        # navigation_launch.py reads the file with allow_substs=True, so the path works on any computer.
        self.assertEqual(self.params.get("bt_navigator.ros__parameters.default_nav_to_pose_bt_xml"),
                         "$(find-pkg-share robot_slam)/config/" + TREE)

    def test_every_costmap_clear_after_a_failed_drive_is_followed_by_a_long_enough_pause(self):
        self.assertNotIn("controller_server.ros__parameters.FollowPath.reset_period", self.params)
        root = ET.parse(CONFIG / TREE).getroot()
        follow = root.find(".//RecoveryNode[@name='FollowPath']")
        self.assertEqual([child.tag for child in follow], ["FollowPath", "Sequence"])
        for sequence in (follow[1], root.find(".//Sequence[@name='ClearingActions']")):
            self.assertEqual([child.tag for child in sequence][-2:], ["ClearEntireCostmap", "Wait"])
            self.assertGreater(float(sequence[-1].get("wait_duration")), MPPI_RESET_PERIOD)


if __name__ == "__main__":
    unittest.main()
