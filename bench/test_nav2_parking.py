"""T12.6: Nav2 can park slowly beside an object, next to its normal driving. Static, runs nothing.

A goal parks when its behavior_tree field names nav_to_pose_parking.xml. With two goal checkers loaded, Nav2 Humble refuses a
FollowPath that names none (findGoalCheckerId in nav2_controller 1.1.20), so every tree we use must name both plugins.
"""
from pathlib import Path
import re
import unittest
import xml.etree.ElementTree as ET

from test_nav2_stall_recovery import settings

CONFIG = Path(__file__).resolve().parents[1] / "nav/robot_slam/config"
PARKING = "nav_to_pose_parking.xml"
SERVER = "controller_server.ros__parameters."


def plugins(text, kind):
    return re.findall(r'"([^"]+)"', re.search(rf"^    {kind}: \[(.*)\]", text, re.M)[1])


class ParkingTests(unittest.TestCase):
    files = ("nav2_params.yaml", "nav2_params_slow.yaml")

    def test_every_tree_names_a_controller_and_a_goal_checker_that_are_loaded(self):
        for name in self.files:
            text, params = (CONFIG / name).read_text(), settings(CONFIG / name)
            trees = {PARKING}
            for navigator in ("nav_to_pose", "nav_through_poses"):  # Nav2's own trees name no goal checker
                path = params[f"bt_navigator.ros__parameters.default_{navigator}_bt_xml"]
                self.assertTrue(path.startswith("$(find-pkg-share robot_slam)/config/"), path)
                trees.add(path.rsplit("/", 1)[1])
            for tree in sorted(trees):
                follow = list(ET.parse(CONFIG / tree).getroot().iter("FollowPath"))
                self.assertEqual(len(follow), 1, tree)
                want = ("ParkingPath", "parking_goal_checker") if tree == PARKING else ("FollowPath", "general_goal_checker")
                with self.subTest(params=name, tree=tree):
                    self.assertEqual((follow[0].get("controller_id"), follow[0].get("goal_checker_id")), want)
                    self.assertIn(want[0], plugins(text, "controller_plugins"))
                    self.assertIn(want[1], plugins(text, "goal_checker_plugins"))

    def test_multi_goal_tree_uses_our_robot_frame(self):
        # Its default is base_link, which we do not have, so every multi-goal drive aborted in the sim (2026-12-23).
        node = ET.parse(CONFIG / "nav_through_poses.xml").getroot().find(".//RemovePassedGoals")
        for name in self.files:
            self.assertEqual(node.get("robot_base_frame"), settings(CONFIG / name)["bt_navigator.ros__parameters.robot_base_frame"])

    def test_parking_uses_the_settings_that_were_measured(self):
        for name in self.files:
            with self.subTest(params=name):
                p = settings(CONFIG / name)
                self.assertEqual(p[SERVER + "ParkingPath.plugin"],
                                 "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController")
                self.assertEqual(p[SERVER + "ParkingPath.desired_linear_vel"], "0.05")
                self.assertEqual(p[SERVER + "parking_goal_checker.xy_goal_tolerance"], "0.03")
                self.assertEqual(p[SERVER + "parking_goal_checker.yaw_goal_tolerance"], "0.05")

    def test_parking_stays_inside_the_speeds_the_stopping_test_covers(self):
        limits = [float(v) for v in re.search(r"^    max_velocity: \[(.*)\]", (CONFIG / self.files[1]).read_text(), re.M)[1].split(",")]
        for name in self.files:
            p = settings(CONFIG / name)
            self.assertLessEqual(float(p[SERVER + "ParkingPath.desired_linear_vel"]), limits[0])
            self.assertLessEqual(float(p[SERVER + "ParkingPath.rotate_to_heading_angular_vel"]), limits[2])

    def test_a_failed_park_never_spins_or_backs_up_beside_the_furniture(self):
        tags = {node.tag for node in ET.parse(CONFIG / PARKING).getroot().iter()}
        self.assertFalse(tags & {"Spin", "BackUp", "DriveOnHeading"})


if __name__ == "__main__":
    unittest.main()
