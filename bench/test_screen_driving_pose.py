"""T1.18: the FK screen for driving poses (bench/screen_driving_pose.py). Offline, stdlib only."""
import math
import unittest
from unittest import mock

import screen_driving_pose as screen

ZERO = (0.0,) * 6


class ForwardKinematics(unittest.TestCase):
    def test_home_matches_the_simulated_tf(self):
        # TF in simulation, mount z 0.48 (today 0.558, so +0.078 on z):
        # docs/bench-runs/2026-10-06-sherman-t5.4-full.txt "[PLACE] home (main)".
        # Link6 is the flange ("tool" in T1.3), grasp_frame is 0.1475 past it.
        # T1.3_HOME_POSE.md quotes grasp z 0.922 from another run, 3 mm above this FK. The
        # simulated arm settles within about 0.005 rad of HOME, so runs differ by 1 to 2 mm.
        link6 = screen.fk(screen.HOME)["Link6"]
        # x is measured from the arm base, which stood at 0.18 in that record.
        for offset, want in ((0.0, (screen.MOUNT_X + 0.250, -0.001, 1.102)),
                             (0.1475, (screen.MOUNT_X + 0.355, -0.002, 0.998))):
            got = screen.to_robot(screen.apply(link6, (0, 0, offset)))
            for g, w in zip(got, want):
                self.assertAlmostEqual(g, w, delta=0.002)

    def test_zero_pose_tip_height(self):
        # docs/task-log.html T5.10: "zero-pose tip at 1.556 m" is the grasp_frame point. The
        # finger meshes reach further, to the taped 1.57 m overall height.
        tip = screen.to_robot(screen.apply(screen.fk(ZERO)["Link6"], (0, 0, 0.1475)))
        self.assertAlmostEqual(tip[2], 1.556, delta=0.001)
        self.assertAlmostEqual(screen.evaluate(ZERO)["top_z"], 1.57, delta=0.005)

    def test_hand_derived_elbow_position(self):
        # q2 = 90 deg lays the 0.256 m upper arm flat, q1 = 90 deg turns it sideways.
        # Shoulder is 0.2405 above the arm base, mounted at (MOUNT_X, 0, 0.558) with yaw pi.
        q = (math.pi / 2, math.pi / 2, 0, 0, 0, 0)
        elbow = screen.to_robot(screen.apply(screen.fk(q)["Link3"], (0, 0, 0)))
        for got, want in zip(elbow, (screen.MOUNT_X, 0.256, 0.7985)):
            self.assertAlmostEqual(got, want, places=4)


class Screen(unittest.TestCase):
    def test_home_fails_the_footprint(self):
        result = screen.evaluate(screen.HOME)
        self.assertLess(result["clearance_mm"], 0)
        self.assertFalse(result["full"])
        self.assertFalse(result["walls"])

    def test_pose_near_a_joint_limit_is_rejected(self):
        near = (0, 0, 0, 0, 2.233 - 0.1, 0)
        result = screen.evaluate(near)
        self.assertAlmostEqual(result["margin"], 0.1, places=6)
        self.assertFalse(result["full"])
        self.assertTrue(screen.evaluate(near, margin=0.05)["margin_ok"])

    def test_wall_splits_a_rear_deck_pose(self):
        # Pose C of T1.18: folded over the rear deck, inside the base with the arm at 0.18 or 0.10.
        result = screen.evaluate((0.0, -1.676, 1.676, 0.0, 1.85, 1.571))
        self.assertTrue(result["full"], result)
        self.assertFalse(result["walls"], result)

    def test_recommended_poses_with_the_arm_at_the_photo_position(self):
        # T1.18_DRIVING_POSE.md: F and LOOK need the front wall moved, D2 fits today's walls.
        with mock.patch.object(screen, "MOUNT_X", 0.10):
            f = screen.evaluate([math.radians(a) for a in (0, -78, 78, 0, 112, 90)])
            look = screen.evaluate([math.radians(a) for a in (0, -60, 70, 0, 110, 90)])
            d2 = screen.evaluate([math.radians(a) for a in (-116, -18, 99, 0, 99, 150)])
        self.assertAlmostEqual(f["clearance_mm"], 37.9, delta=0.5)
        self.assertTrue(f["full"])
        self.assertFalse(f["walls"])
        self.assertTrue(look["full"])
        self.assertFalse(look["walls"])
        self.assertAlmostEqual(d2["clearance_mm"], 28.9, delta=0.5)
        self.assertTrue(d2["walls"])
        self.assertEqual(screen.self_hits(f["q"]) + screen.self_hits(look["q"]) + screen.self_hits(d2["q"]), [])

    def test_deck_floor(self):
        result = screen.evaluate((0.0, 1.9, 1.5, 0.0, 0.0, 0.0))
        self.assertFalse(result["deck_ok"])
        self.assertLess(result["deck_mm"], 0)
        self.assertFalse(result["full"])

    def test_self_hit_warning(self):
        self.assertEqual(screen.self_hits(ZERO), [])
        self.assertEqual(screen.self_hits(screen.HOME), [])
        # Elbow and wrist folded right back: the gripper is inside the upper arm or shoulder.
        self.assertTrue(screen.self_hits((0.0, 0.0, 2.3, 0.0, 2.2, 0.0)))


if __name__ == "__main__":
    unittest.main()
