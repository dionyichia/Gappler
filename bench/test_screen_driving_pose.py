"""T1.18: the FK screen for driving poses (bench/screen_driving_pose.py). Offline, stdlib only."""
import importlib.util
import math
import re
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
        # Pose C of T1.18, folded over the rear deck: refused by the old wall, inside the new one.
        q = (0.0, -1.676, 1.676, 0.0, 1.85, 1.571)
        self.assertTrue(screen.evaluate(q)["walls"])
        with mock.patch.object(screen, "WALL_X", 0.15):
            self.assertTrue(screen.evaluate(q)["full"])
            self.assertFalse(screen.evaluate(q)["walls"])

    def test_recommended_poses_with_the_arm_at_the_photo_position(self):
        # T1.18_DRIVING_POSE.md: all three fit the front wall at 0.35. At the old 0.15 only D2 did.
        with mock.patch.object(screen, "MOUNT_X", 0.10):
            f = screen.evaluate([math.radians(a) for a in (0, -78, 78, 0, 112, 90)])
            look = screen.evaluate([math.radians(a) for a in (0, -60, 70, 0, 110, 90)])
            d2 = screen.evaluate([math.radians(a) for a in (-116, -18, 99, 0, 99, 150)])
        self.assertAlmostEqual(f["clearance_mm"], 37.9, delta=0.5)
        self.assertTrue(f["full"])
        self.assertTrue(f["walls"])
        self.assertTrue(look["full"])
        self.assertTrue(look["walls"])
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


class DeckObstacles(unittest.TestCase):
    """The wall at 0.35 is only safe with the posts and deck in MoveIt's scene: both or neither (T1.18)."""
    ARM_X = 0.10    # where the boxes assume the arm stands (photos, T0.25k)
    PAD = 0.03      # the sim model's post positions are known to about 3 cm

    def setUp(self):
        self.boxes = {n: screen._value("grasp/grasp_config.yaml", n) for n in ("deck", "post_left", "post_right", "cross_beam")}
        self.sim = (screen.ROOT / "nav/robot_sim/config/sim_config.yaml").read_text()

    def sim_value(self, section, key):
        block = re.search(rf"^{section}:.*\n((?:[ #].*\n)+)", self.sim, re.M).group(1)
        return float(re.search(rf"^\s+{key}: ([-\d.]+)", block, re.M).group(1))

    def to_arm(self, x0, x1, y0, y1, z0, z1):
        """robot_base_link box -> arm base_link: the arm is turned by 180 degrees."""
        return (self.ARM_X - x1, self.ARM_X - x0, -y1, -y0, z0 - screen.MOUNT_Z, z1 - screen.MOUNT_Z)

    def assert_covers(self, name, part):
        for axis in range(3):
            self.assertLessEqual(self.boxes[name][2 * axis], part[2 * axis] + 1e-6, f"{name} axis {axis}")
            self.assertGreaterEqual(self.boxes[name][2 * axis + 1], part[2 * axis + 1] - 1e-6, f"{name} axis {axis}")

    def test_posts_are_covered_with_their_uncertainty(self):
        x, half, top = self.sim_value("posts", "x_m"), self.sim_value("posts", "size_m") / 2, self.sim_value("posts", "top_z_m")
        y = float(re.search(r"^    bottom_y_m: ([\d.]+)", self.sim, re.M).group(1))
        deck_top = self.sim_value("chassis", "collision_top_z_m")
        grow = half + self.PAD
        for name, side in (("post_left", y), ("post_right", -y)):
            self.assert_covers(name, self.to_arm(x - grow, x + grow, side - grow, side + grow, deck_top, top + self.PAD))

    @unittest.skipUnless(importlib.util.find_spec("yaml"), "needs PyYAML")
    def test_every_simulated_frame_part_is_inside_a_box(self):
        # Catches a part added to the simulated frame that MoveIt would not know about (the cross beam was one).
        import yaml
        spec = importlib.util.spec_from_file_location("frame_parts", screen.ROOT / "nav/robot_sim/launch/frame_parts.py")
        parts = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(parts)
        sim = yaml.safe_load(self.sim)
        for name, part in parts.frame_boxes(sim["frame"], sim["posts"], sim["chassis"], screen.MOUNT_Z).items():
            low, high = (lambda b: (b[::2], b[1::2]))(self.to_arm(*part[:6]))
            # 2 mm: the deck box stops that far below the arm's foot
            covered = [n for n, b in self.boxes.items() if all(
                b[2 * i] <= low[i] + 1e-6 and b[2 * i + 1] >= high[i] - 0.002 - 1e-6 for i in range(3))]
            with self.subTest(part=name):
                self.assertTrue(covered, f"{name} is in no box of deck_obstacles")

    def test_deck_covers_the_base_up_to_the_arm_foot(self):
        # 2 mm below the arm's foot, so the arm standing on its plate is not a collision.
        self.assert_covers("deck", self.to_arm(-0.26, screen.HALF_X, -screen.HALF_Y, screen.HALF_Y, 0.0, screen.MOUNT_Z - 0.002))
        self.assertLess(self.boxes["deck"][5], 0.0)

    def test_posts_stand_inside_the_front_wall(self):
        # A post outside the wall could be dropped without anything noticing.
        for name in ("post_left", "post_right"):
            self.assertLess(self.boxes[name][1], screen.WALL_X)

    def test_boxes_follow_the_arm_once_it_is_taped(self):
        # 0.18 is the untaped value, so if the tape confirms 0.18 this cannot tell: move the boxes by hand then.
        mount_x = screen._MOUNT["xyz_m"][0]
        self.assertIn(mount_x, (0.18, self.ARM_X), "arm mount changed: recompute deck_obstacles in grasp_config.yaml")


if __name__ == "__main__":
    unittest.main()
