"""Parking pose picker (T12.2): plain geometry, no ROS."""
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "shared"))

import parking_pose as pp  # noqa: E402

OBJECT_X, OBJECT_Y = 2.0, -1.0
ARM_FRONT_X = 0.18 + 0.055  # arm axis + black base front edge, from robot_base_link
HALF_DEPTH = 0.03           # half of a 6 cm box
GAPS = (0.38, 0.405, 0.43)


class Ring(unittest.TestCase):
    def setUp(self):
        self.ring = pp.make_ring(OBJECT_X, OBJECT_Y, ARM_FRONT_X, HALF_DEPTH, GAPS, 36)

    def test_108_different_poses(self):
        self.assertEqual(len(self.ring), 108)
        self.assertEqual(len({(round(p.x, 6), round(p.y, 6)) for p in self.ring}), 108)

    def test_pose_worked_out_by_hand(self):
        # Heading 0, middle gap: 0.235 + 0.405 + 0.03 = 0.67 m behind the object.
        pose = next(p for p in self.ring if p.yaw == 0.0 and p.gap == 0.405)
        self.assertAlmostEqual(pose.x, 1.33)
        self.assertAlmostEqual(pose.y, -1.0)

    def test_every_pose_faces_the_object_at_its_gap(self):
        for p in self.ring:
            # Drive forward from the robot centre to the object: we must land on it.
            forward = ARM_FRONT_X + p.gap + HALF_DEPTH
            self.assertAlmostEqual(p.x + forward * math.cos(p.yaw), OBJECT_X)
            self.assertAlmostEqual(p.y + forward * math.sin(p.yaw), OBJECT_Y)


if __name__ == "__main__":
    unittest.main()
