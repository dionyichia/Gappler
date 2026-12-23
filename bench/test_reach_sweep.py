"""L0: arm geometry of the reach sweep (T12.1). No ROS."""
import math
import random
import re
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "bench")]

import reach_sweep as rs  # noqa: E402


def off(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


class Arm(unittest.TestCase):
    def test_lengths_and_limits_are_the_urdfs(self):
        text = re.sub(r"<!--.*?-->", "", (ROOT / "arm/vendor/rm_description/urdf/rm_65.urdf.xacro").read_text(), flags=re.S)
        for i, (xyz, _, limit) in enumerate(rs.CHAIN, 1):
            joint = re.search(rf'name="joint{i}".*?</joint>', text, re.S)[0]
            self.assertEqual(tuple(float(v) for v in re.search(r'xyz="([^"]*)"', joint)[1].split()), xyz, i)
            self.assertAlmostEqual(float(re.search(r'upper="([^"]*)"', joint)[1]), limit, msg=i)

    def test_every_pose_the_arm_can_take_is_found_again(self):
        dice = random.Random(1)
        for _ in range(500):
            joints = [dice.uniform(-limit, limit) for *_, limit in rs.CHAIN]
            position, rows = rs.fk(joints)
            found = rs.ik(position, rows)
            self.assertTrue(found, joints)
            for q in found:
                p, r = rs.fk(q)
                self.assertLess(off(p, position), 1e-6)
                self.assertLess(max(off(a, b) for a, b in zip(r, rows)), 1e-6)
                self.assertTrue(all(abs(v) <= limit for v, (*_, limit) in zip(q, rs.CHAIN)))
            same = [q for q in found if max(abs(math.remainder(a - b, 2 * math.pi)) for a, b in zip(q, joints)) < 1e-4]
            self.assertTrue(same or abs(joints[4]) < 1e-3, joints)

    def test_out_of_reach_gives_nothing(self):
        self.assertEqual(rs.ik((-1.0, 0.0, 0.3), rs.grasp((1.0, 0, 0.3), 0, 0, 1)[1]), [])


class Grasps(unittest.TestCase):
    def test_a_front_grasp_points_ahead_of_the_robot_and_a_top_grasp_down(self):
        # The robot looks along -x of the arm's base_link, and its left is -y.
        position, rows = rs.grasp((0.45, 0.10, 0.2), 0, 0, 1)
        self.assertLess(off([r[2] for r in rows], (-1, 0, 0)), 1e-9)
        self.assertLess(off(position, (-0.45 + rs.TIP, -0.10, 0.2)), 1e-9)
        position, rows = rs.grasp((0.45, 0.10, 0.2), 90, 0, 1)
        self.assertLess(off([r[2] for r in rows], (0, 0, -1)), 1e-9)
        self.assertLess(off(position, (-0.45, -0.10, 0.2 + rs.TIP)), 1e-9)

    def test_fingers_close_sideways(self):
        for tilt in rs.TILTS:
            self.assertAlmostEqual(rs.grasp((0.45, 0, 0.2), tilt, 0, 1)[1][2][0], 0.0)

    def test_the_straight_way_in_is_continuous(self):
        way = rs.ways_in((0.45, 0.0, 0.20), 45, 0)
        self.assertTrue(way)
        for margin, steps in way:
            self.assertGreater(margin, 0)
            for a, b in zip(steps, steps[1:]):
                self.assertLess(max(abs(math.remainder(x - y, 2 * math.pi)) for x, y in zip(a, b)), rs.MAX_JUMP)
        self.assertEqual([m for m, _ in way], sorted((m for m, _ in way), reverse=True))

    def test_no_level_grasp_straight_ahead_up_close(self):
        # The forearm folds back to 45 deg at most, so joints 4 to 6 stay 18 cm or more from the shoulder.
        self.assertEqual(rs.ways_in((0.45, 0.0, 0.20), 0, 0), [])
        self.assertTrue(rs.ways_in((0.60, 0.0, 0.20), 0, 0))

    def test_a_shorter_way_in_reaches_farther(self):
        # Straight down on a 75 cm table, 35 cm ahead of the arm axis: too high up with 10 cm to come down.
        point = (0.35, 0.0, 0.75 + rs.ABOVE_TABLE - 0.558)
        self.assertEqual(rs.ways_in(point, 90, 0, 0.10), [])
        self.assertTrue(rs.ways_in(point, 90, 0, 0.0))

    def test_grid_covers_dions_distances_and_the_tables(self):
        self.assertLessEqual(min(rs.AHEAD), 0.055 + 0.25 + 0.03)   # a 25 cm gap, grasped 3 cm behind the front face
        self.assertGreaterEqual(max(rs.AHEAD), 0.055 + 0.50 + 0.03)
        self.assertEqual((min(rs.TABLES), max(rs.TABLES)), (0.65, 0.85))


if __name__ == "__main__":
    unittest.main()
