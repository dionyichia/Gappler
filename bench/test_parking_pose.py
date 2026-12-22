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


def empty_room(size_m=6.0, resolution=0.05):
    """A free square map centred on (0, 0)."""
    n = round(size_m / resolution)
    return pp.Grid(resolution, n, n, -size_m / 2, -size_m / 2, [0] * (n * n))


def paint(grid, x0, y0, x1, y1, value=100):
    """Set every cell whose centre is inside the box."""
    for row in range(grid.height):
        for col in range(grid.width):
            x = grid.origin_x + (col + 0.5) * grid.resolution
            y = grid.origin_y + (row + 0.5) * grid.resolution
            if x0 <= x <= x1 and y0 <= y <= y1:
                grid.data[row * grid.width + col] = value
    return grid


OUTLINE = pp.Outline(front=0.23, rear=0.26, half_width=0.19, padding=0.03)


class OutlineCheck(unittest.TestCase):
    def clearance(self, grid, x=0.0, y=0.0, yaw=0.0):
        return pp.outline_clearance(x, y, yaw, OUTLINE, grid, 0.5)

    def test_obstacle_under_the_middle_is_a_hit(self):
        self.assertEqual(self.clearance(paint(empty_room(), 0, 0, 0.05, 0.05)), 0.0)

    def test_unknown_cell_counts_as_blocked(self):
        self.assertEqual(self.clearance(paint(empty_room(), 0, 0, 0.05, 0.05, value=-1)), 0.0)

    def test_leaving_the_map_counts_as_blocked(self):
        self.assertEqual(self.clearance(empty_room(), x=2.9), 0.0)

    def test_empty_room_gives_the_cap(self):
        self.assertEqual(self.clearance(empty_room()), 0.5)

    def test_gap_to_a_wall_is_measured_from_the_padded_front(self):
        # Wall starts at x = 0.50, padded front at 0.26: 0.24 m free. May read low, never high.
        gap = self.clearance(paint(empty_room(), 0.5, -3, 0.6, 3))
        self.assertLessEqual(gap, 0.24 + 1e-9)
        self.assertGreater(gap, 0.24 - 0.02)

    def test_outline_turns_with_the_robot(self):
        # A cell from y 0.25 to 0.30: free facing +x (half width 0.22), hit facing +y (front 0.26).
        grid = paint(empty_room(), 0.0, 0.25, 0.05, 0.30)
        self.assertGreater(self.clearance(grid, yaw=0.0), 0.0)
        self.assertEqual(self.clearance(grid, yaw=math.pi / 2), 0.0)

    def test_corner_of_a_cell_poking_in_is_a_hit(self):
        # The cell spans y 0.20 to 0.25 and the padded side is at 0.22: its centre is outside.
        self.assertEqual(self.clearance(paint(empty_room(), 0.0, 0.2, 0.05, 0.25)), 0.0)

    def test_broken_map_is_refused(self):
        for bad in (pp.Grid(0.05, 2, 2, 0, 0, [0]), pp.Grid(0.0, 1, 1, 0, 0, [0])):
            with self.assertRaises(ValueError):
                self.clearance(bad)


# Made-up numbers for these tests: the front face must be 0.40 to 0.52 m ahead of the arm axis,
# less when it is off to one side.
REACH = pp.ReachTable(sideways=(-0.2, 0.0, 0.2), nearest=(0.38, 0.40, 0.38),
                      farthest=(0.48, 0.52, 0.48))


class Reach(unittest.TestCase):
    def test_margin_is_the_distance_to_the_nearer_limit(self):
        self.assertAlmostEqual(pp.reach_margin(0.46, 0.0, REACH), 0.06)
        self.assertAlmostEqual(pp.reach_margin(0.50, 0.0, REACH), 0.02)

    def test_too_near_and_too_far_are_negative(self):
        self.assertLess(pp.reach_margin(0.39, 0.0, REACH), 0)
        self.assertLess(pp.reach_margin(0.53, 0.0, REACH), 0)

    def test_between_rows_the_stricter_row_counts(self):
        self.assertAlmostEqual(pp.reach_margin(0.46, 0.1, REACH), 0.02)
        self.assertAlmostEqual(pp.reach_margin(0.46, -0.1, REACH), 0.02)

    def test_further_sideways_than_the_table_is_out_of_reach(self):
        self.assertEqual(pp.reach_margin(0.46, 0.21, REACH), -math.inf)
        self.assertEqual(pp.reach_margin(0.46, -0.21, REACH), -math.inf)


class StopShift(unittest.TestCase):
    def test_stopping_short_leaves_the_robot_behind_the_goal(self):
        pose = pp.Pose(1.0, 2.0, math.pi / 2, 0.4)  # facing +y
        x, y = pp.stopped_at(pose, pp.Stop(short=0.10, left=0.03))
        self.assertAlmostEqual(x, 0.97)  # left of +y is -x
        self.assertAlmostEqual(y, 1.90)

    def test_front_face_seen_from_the_arm(self):
        # Perfect stop: 0.055 + 0.405 ahead of the arm axis, straight ahead.
        ahead, left = pp.front_face_from_arm(0.405, 0.055, 0.03, pp.Stop(0.0, 0.0))
        self.assertAlmostEqual(ahead, 0.46)
        self.assertAlmostEqual(left, 0.0)
        # 10 cm short: 10 cm further ahead.
        ahead, _ = pp.front_face_from_arm(0.405, 0.055, 0.03, pp.Stop(0.10, 0.0))
        self.assertAlmostEqual(ahead, 0.56)
        # Robot 12 cm too far left: the object is on its right.
        ahead, left = pp.front_face_from_arm(0.405, 0.055, 0.03, pp.Stop(0.0, 0.12))
        self.assertLess(left, 0)
        self.assertAlmostEqual(math.hypot(ahead, left), math.hypot(0.49, 0.12) - 0.03)


if __name__ == "__main__":
    unittest.main()
