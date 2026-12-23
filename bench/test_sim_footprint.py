"""L0: the collision check of the simulated Nav2 test (T0.25a). Stdlib only."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sim_footprint import box, clearance, judge_world, world_shapes  # noqa: E402

WORLDS = Path(__file__).resolve().parents[1] / "nav/robot_sim/worlds"
ROBOT = (-0.26, 0.23, 0.19)  # rear x, front x, half width
BOX = box(1.5, 0.0, 0.5, 0.5)  # centre x, y, width, depth


class ClearanceTests(unittest.TestCase):
    def test_gap_straight_ahead(self):
        self.assertAlmostEqual(clearance(ROBOT, (0.5, 0.0, 0.0), BOX), 1.25 - 0.73)

    def test_overlap_is_zero(self):
        self.assertEqual(clearance(ROBOT, (1.1, 0.0, 0.0), BOX), 0.0)

    def test_turning_brings_a_corner_in(self):
        # 0.24 m beside the box: parallel it clears by 0.05 m, turned 45 degrees a corner is inside.
        self.assertAlmostEqual(clearance(ROBOT, (1.5, 0.49, 0.0), BOX), 0.05)
        self.assertEqual(clearance(ROBOT, (1.5, 0.49, math.pi / 4), BOX), 0.0)

    def test_crossing_with_no_corner_inside(self):
        self.assertEqual(clearance(ROBOT, (1.5, 0.0, math.pi / 2), box(1.5, 0.0, 0.1, 2.0)), 0.0)

    def test_tilted_box(self):
        # A 1 x 0.2 box turned 90 degrees stands across the robot's path: its near face is at x = 1.4.
        self.assertAlmostEqual(clearance(ROBOT, (0.5, 0.0, 0.0), box(1.5, 0.0, 1.0, 0.2, math.pi / 2)), 1.4 - 0.73)

    def test_every_world_has_four_walls_and_clear_start_and_goal(self):
        goals = {"room": (2.5, 0.0), "pillars": (2.4, 0.0), "doorway": (2.4, -0.6)}
        for world, goal in goals.items():
            with self.subTest(world=world):
                shapes = world_shapes(WORLDS / f"{world}.sdf")
                self.assertLessEqual({"wall_back", "wall_front", "wall_left", "wall_right"}, set(shapes))
                self.assertGreater(len(shapes), 4)
                for name, shape in shapes.items():
                    for point in ((0.0, 0.0), goal):
                        self.assertGreater(clearance(ROBOT, (*point, 0.0), shape), 0.1, (name, point))

    def test_cylinder_is_round(self):
        pillar = world_shapes(WORLDS / "pillars.sdf")["pillar_big"]  # radius 0.4 at (1.9, -0.9)
        self.assertAlmostEqual(clearance(ROBOT, (1.9 - 0.4 - 0.23 - 0.1, -0.9, 0.0), pillar), 0.1, places=2)


class VerdictTests(unittest.TestCase):
    """judge_world decides whether a world's result passes, is a recorded known failure, or fails the test."""
    KNOWN = {"pillars": "real settings clip the pillar (T3.10)"}

    def test_clean_pass(self):
        self.assertEqual(judge_world("room", None, self.KNOWN), ("PASS", True))

    def test_known_collision_is_an_expected_failure(self):
        self.assertEqual(judge_world("pillars", "the robot hit pillar_middle", self.KNOWN), ("XFAIL", True))

    def test_known_world_that_now_passes_fails_the_test(self):
        # So the list is cleaned up once the settings are fixed, instead of hiding a fix.
        self.assertEqual(judge_world("pillars", None, self.KNOWN), ("XPASS", False))

    def test_known_world_failing_another_way_still_fails(self):
        for error in ("no result after 120 s of simulation time", "Nav2 finished with status 6, not SUCCEEDED",
                      "true end position is 0.90 m from the goal"):
            self.assertEqual(judge_world("pillars", error, self.KNOWN), ("FAIL", False), error)

    def test_unknown_world_collision_fails(self):
        self.assertEqual(judge_world("room", "the robot hit test_box", self.KNOWN), ("FAIL", False))


if __name__ == "__main__":
    unittest.main()
