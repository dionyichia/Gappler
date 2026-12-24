"""L0: the random-room comparison of parking rules (T12.2), mainly its judge. No ROS."""
import importlib.util
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "shared"), str(ROOT / "bench")]

import parking_compare as pc  # noqa: E402
import parking_pose as pp  # noqa: E402
import park_reach_scene as ps  # noqa: E402

# A table across the robot's way, its near edge at x 1.0, with the box 12 cm in.
SCENE = ps._scene((1.35, 0.0), -90, 0.0, 0.12, 0)
TABLE = pc.box(*SCENE.table[:2], *SCENE.table[3:], SCENE.table[2])
GOOD = pp.Pose(1.12 - 0.03 - 0.35 - 0.055 - pc.ARM_X, 0.0, 0.0, 0.35)
PERFECT = pp.Stop(0.0, 0.0)


def judged(pose, stops=(PERFECT,), floor=None):
    floor = pc.reachable_floor([TABLE], (-1.2, 0.0)) if floor is None else floor
    return pc.judge(pose, SCENE, 0.70, [TABLE], floor, stops)


class Judge(unittest.TestCase):
    def test_a_good_pose_succeeds(self):
        result = judged(GOOD)
        self.assertEqual((result["get_there"], result["touched"], result["success"]), (1, 0.0, 1.0))
        self.assertGreater(result["grasps"], 1)

    def test_overshooting_into_the_table_is_a_touch_and_not_a_success(self):
        result = judged(GOOD, (PERFECT, pp.Stop(-0.20, 0.0)))  # 18.5 cm are free in front of the robot
        self.assertEqual((result["touched"], result["success"]), (0.5, 0.5))

    def test_too_far_away_or_turned_away_reaches_nothing(self):
        self.assertEqual(judged(GOOD._replace(x=GOOD.x - 0.5))["success"], 0.0)
        self.assertEqual(judged(GOOD._replace(yaw=math.pi))["success"], 0.0)

    def test_a_pose_the_robot_cannot_drive_to_fails(self):
        self.assertEqual(judged(GOOD, floor=set())["success"], 0.0)

    def test_the_arm_is_stopped_by_a_block_in_its_way(self):
        joints = (0.0, -1.0, -1.0, 0.0, 0.0, 0.0)
        start, end, _ = pc.arm_lines(joints)[1]
        middle = [(a + b) / 2 for a, b in zip(start, end)]
        block = (middle[0], middle[1], 0.3, 0.05, 0.05, middle[2] - 0.05, middle[2] + 0.05)
        self.assertTrue(pc.arm_touches(joints, [block]))
        self.assertFalse(pc.arm_touches(joints, [(5.0, *block[1:])]))

    def test_blocks_are_seen_from_the_arm(self):
        x, y, yaw, *_ , low, high = pc.blocks_from((0.5, 0.0, 0.0), SCENE, 0.70)[0]
        self.assertAlmostEqual(x, -(1.35 - 0.5 - pc.ARM_X))  # base_link x points to the robot's back
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(high, 0.70 - pc.ARM_Z)


@unittest.skipUnless(importlib.util.find_spec("yaml"), "needs PyYAML")
class Fallback(unittest.TestCase):
    def test_the_farther_gap_is_used_only_where_nothing_closer_is_safe(self):
        cfg, t, weight = pc.settings()
        deep = ps._scene((1.35, 0.0), -90, 0.0, 0.29, 0)
        for scene, gap_is_far in ((SCENE, False), (deep, True)):
            for rule in ("table_far", "time_far"):
                pose, _, _ = pc.choose(rule, scene, 0.70, pc.paint([]), pc.paint([TABLE]), cfg, t, weight)
                self.assertEqual(pose.gap == pc.FALLBACK_GAP, gap_is_far, rule)


class Rooms(unittest.TestCase):
    def test_same_seed_same_room_and_every_kind_works(self):
        for kind in pc.KINDS:
            for seed in range(3):
                scene, top = pc.make_room(kind, seed)
                self.assertEqual((scene, top), pc.make_room(kind, seed))
                self.assertTrue(0.65 <= top <= 0.85)
                start = (-ps.BACK_UP, 0.0, 0.0)
                self.assertTrue(all(pc.clearance(pc.ROBOT, start, pc.box(*c)) > 0.3 for c in scene.clutter))

    def test_a_random_room_can_be_named_for_gazebo(self):
        scene, top = ps.room("deep-212")
        self.assertEqual((scene, top), pc.make_room("deep", 212))
        self.assertEqual(ps.room("plain"), (ps.SCENES["plain"], ps.TABLE_TOP_Z))
        for wrong in ("nothing", "deep-x", "wide-3"):
            with self.assertRaises(KeyError):
                ps.room(wrong)

    @unittest.skipUnless(importlib.util.find_spec("yaml"), "needs PyYAML")
    def test_picker_both_can_be_chosen_in_the_gazebo_test(self):
        scene, top = ps.room("deep-212")
        table = pc.box(*scene.table[:2], *scene.table[3:], scene.table[2])
        grid = pc.paint([pc.box(*c) for c in scene.clutter])
        cfg = pc.settings()[0]
        self.assertIsNone(ps.choose("picker", scene, (-ps.BACK_UP, 0.0), grid, cfg)[0])
        pose, note = ps.choose("picker_both", scene, (-ps.BACK_UP, 0.0), grid, cfg)
        self.assertEqual((pose.gap, note), (pc.FALLBACK_GAP, "risky"))  # as in the 200-room comparison

    def test_the_map_marks_what_is_there_and_a_wall_closes_the_floor(self):
        grid = pc.paint([pc.box(1.0, 0.0, 0.1, 5.9)])
        self.assertEqual(grid.data[60 * pc.SIZE + 80], 100)
        self.assertEqual(grid.data[60 * pc.SIZE + 40], 0)
        floor = pc.reachable_floor([pc.box(1.0, 0.0, 0.1, 5.9)], (-1.2, 0.0))
        self.assertIn(60 * pc.SIZE + 40, floor)
        self.assertNotIn(60 * pc.SIZE + 100, floor)

    def test_the_measured_stops_include_the_map_jumps(self):
        stops = pc.read_stops()
        self.assertGreater(len(stops), 150)
        self.assertLess(min(s.short for s in stops), -0.09)  # metres past the goal


if __name__ == "__main__":
    unittest.main()
