"""L0: ranking parking poses by expected time (T12.2). Plain geometry, no ROS."""
import importlib.util
import math
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "shared"), str(ROOT / "bench")]

import parking_pose as pp  # noqa: E402

YAML = importlib.util.find_spec("yaml")
CELLS = 120
FREE = pp.Grid(0.05, CELLS, CELLS, -3.0, -3.0, [0] * CELLS * CELLS)
OUTLINE = pp.Outline(front=0.23, rear=0.26, half_width=0.19, padding=0.03)
BASE = pp.Settings(n_angles=36, gaps=(0.35,), arm_axis_x=0.10, arm_edge=0.055, outline=OUTLINE, reach=None,
                   stops=(pp.Stop(0.03, 0.03, 0.081), pp.Stop(-0.03, -0.03, -0.081)), clearance_cap=0.5, travel_scale=5.0,
                   weights=(3, 2, 1))
AHEADS, LEFTS = (0.35, 0.40, 0.45, 0.50), (-0.2, -0.1, 0.0, 0.1, 0.2)


def shares(value):
    """A made-up reach table: value(ahead, left) at one height."""
    return pp.GraspShares((0.75,), AHEADS, LEFTS, {(0.75, a, l): value(a, l) for a in AHEADS for l in LEFTS})


def timing(share=lambda a, l: 0.5, **changes):
    values = dict(gaps=(0.34,), turns=(0.0,), shares=shares(share), draws=(pp.Stop(0.0, 0.0),), tries=5, retry_s=60.0,
                  speed=0.2, shortlist=20)
    return pp.TimeSettings(**(values | changes))


def rank(t, grid=FREE, mask=None, robot=(-2.0, 0.0), cfg=BASE, height=0.74, real_robot=False):
    return pp.rank_by_time((0.0, 0.0), height, 0.03, robot, grid, mask, cfg, t, real_robot=real_robot)


class Table(unittest.TestCase):
    def test_nearest_cell_and_nothing_outside(self):
        table = shares(lambda a, l: a + l)
        self.assertAlmostEqual(table.at(0.74, 0.41, 0.09), 0.50)
        self.assertEqual(table.at(0.74, 0.60, 0.0), 0.0)
        self.assertEqual(table.at(0.74, 0.40, 0.30), 0.0)

    def test_a_height_nobody_swept_is_refused(self):
        with self.assertRaises(ValueError):
            shares(lambda a, l: 1.0).at(0.40, 0.40, 0.0)

    def test_the_shipped_table_has_the_sweeps_numbers(self):
        table = pp.read_grasp_shares(ROOT / "nav/reach_table.csv")
        self.assertEqual((table.heights[0], table.heights[-1]), (0.70, 0.90))  # 5 cm above tables of 0.65 to 0.85 m
        self.assertEqual((len(table.aheads), len(table.lefts)), (15, 13))
        self.assertTrue(all(0 <= s <= 1 for s in table.cells.values()))
        self.assertGreater(table.at(0.74, 0.425, 0.0), table.at(0.74, 0.525, 0.0))


class Geometry(unittest.TestCase):
    def test_a_turned_pose_keeps_the_arm_at_its_distance(self):
        t = timing(turns=(-0.5, 0.0, 0.5))
        poses = pp.make_turned_ring(0.0, 0.0, BASE, 0.03, t)
        self.assertEqual(len(poses), 36 * 3)
        for p in poses:
            axis = p.x + 0.10 * math.cos(p.yaw), p.y + 0.10 * math.sin(p.yaw)
            self.assertAlmostEqual(math.hypot(*axis), 0.055 + 0.34 + 0.03)

    def test_object_seen_from_the_arm_after_a_stop(self):
        pose = pp.Pose(-0.525, 0.0, 0.0, 0.34)
        self.assertAlmostEqual(pp.object_from_arm((0.0, 0.0), pose, pp.Stop(0.0, 0.0), 0.10)[0], 0.425)
        ahead, left = pp.object_from_arm((0.0, 0.0), pose, pp.Stop(0.02, 0.01), 0.10)
        self.assertAlmostEqual(ahead, 0.445)
        self.assertAlmostEqual(left, -0.01)
        self.assertLess(pp.object_from_arm((0.0, 0.0), pose, pp.Stop(0.0, 0.0, 0.1), 0.10)[1], 0)


class ReachTablePicker(unittest.TestCase):
    """pick_from_table: the picker's own score, with the reach read from the sweep and turned headings (T12.2)."""

    def pick(self, share=lambda a, l: 0.5, turns=(0.0,), turn_weight=0.5, grid=FREE, mask=None, cfg=BASE, real_robot=False, **changes):
        t = timing(share, turns=turns, **changes)
        return pp.pick_from_table((0.0, 0.0), 0.74, 0.03, (-2.0, 0.0), grid, mask, cfg, t, turn_weight, real_robot=real_robot)

    def test_more_grasps_win_over_a_shorter_drive(self):
        cfg = BASE._replace(gaps=(0.30, 0.40))  # the object 0.385 or 0.485 m from the arm axis
        self.assertEqual(self.pick(lambda a, l: 0.9 if a < 0.43 else 0.2, cfg=cfg)[0][0].pose.gap, 0.30)
        self.assertEqual(self.pick(lambda a, l: 0.9 if a > 0.43 else 0.2, cfg=cfg)[0][0].pose.gap, 0.40)

    def test_straight_on_wins_unless_a_turn_clearly_helps(self):
        turns = (-0.4, 0.0, 0.4)
        turn = lambda share: abs(math.remainder(self._towards(self.pick(share, turns=turns)[0][0].pose), 2 * math.pi))
        self.assertAlmostEqual(turn(lambda a, l: 0.5), 0.0)
        self.assertAlmostEqual(turn(lambda a, l: 0.52 if l < -0.05 else 0.5), 0.0)
        self.assertAlmostEqual(turn(lambda a, l: 0.9 if l < -0.05 else 0.1), 0.4)

    def _towards(self, pose):
        axis = pose.x + 0.10 * math.cos(pose.yaw), pose.y + 0.10 * math.sin(pose.yaw)
        return pose.yaw - math.atan2(-axis[1], -axis[0])

    def test_no_grasp_at_all_is_rejected_and_none_after_a_bad_stop_is_risky(self):
        ranked, risky, rejected = self.pick(lambda a, l: 0.0)
        self.assertFalse(ranked or risky)
        self.assertEqual({r.reason for r in rejected}, {"out of arm reach"})
        far = BASE._replace(stops=(pp.Stop(0.05, 0.0),))
        ranked, risky, _ = self.pick(lambda a, l: 0.5 if a < 0.47 else 0.0, cfg=far)
        self.assertFalse(ranked)
        self.assertIn("5 cm short", risky[0].reason)

    def test_the_early_end_gives_the_same_best_as_a_full_search(self):
        grid = FREE._replace(data=[100 if 60 < i % CELLS < 75 and i // CELLS > 66 else 0 for i in range(CELLS * CELLS)])
        share = lambda a, l: 0.3 + abs(l) + (0.5 - a)
        short = self.pick(share, turns=(-0.4, 0.0, 0.4), grid=grid, shortlist=3)[0]
        full = self.pick(share, turns=(-0.4, 0.0, 0.4), grid=grid, shortlist=9999)[0]
        self.assertGreater(len(full), len(short))
        self.assertEqual(short[:3], full[:3])

    def test_the_mask_counts_and_the_real_robot_needs_one(self):
        blocked = FREE._replace(data=[100] * CELLS * CELLS)
        self.assertFalse(self.pick(mask=blocked)[0])
        self.assertEqual({r.reason for r in self.pick(real_robot=True)[2]}, {"no furniture mask"})


class Ranking(unittest.TestCase):
    def test_the_time_is_the_drive_plus_the_chance_of_a_retry(self):
        best = rank(timing())[0][0]
        drive = math.dist((-2.0, 0.0), best.pose[:2]) / 0.2
        self.assertAlmostEqual(best.fails, 0.5 ** 5)
        self.assertAlmostEqual(best.seconds, drive + 0.5 ** 5 * 60)

    def test_a_longer_drive_wins_when_it_leaves_enough_more_grasps(self):
        gaps = (0.32, 0.42)  # the object 0.405 or 0.505 m from the arm axis
        self.assertEqual(rank(timing(lambda a, l: 0.8 if a < 0.45 else 0.1, gaps=gaps))[0][0].pose.gap, 0.32)
        self.assertEqual(rank(timing(lambda a, l: 0.8, gaps=gaps))[0][0].pose.gap, 0.42)  # else the shorter drive

    def test_a_turned_heading_wins_when_the_arm_reaches_better_to_one_side(self):
        t = timing(lambda a, l: 0.9 if l < -0.05 else 0.05, turns=(-0.4, 0.0, 0.4))
        pose = rank(t)[0][0].pose
        self.assertLess(pp.object_from_arm((0.0, 0.0), pose, pp.Stop(0.0, 0.0), 0.10)[1], -0.05)

    def test_the_grasps_are_averaged_over_the_real_stops(self):
        t = timing(lambda a, l: 1.0 if a < 0.45 else 0.0, draws=(pp.Stop(0.0, 0.0), pp.Stop(0.06, 0.0)))
        self.assertAlmostEqual(rank(t)[0][0].fails, 0.5)

    def test_a_pose_that_can_never_grasp_is_rejected(self):
        ranked, risky, rejected = rank(timing(lambda a, l: 0.0))
        self.assertEqual((ranked, risky, len(rejected)), ([], [], 36))
        self.assertEqual(rejected[0].reason, "out of arm reach")

    def test_a_pose_that_a_bad_stop_drives_into_something_is_risky(self):
        # A wall 1 cm past the padded side of the robot facing +x.
        data = [100 if row * 0.05 - 3.0 >= 0.249 else 0 for row in range(CELLS) for _ in range(CELLS)]
        ranked, risky, _ = rank(timing(), FREE._replace(data=data))
        poses = {round(math.degrees(r.pose.yaw)): r for r in risky}
        self.assertIn(0, poses)
        self.assertIn("outline hits an obstacle if it stops", poses[0].reason)
        self.assertNotIn(0, {round(math.degrees(r.pose.yaw)) for r in ranked})

    def test_the_mask_counts_and_the_real_robot_needs_one(self):
        blocked = FREE._replace(data=[100] * CELLS * CELLS)
        self.assertEqual(rank(timing(), mask=blocked)[:2], ([], []))
        self.assertEqual(rank(timing(), real_robot=True)[2][0].reason, "no furniture mask")

    def test_best_first_and_only_the_shortlist(self):
        ranked, _, _ = rank(timing(shortlist=7))
        self.assertEqual(len(ranked), 7)
        self.assertEqual(ranked, sorted(ranked, key=lambda r: r.seconds))
        self.assertEqual(ranked, rank(timing(shortlist=36))[0][:7])


@unittest.skipUnless(YAML, "needs PyYAML")
class Config(unittest.TestCase):
    def test_reads_the_settings(self):
        t = pp.time_settings_from_config()
        self.assertEqual((len(t.turns), len(t.draws)), (5, 50))
        self.assertLess(abs(sum(d.short for d in t.draws) / 50 - 0.009), 0.01)
        self.assertEqual(t.draws, pp.time_settings_from_config().draws)  # the same pose every time


if __name__ == "__main__":
    unittest.main()
