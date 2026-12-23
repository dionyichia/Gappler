"""Parking pose picker (T12.2): plain geometry, no ROS."""
import importlib.util
import json
import math
import re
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
                      farthest=(0.49, 0.52, 0.49))


class Reach(unittest.TestCase):
    def test_margin_is_the_distance_to_the_nearer_limit(self):
        self.assertAlmostEqual(pp.reach_margin(0.46, 0.0, REACH), 0.06)
        self.assertAlmostEqual(pp.reach_margin(0.50, 0.0, REACH), 0.02)

    def test_too_near_and_too_far_are_negative(self):
        self.assertLess(pp.reach_margin(0.39, 0.0, REACH), 0)
        self.assertLess(pp.reach_margin(0.53, 0.0, REACH), 0)

    def test_between_rows_the_stricter_row_counts(self):
        self.assertAlmostEqual(pp.reach_margin(0.46, 0.1, REACH), 0.03)
        self.assertAlmostEqual(pp.reach_margin(0.46, -0.1, REACH), 0.03)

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
        ahead, left = pp.front_face_from_arm(0.405, 0.18, 0.055, 0.03, pp.Stop(0.0, 0.0))
        self.assertAlmostEqual(ahead, 0.46)
        self.assertAlmostEqual(left, 0.0)
        # 10 cm short: 10 cm further ahead.
        ahead, _ = pp.front_face_from_arm(0.405, 0.18, 0.055, 0.03, pp.Stop(0.10, 0.0))
        self.assertAlmostEqual(ahead, 0.56)
        # Robot 12 cm too far left: the object is on its right.
        ahead, left = pp.front_face_from_arm(0.405, 0.18, 0.055, 0.03, pp.Stop(0.0, 0.12))
        self.assertLess(left, 0)
        self.assertAlmostEqual(math.hypot(ahead, left), math.hypot(0.49, 0.12) - 0.03)

    def test_a_left_turn_swings_the_object_to_the_right(self):
        # The robot turns about its own centre, 0.67 m from the object. The arm axis is 0.18 m ahead.
        turn = math.radians(5)
        ahead, left = pp.front_face_from_arm(0.405, 0.18, 0.055, 0.0, pp.Stop(0.0, 0.0, turn))
        self.assertAlmostEqual(ahead, 0.64 * math.cos(turn) - 0.18)
        self.assertAlmostEqual(left, -0.64 * math.sin(turn))


SMALL_STOPS = (pp.Stop(0.02, 0.01), pp.Stop(0.02, -0.01))


def settings(**changes):
    values = dict(n_angles=36, gaps=GAPS, arm_axis_x=0.18, arm_edge=0.055, outline=OUTLINE,
                  reach=REACH, stops=SMALL_STOPS, clearance_cap=0.5, travel_scale=5.0,
                  weights=(3.0, 2.0, 1.0))
    return pp.Settings(**{**values, **changes})


class Picker(unittest.TestCase):
    """The object is at (0, 0) and the robot starts at (-2, 0)."""

    def pick(self, room=None, mask=None, real_robot=False, **changes):
        return pp.pick_parking_poses((0.0, 0.0), HALF_DEPTH, (-2.0, 0.0), room or empty_room(),
                                     mask, settings(**changes), real_robot=real_robot)

    def test_every_pose_is_either_ranked_or_rejected_with_a_reason(self):
        ranked, risky, rejected = self.pick(room=paint(empty_room(), 0.4, -3, 0.5, 3))
        self.assertEqual(len(ranked) + len(risky) + len(rejected), 108)
        self.assertTrue(ranked)
        self.assertTrue(rejected)
        self.assertTrue(all(r.reason for r in rejected))

    def test_blocked_side_gives_poses_only_on_the_open_sides(self):
        # A wall right of the object, from x = 0.4: nobody can stand over there.
        ranked, risky, rejected = self.pick(room=paint(empty_room(), 0.4, -3, 0.5, 3))
        self.assertTrue(all(r.pose.x < 0.4 for r in ranked))
        east = [r for r in rejected if r.pose.yaw == math.pi]  # stands at +x, faces -x
        self.assertEqual(len(east), 3)
        self.assertTrue(all("obstacle" in r.reason for r in east))

    def test_best_first(self):
        scores = [r.score for r in self.pick()[0]]
        self.assertEqual(scores, sorted(scores, reverse=True))

    def test_shorter_drive_wins_when_the_rest_is_equal(self):
        best = self.pick(gaps=(0.405,))[0][0].pose
        self.assertEqual(best.yaw, 0.0)  # stands on the robot's own side

    def test_deeper_in_reach_wins_over_the_edge(self):
        # Front faces 0.435, 0.46 and 0.485 m from the axis. The table allows 0.40 to 0.52.
        best = self.pick(stops=())[0][0].pose
        self.assertEqual(best.gap, 0.405)

    def test_more_free_space_wins(self):
        weights = (0.0, 1.0, 0.0)
        room = paint(empty_room(), -3, 1.1, 3, 1.2)  # wall above the object
        best = self.pick(room=room, gaps=(0.405,), weights=weights)[0][0].pose
        self.assertLess(best.y, 0.3)

    def test_a_turn_turns_the_outline_and_does_not_slide_it(self):
        # Robot at (-0.67, 0) facing +x, padded side at y = 0.22. Something starts at y = 0.25, level
        # with the robot's centre. An 8 cm slide hits it, a 4.6 degree turn does not.
        room = paint(empty_room(), -0.70, 0.25, -0.65, 0.35)
        only = dict(room=room, gaps=(0.405,), n_angles=1)
        self.assertEqual(self.pick(stops=(pp.Stop(0.0, 0.08),), **only)[0], [])
        self.assertEqual(len(self.pick(stops=(pp.Stop(0.0, 0.0, 0.08),), **only)[0]), 1)
        # A 0.3 rad turn swings the front corner to (-0.49, 0.29), into this one.
        room = paint(empty_room(), -0.50, 0.25, -0.45, 0.35)
        only["room"] = room
        self.assertEqual(len(self.pick(stops=(), **only)[0]), 1)
        ranked, risky, _ = self.pick(stops=(pp.Stop(0.0, 0.0, 0.3),), **only)
        self.assertEqual(ranked, [])
        self.assertEqual(risky[0].reason, "outline hits an obstacle if it stops turned 17.2 degrees left")

    def test_risky_poses_work_on_a_perfect_stop_and_say_what_goes_wrong(self):
        ranked, risky, rejected = self.pick(stops=(pp.Stop(0.13, 0.0),))
        self.assertEqual((ranked, rejected), ([], []))
        self.assertEqual(len(risky), 108)
        self.assertTrue(all(r.survived == 0 for r in risky))

    def test_risky_pose_that_survives_more_stops_comes_first(self):
        # Gap 0.43 leaves 3.5 cm before the far limit, gap 0.38 leaves 3.5 cm before the near one.
        stops = (pp.Stop(0.05, 0.0), pp.Stop(0.04, 0.0), pp.Stop(-0.05, 0.0))
        risky = self.pick(stops=stops, gaps=(0.38, 0.43), n_angles=1)[1]
        self.assertEqual([r.pose.gap for r in risky], [0.38, 0.43])
        self.assertAlmostEqual(risky[0].survived, 2 / 3)
        self.assertAlmostEqual(risky[1].survived, 1 / 3)

    def test_blocked_on_a_perfect_stop_is_rejected_not_risky(self):
        _, risky, rejected = self.pick(room=paint(empty_room(), 0.4, -3, 0.5, 3))
        self.assertFalse([r for r in risky if r.pose.yaw == math.pi])
        self.assertTrue(all("if it stops" not in r.reason for r in rejected))

    def test_stop_error_out_of_reach_makes_it_risky_with_that_reason(self):
        ranked, risky, rejected = self.pick(stops=(pp.Stop(0.13, 0.0),))
        self.assertEqual(ranked, [])
        self.assertTrue(all(r.reason == "out of arm reach if it stops 13 cm short"
                            for r in risky), {r.reason for r in risky})

    def test_stop_error_into_an_obstacle_is_risky(self):
        # Pose facing +x stands at x = -0.67, its padded back at -0.96. Something is at -1.0:
        # clear on a perfect stop, hit when it stops 6 cm short.
        room = paint(empty_room(), -1.05, -0.05, -1.0, 0.05)
        only = dict(room=room, gaps=(0.405,), n_angles=1)
        self.assertEqual(len(self.pick(stops=(), **only)[0]), 1)
        ranked, risky, rejected = self.pick(stops=(pp.Stop(0.06, 0.0),), **only)
        self.assertEqual(ranked, [])
        self.assertEqual(risky[0].reason, "outline hits an obstacle if it stops 6 cm short")

    def test_clearance_is_the_worst_over_all_stops(self):
        # The padded back is at -0.96. A post ends at -1.10: 14 cm free, 8 cm when 6 cm short.
        room = paint(empty_room(), -1.15, -0.05, -1.1, 0.05)
        stops = (pp.Stop(0.06, 0.0), pp.Stop(0.0, 0.01))
        best = self.pick(room=room, gaps=(0.38,), n_angles=1, stops=stops)[0][0]
        # Gap 0.38 stands 2.5 cm nearer the object, so 0.165 m and 0.105 m.
        self.assertLessEqual(best.clearance, 0.105 + 1e-9)

    def test_furniture_mask_blocks_what_the_map_misses(self):
        mask = paint(empty_room(), 0.4, -3, 0.5, 3)
        ranked, risky, rejected = self.pick(mask=mask)
        self.assertTrue(all(r.pose.x < 0.4 for r in ranked))
        self.assertTrue(any("furniture" in r.reason for r in rejected))

    def test_real_robot_without_a_furniture_mask_gets_no_pose(self):
        ranked, risky, rejected = self.pick(real_robot=True)
        self.assertEqual((ranked, risky), ([], []))  # a risky pose needs the mask too
        self.assertEqual({r.reason for r in rejected}, {"no furniture mask"})
        self.assertTrue(self.pick(real_robot=True, mask=empty_room())[0])


@unittest.skipUnless(importlib.util.find_spec("yaml"), "PyYAML absent: config values not checked")
class Config(unittest.TestCase):
    def setUp(self):
        self.cfg = pp.settings_from_config()

    def test_reads_the_mount_and_the_approved_ring(self):
        self.assertEqual((self.cfg.n_angles, self.cfg.gaps), (36, (0.35, 0.38, 0.41)))
        self.assertAlmostEqual(self.cfg.arm_axis_x + self.cfg.arm_edge, ARM_FRONT_X)

    def test_outline_is_the_one_nav2_drives_with(self):
        nav2 = (ROOT / "nav/robot_slam/config/nav2_params.yaml").read_text()
        corners = json.loads(re.search(r'^ *footprint: "(.*)"', nav2, re.M)[1])
        padding = float(re.search(r"^ *footprint_padding: ([\d.]+)", nav2, re.M)[1])
        o = self.cfg.outline
        self.assertEqual({tuple(c) for c in corners},
                         {(x, y) for x in (o.front, -o.rear) for y in (o.half_width, -o.half_width)})
        self.assertEqual(o.padding, padding)

    def test_reach_table_rows_line_up(self):
        t = self.cfg.reach
        self.assertEqual(len(t.sideways), len(t.nearest))
        self.assertEqual(len(t.sideways), len(t.farthest))
        self.assertEqual(list(t.sideways), sorted(t.sideways))
        self.assertTrue(all(near < far for near, far in zip(t.nearest, t.farthest)))

    def test_never_farther_than_dions_45_cm_even_after_a_bad_stop(self):
        short = max(s.short for s in self.cfg.stops)
        self.assertGreaterEqual(short, 0.03)  # worst stop of the 2026-12-23 park-and-reach runs: 2.8 cm
        self.assertLessEqual(max(self.cfg.gaps) + short, 0.45)
        self.assertAlmostEqual(max(self.cfg.reach.farthest) - self.cfg.arm_edge, 0.45)

    def test_a_perfect_stop_leaves_poses_in_an_empty_room(self):
        ranked, _, _ = pp.pick_parking_poses((0.0, 0.0), HALF_DEPTH, (-2.0, 0.0), empty_room(), None,
                                          self.cfg._replace(stops=()), real_robot=False)
        self.assertEqual(len(ranked), 108)

    def test_the_configured_stop_errors_leave_poses_in_an_empty_room(self):
        self.assertTrue(self.cfg.stops)
        ranked, risky, rejected = pp.pick_parking_poses((0.0, 0.0), HALF_DEPTH, (-2.0, 0.0), empty_room(), None,
                                                 self.cfg, real_robot=False)
        self.assertTrue(ranked, (risky + rejected)[:1])
        self.assertTrue(any(stop.turn for stop in self.cfg.stops))


if __name__ == "__main__":
    unittest.main()
