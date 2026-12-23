"""L0: rooms and geometry of the park-and-reach simulation test (T12.5). No ROS."""
import importlib.util
import math
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "shared"), str(ROOT / "bench")]

import park_reach_scene as ps  # noqa: E402
import parking_pose as pp  # noqa: E402
from sim_footprint import clearance, world_shapes  # noqa: E402

ROOM = (ROOT / "nav/robot_sim/worlds/room.sdf").read_text()
YAML = importlib.util.find_spec("yaml")
CFG = pp.settings_from_config()._replace(arm_axis_x=0.10) if YAML else None  # the arm where the simulation puts it


def true_grid(scene):
    """A perfect 5 cm map of a scene, from the same world file Gazebo loads."""
    n, res = 130, 0.05
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "w.sdf"
        path.write_text(ps.world_sdf(scene, ROOM))
        shapes = [s for name, s in world_shapes(path).items() if name != "red_box"]
    data = [0] * (n * n)
    for shape in shapes:  # only the cells around each shape, not the whole room
        cols, rows = ([range(max(0, int((min(v) + 3.25) / res) - 1), min(n, int((max(v) + 3.25) / res) + 2))
                       for v in zip(*shape)])
        for row in rows:
            for col in cols:
                x, y = -3.25 + (col + 0.5) * res, -3.25 + (row + 0.5) * res
                if clearance((-0.025, 0.025, 0.025), (x, y, 0.0), shape) == 0:
                    data[row * n + col] = 100
    return pp.Grid(res, n, n, -3.25, -3.25, data)


class Rooms(unittest.TestCase):
    def test_every_scene_is_valid_and_starts_free(self):
        for name, scene in ps.SCENES.items():
            root = ET.fromstring(ps.world_sdf(scene, ROOM))
            names = [m.get("name") for m in root.iter("model")]
            self.assertEqual(len(names), len(set(names)))
            self.assertIn("red_box", names)
            self.assertNotIn("test_box", names)
            robot = (-0.26 - ps.BACK_UP, 0.23, 0.19)  # everywhere it is while backing up
            start = (0.0, 0.0, 0.0)
            with tempfile.TemporaryDirectory() as d:
                (Path(d) / "w.sdf").write_text(ps.world_sdf(scene, ROOM))
                for thing, shape in world_shapes(Path(d) / "w.sdf").items():
                    self.assertGreater(clearance(robot, start, shape), 0.2, (name, thing))

    def test_box_stands_on_the_table(self):
        for name, scene in ps.SCENES.items():
            x, y, yaw, length, width = scene.table
            dx, dy = scene.box[0] - x, scene.box[1] - y
            self.assertLess(abs(dx * math.cos(yaw) + dy * math.sin(yaw)), length / 2 - 0.05, name)
            self.assertLess(abs(dy * math.cos(yaw) - dx * math.sin(yaw)), width / 2 - 0.05, name)

    @unittest.skipUnless(YAML, "needs PyYAML")
    def test_both_rules_find_a_pose_in_every_scene(self):
        for name, scene in ps.SCENES.items():
            grid = true_grid(scene)
            for rule in ("picker", "nearest", "time"):
                pose, note = ps.choose(rule, scene, (-ps.BACK_UP, 0.0), grid, CFG)
                self.assertIsNotNone(pose, (name, rule, note))
                # On 2026-12-23 rooms where the point 1 m before the pose was beside the robot stalled Nav2.
                ahead = pose.x - math.cos(pose.yaw) + ps.BACK_UP
                aside = abs(pose.y - math.sin(pose.yaw))
                self.assertGreater(ahead, 1.2 * aside, (name, rule))

    @unittest.skipUnless(YAML, "needs PyYAML")
    def test_the_picker_aims_for_35_cm_where_the_room_allows_it(self):
        # Dion, 2026-12-23: 35 cm or less leaves both front and top grasps to choose from.
        farther = set()
        for name, scene in ps.SCENES.items():
            pose, note = ps.choose("picker", scene, (-ps.BACK_UP, 0.0), true_grid(scene), CFG)
            self.assertEqual(note, "safe", name)
            if pose.gap > 0.35:
                farther.add(name)
        self.assertEqual(farther, {"front_blocked", "deep_box"})  # no safe pose that close there

    @unittest.skipUnless(YAML, "needs PyYAML")
    def test_the_time_ranking_finds_a_safe_pose_in_every_scene(self):
        for name, scene in ps.SCENES.items():
            self.assertEqual(ps.choose("time", scene, (-ps.BACK_UP, 0.0), true_grid(scene), CFG)[1], "safe", name)

    @unittest.skipUnless(YAML, "needs PyYAML")
    def test_the_mask_keeps_the_robot_out_from_under_the_table(self):
        scene = ps.SCENES["plain"]
        grid = pp.Grid(0.05, 130, 130, -3.25, -3.25, [0] * 130 * 130)  # a map that missed the table
        pose, _ = ps.choose("nearest", scene, (0.0, 0.0), grid, CFG)
        self.assertLess(pose.x + 0.23 * math.cos(pose.yaw), 2.2 - 0.35)  # the table's near edge


class Replay(unittest.TestCase):
    def test_a_scene_seen_from_a_parked_robot_keeps_its_distances(self):
        scene, robot = ps.SCENES["front_blocked"], (1.2, 0.4, math.radians(-20))
        moved = ps.seen_from(scene, robot)
        for old, new in zip((scene.table, scene.box, *scene.clutter), (moved.table, moved.box, *moved.clutter)):
            self.assertAlmostEqual(math.dist(old[:2], robot[:2]), math.hypot(*new[:2]))
        self.assertAlmostEqual(moved.box[2] - moved.table[2], scene.box[2] - scene.table[2])
        ahead = scene._replace(box=(1.2 + math.cos(robot[2]), 0.4 + math.sin(robot[2]), 0.0))
        self.assertAlmostEqual(ps.seen_from(ahead, robot).box[0], 1.0)
        self.assertEqual(len(ET.fromstring(ps.world_sdf(moved, ROOM)).findall(".//sensor")),
                         len(ET.fromstring(ps.world_sdf(scene, ROOM)).findall(".//sensor")))

    def test_touches_are_named_with_their_stage(self):
        def line(sec, one, two, depth):
            return ('{"header":{"stamp":{"sec":"%d","nsec":500000000}},"contact":[{"collision1":{"name":"%s"},"collision2":{"name":"%s"},'
                    '"position":[{"x":0.4,"y":0.1,"z":0.7}],"depth":[%s]}]}' % (sec, one, two, depth))
        lines = [line(9, "table_top::link::collision", "robot_sim::Link6::palm", 0.001), "not json",
                 line(12, "red_box::link::collision", "robot_sim::Link6::finger", 0.002),
                 line(13, "red_box::link::collision", "robot_sim::Link6::finger", 0.004)]
        found = ps.touches(lines, [(5.0, "look"), (10.0, "path to 10 cm away"), (13.2, "straight in")])
        self.assertEqual([(t.thing, t.part, t.stage, t.first_s) for t in found],
                         [("table_top", "Link6::palm", "look", 9.5), ("red_box", "Link6::finger", "path to 10 cm away", 12.5),
                          ("red_box", "Link6::finger", "straight in", 13.5)])
        self.assertAlmostEqual(found[2].depth_mm, 4.0)
        # The fingers may touch the box on the way in. Anything touched before that is a fault.
        self.assertEqual([t.thing for t in ps.unwanted(found)], ["table_top", "red_box"])
        self.assertEqual(ps.unwanted(found[2:]), [])
        self.assertEqual(len(ps.unwanted([found[0]._replace(stage="straight in")])), 1)


class Grasps(unittest.TestCase):
    def test_square_grasp_from_the_front(self):
        tilt, turn, position, rows, z = ps.grasps((1.0, 0.0, 0.7), 0.0, 0.0)[0]
        self.assertEqual((tilt, turn), (0, 0.0))
        for got, want in zip(position, (1 - 0.1475, 0.0, 0.7)):
            self.assertAlmostEqual(got, want)
        for got, want in zip(z, (1.0, 0.0, 0.0)):
            self.assertAlmostEqual(got, want)
        self.assertAlmostEqual(rows[2][1], 1.0)  # Link6 y, where the camera sits, points up

    def test_rotations_are_right_handed_and_match_their_quaternion(self):
        for _, _, _, r, _ in ps.grasps((0.3, 0.2, 0.7), 0.7, 0.5):
            (a, b, c), (d, e, f), (g, h, i) = r
            self.assertAlmostEqual(a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g), 1.0)
            x, y, z, w = ps.quaternion(r)
            self.assertAlmostEqual(x * x + y * y + z * z + w * w, 1.0)
            back = ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
                    (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
                    (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))
            for got, want in zip(sum(back, ()), sum(r, ())):
                self.assertAlmostEqual(got, want)

    def test_the_palm_clears_the_box_in_every_grasp(self):
        # On 2026-12-23 every reach tilted 60 deg failed: aimed at the box's middle, the palm sat on its top corner.
        centre, half, top = (1.0, 0.0, 0.74), ps.BOX_SIDE / 2, 0.74 + ps.BOX_HEIGHT / 2
        for tilt, _, position, _, z in ps.grasps(centre, 0.0, 0.0):
            tip = [p + ps.TIP_FROM_LINK6 * d for p, d in zip(position, z)]
            self.assertLess(tip[2], top, tilt)  # still on the box
            for u in range(-6, 7):
                for v in range(0, 25):  # every 5 mm of the box, side view
                    x, h = centre[0] + u * half / 6, top - v * 0.005
                    back = (tip[0] - x) * z[0] + (tip[2] - h) * z[2]        # behind the fingertips, along the approach
                    aside = abs((x - tip[0]) * z[2] - (h - tip[2]) * z[0])  # off the approach line
                    self.assertFalse(back > ps.PALM_BACK and aside < ps.PALM_HALF_THICK, (tilt, u, v))

    def test_clutter_is_listed_for_moveit(self):
        for scene in ps.SCENES.values():
            self.assertEqual(len(ps.clutter_boxes(scene)), len(scene.clutter))
        (x, y, z), size = ps.clutter_boxes(ps.SCENES["front_blocked"])[0]
        self.assertEqual((x, y, z, size), (1.0, -0.6, 0.4, (0.3, 0.3, 0.8)))

    def test_turned_from_square(self):
        self.assertAlmostEqual(ps.turned_from_square(math.radians(10), 0.0), 10)
        self.assertAlmostEqual(ps.turned_from_square(math.radians(-100), 0.0), 10)
        self.assertAlmostEqual(ps.turned_from_square(0.0, math.radians(45)), 45)


if __name__ == "__main__":
    unittest.main()
