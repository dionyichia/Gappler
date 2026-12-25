"""LiDAR self-filter (T3.12): the robot's own frame goes, everything a margin away from it stays. No ROS.

Shapes come from the simulation model (nav/robot_sim), so these tests read the same files the launch does.
Needs numpy and PyYAML, as the node and its launch do. Without them the tests are skipped.
"""
import ast
import importlib.util
import json
import math
from pathlib import Path
import re
import struct
import sys
import tempfile
import time
import unittest

REPO = Path(__file__).resolve().parents[1]
SCRIPT = REPO / "nav/robot_slam/scripts/self_filter.py"
try:
    import numpy as np
    import yaml
except ImportError:
    np = None


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


sys.path.insert(0, str(SCRIPT.parent))  # self_filter imports the CustomMsg decoder beside it
sys.path.insert(0, str(REPO / "shared"))
sys.path.insert(0, str(REPO / "bench"))
from test_fastlivo_launch_wiring import assigned, calls, const, kw, parse, returned_names  # noqa: E402

MARGIN = 0.025


def custom_msg(points, frame=b"livox_frame\0"):
    """CustomMsg CDR bytes from (offset_time, x, y, z, reflectivity, tag, line) tuples."""
    head = struct.pack("<iII", 12, 34, len(frame)) + frame
    head += b"\0" * (-len(head) % 8) + struct.pack("<QIB3xI", 99, len(points), 1, len(points))
    body = b"".join(struct.pack("<IfffBBBx", *p) for p in points)
    return b"\0\1\0\0" + head + (body[:-1] if points else b"")


@unittest.skipIf(np is None, "needs numpy and PyYAML")
class BodyShape(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.f = load("self_filter", SCRIPT)
        parts = load("frame_parts", REPO / "nav/robot_sim/launch/frame_parts.py")
        import gappler_common
        geometry = gappler_common.config()["geometry"]
        cls.lidar = geometry["lidar_mount"]["xyz_m"]
        settings = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())
        model = (settings["frame"], settings["posts"], settings["chassis"], geometry["arm_mount"]["xyz_m"][2])
        cls.parts = parts.frame_boxes(*model)
        cls.boxes = np.array(parts.body_boxes(*model)).reshape(-1, 6)

    def hits(self, points, margin=MARGIN):
        return self.f.inside_boxes(np.array(points, float), self.boxes, margin)

    def test_every_frame_part_is_in_the_shape(self):
        self.assertEqual(len(self.boxes), len(self.parts) + 1)  # + the chassis box
        for name, box in self.parts.items():
            middle = [(box[0] + box[1]) / 2, (box[2] + box[3]) / 2, (box[4] + box[5]) / 2]
            self.assertTrue(self.hits([middle], 0.0)[0], name)

    def test_points_on_the_surface_of_every_part_go(self):
        for name, (x0, x1, y0, y1, z0, z1, _) in self.parts.items():
            y, z = (y0 + y1) / 2, (z0 + z1) / 2
            self.assertTrue(self.hits([[x0, y, z], [x1, y, z], [(x0 + x1) / 2, y0, z], [(x0 + x1) / 2, y1, z]]).all(), name)

    def test_the_margin_is_the_line(self):
        front = self.boxes[:, 1].max()  # the front-most face of the robot
        self.assertEqual(self.hits([[front + MARGIN - 0.002, 0, 0.1], [front + MARGIN + 0.002, 0, 0.1]]).tolist(), [True, False])

    def test_a_table_leg_20_cm_from_the_lidar_stays(self):
        ahead = [[self.lidar[0] + 0.2, y, z] for y in (-0.05, 0, 0.05) for z in (0.2, 0.3, 0.6)]
        self.assertFalse(self.hits(ahead).any())

    def test_a_box_beside_the_robot_stays(self):
        side = self.boxes[:, 3].max() + 0.05  # 5 cm from the side of the robot
        self.assertFalse(self.hits([[0.1, side, 0.3], [0.1, -side, 0.3], [-0.2, side, 0.3]]).any())

    def test_no_return_and_nan_points_are_left_alone(self):
        origin = [self.lidar, [math.nan, 0, 0], [math.inf, 0, 0]]  # (0, 0, 0) in the LiDAR frame means no return
        self.assertFalse(self.hits(origin).any())


@unittest.skipIf(np is None, "needs numpy and PyYAML")
class Messages(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.f = load("self_filter", SCRIPT)

    def test_custom_msg_keeps_the_rest_byte_for_byte(self):
        points = [(i * 1000, float(i), -1.0, 0.5, i, 16, i % 4) for i in range(5)]
        for frame in (b"livox_frame\0", b"f\0", b"abcdef\0"):
            for keep in ([1, 0, 1, 1, 0], [0, 1, 1, 0, 1], [1] * 5, [0] * 5):
                with self.subTest(frame=frame, keep=keep):
                    want = custom_msg([p for p, k in zip(points, keep) if k], frame)
                    self.assertEqual(self.f.keep_custom(custom_msg(points, frame), np.array(keep, bool)), want)

    def test_real_custom_msg_bytes_survive_when_nothing_is_removed(self):
        for fixture in json.loads((REPO / "bench/golden/livox_custom_msg.json").read_text())["fixtures"]:
            raw = bytes.fromhex(fixture["cdr_hex"])
            self.assertEqual(self.f.keep_custom(raw, np.ones(fixture["point_num"], bool)), raw)


def stl(points):
    """Binary STL with one triangle per three points."""
    out = b"\0" * 80 + struct.pack("<I", len(points) // 3)
    for i in range(0, len(points), 3):
        out += struct.pack("<12fH", 0, 0, 0, *points[i], *points[i + 1], *points[i + 2], 0)
    return out


ARM = """<robot name="r">
<link name="base_link"><collision><geometry><mesh filename="file://{mesh}"/></geometry></collision></link>
<link name="Link1"><collision><origin xyz="0 0 1" rpy="0 0 1.5707963"/><geometry><mesh filename="file://{mesh}"/></geometry></collision></link>
<link name="cam"><collision><origin xyz="1 0 0"/><geometry><box size="0.2 0.4 0.6"/></geometry></collision></link>
<link name="tool"/>{extra}</robot>"""


@unittest.skipIf(np is None, "needs numpy and PyYAML")
class ArmShape(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.f = load("self_filter", SCRIPT)

    def boxes(self, extra=""):
        with tempfile.NamedTemporaryFile(suffix=".STL") as mesh:
            mesh.write(stl([(0, 0, 0), (0.1, 0, 0), (0, 0.2, 0.3)]))
            mesh.flush()
            return self.f.link_boxes(ARM.format(mesh=mesh.name, extra=extra))

    def test_each_link_with_a_shape_gets_the_box_around_it(self):
        boxes = self.boxes()
        self.assertEqual(sorted(boxes), ["Link1", "base_link", "cam"])
        np.testing.assert_allclose(boxes["base_link"], [[0, 0.1, 0, 0.2, 0, 0.3]], atol=1e-6)
        np.testing.assert_allclose(boxes["Link1"], [[-0.2, 0, 0, 0.1, 1, 1.3]], atol=1e-6)  # turned 90 deg, 1 m up
        np.testing.assert_allclose(boxes["cam"], [[0.9, 1.1, -0.2, 0.2, -0.3, 0.3]], atol=1e-6)

    def test_an_unknown_shape_is_refused_by_name(self):
        with self.assertRaisesRegex(ValueError, "odd"):
            self.boxes('<link name="odd"><collision><geometry><capsule radius="1" length="1"/></geometry></collision></link>')

    def test_the_box_follows_the_link(self):
        """A link 1 m ahead of the LiDAR, then moved 0.5 m left: only the points at its present place go."""
        boxes = {"Link1": np.array([[-0.05, 0.05, -0.05, 0.05, -0.05, 0.05]])}
        points = np.array([[1, 0, 0], [1, 0.5, 0]], float)
        for y, want in ((0.0, [True, False]), (0.5, [False, True])):
            pose = np.eye(4)
            pose[:3, 3] = [1, y, 0]  # the link in the cloud frame
            self.assertEqual(self.f.on_robot(points, [(np.linalg.inv(pose), boxes["Link1"])], MARGIN).tolist(), want)


@unittest.skipIf(np is None, "needs numpy and PyYAML")
class Speed(unittest.TestCase):
    def test_a_full_scan_is_filtered_well_inside_100_ms(self):
        f = load("self_filter", SCRIPT)
        rng = np.random.default_rng(0)
        points = rng.uniform(-5, 5, (20000, 3)).astype("f4")
        points[:4000] *= 0.1  # as many near points as the simulated frame gives
        body = rng.uniform(-0.3, 0.3, (24, 6))
        body.sort(axis=1)
        shapes = [(np.eye(4), body)] + [(np.eye(4), body[:1])] * 14
        times = []
        for _ in range(10):
            start = time.perf_counter()
            f.on_robot(points, shapes, MARGIN)
            times.append(time.perf_counter() - start)
        self.assertLess(sorted(times)[5], 0.030)


class Wiring(unittest.TestCase):
    """The switch is off by default, on the real robot and in the simulation. Static, launches nothing."""

    def argument(self, tree, name):
        return next(c for c in calls(tree, "DeclareLaunchArgument") if const(c.args[0]) == name)

    def test_both_slam_launches_read_the_raw_cloud_by_default(self):
        for launch in ("slam_mapping", "slam_localization"):
            with self.subTest(launch=launch):
                tree = parse(f"nav/robot_slam/launch/{launch}.launch.py")
                self.assertEqual(const(kw(self.argument(tree, "scan_cloud_topic"), "default_value")), "/cloud_relay")
                self.assertIn("scan_cloud_topic_arg", returned_names(tree))
                self.assertEqual(ast.unparse(kw(assigned(tree, "pointcloud_to_laserscan"), "remappings")),
                                 "[('/cloud_in', LaunchConfiguration('scan_cloud_topic'))]")

    def test_the_simulation_starts_it_only_when_asked(self):
        tree = parse("nav/robot_sim/launch/robot_sim.launch.py")
        self.assertEqual(const(kw(self.argument(tree, "self_filter"), "default_value")), "false")

    def test_the_fast_livo2_copy_is_a_separate_choice(self):
        tree = parse("nav/robot_sim/launch/self_filter.launch.py")
        self.assertEqual(const(kw(self.argument(tree, "fastlivo_input"), "default_value")), "false")

    def test_config_topics_are_new_ones(self):
        """Raw topics keep their single publisher: the filter only ever writes to its own two."""
        text = (REPO / "nav/robot_slam/config/self_filter.yaml").read_text()
        outputs = re.findall(r"^ *output_topic: \"(.*?)\"", text, re.M)
        self.assertEqual(sorted(outputs), ["/cloud_self_filtered", "/livox/lidar_self_filtered"])


if __name__ == "__main__":
    unittest.main()
