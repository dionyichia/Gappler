"""L0: the simulated glasses and the second box (T0.25l). Stdlib only."""
import contextlib
import io
import math
import re
import unittest
import xml.etree.ElementTree as ET

from test_robot_sim_grasp import REPO, SIM, load, number, text

CONFIG = text("nav/robot_sim/config/sim_config.yaml")
WORLD = (SIM / "worlds/grasp.sdf").read_text()
SIZE_PX = int(number(text("aria/aria_config.yaml"), "undistorted_image_size_px"))
FOCAL_PX = float(number(text("aria/aria_config.yaml"), "undistorted_focal_length_px"))


def glasses_settings():
    block = CONFIG[CONFIG.index("\nglasses:"):]
    return {"second_box_beside_m": float(number(block, "second_box_beside_m")), "rate_hz": float(number(block, "rate_hz")),
            "from_box_m": [float(v) for v in number(block, "from_box_m").strip("[]").split(",")],
            "colours": {k: number(block, k) for k in ("brown", "blue")}}


class SceneTests(unittest.TestCase):
    def setUp(self):
        self.paths = load(SIM / "launch/sim_paths.py")
        self.scene, self.pose = {}, {}
        for colour in ("brown", "blue"):
            sdf, self.pose[colour] = self.paths.add_glasses(WORLD, "grasp_box", colour, glasses_settings(), SIZE_PX, FOCAL_PX)
            self.scene[colour] = {m.get("name"): m for m in ET.fromstring(sdf).findall("world/model")}

    def place(self, model):
        return [float(v) for v in model.findtext("pose").split()][:3]

    def texture(self, model):
        return next(model.iter("albedo_map")).text

    def test_the_scene_is_the_same_whichever_box_is_looked_at(self):
        """Only the names swap, so a run can be right only by following the gaze."""
        def seen(colour):
            return sorted((self.texture(self.scene[colour][n]), self.place(self.scene[colour][n])) for n in ("grasp_box", "second_box"))
        self.assertEqual(seen("brown"), seen("blue"))
        self.assertEqual(self.pose["brown"], self.pose["blue"])
        for colour in ("brown", "blue"):  # the looked-at box is the one the gripper stand-in can hold
            self.assertIn(glasses_settings()["colours"][colour], self.texture(self.scene[colour]["grasp_box"]))

    def test_brown_box_stays_where_every_other_run_has_it(self):
        world = {m.get("name"): m for m in ET.fromstring(WORLD).findall("world/model")}
        self.assertEqual(self.place(self.scene["brown"]["grasp_box"]), self.place(world["grasp_box"]))

    def test_second_box_is_loose_on_the_table_with_room_for_a_finger(self):
        first, second = (self.place(self.scene["brown"][n]) for n in ("grasp_box", "second_box"))
        self.assertEqual(first[2], second[2])
        self.assertGreater(abs(first[1] - second[1]) - 0.06, 0.05, "gap between the boxes")
        self.assertLess(abs(second[1]) + 0.03, 0.30, "on the table top, 0.6 m wide")
        self.assertIsNone(self.scene["brown"]["second_box"].find("static"))

    def test_textures_exist(self):
        for colour in glasses_settings()["colours"].values():
            self.assertTrue((SIM / "worlds" / colour).is_file(), colour)

    def test_glasses_are_a_camera_and_nothing_else(self):
        glasses = self.scene["brown"]["glasses"]
        self.assertEqual(glasses.findtext("static"), "true")
        self.assertEqual([len(list(glasses.iter(t))) for t in ("sensor", "collision", "visual")], [1, 0, 0])
        fov = float(next(glasses.iter("horizontal_fov")).text)
        self.assertAlmostEqual(SIZE_PX / (2 * math.tan(fov / 2)), FOCAL_PX, delta=0.5)

    def test_it_works_on_a_world_whose_box_was_moved(self):
        moved = self.paths.move_box(WORLD, "grasp_box", 0.10, 0.43)
        _, pose = self.paths.add_glasses(moved, "grasp_box", "brown", glasses_settings(), SIZE_PX, FOCAL_PX)
        self.assertAlmostEqual(self.pose["brown"][0] - pose[0], 0.07)


class GazeTests(unittest.TestCase):
    def setUp(self):
        self.pixel = load(SIM / "scripts/sim_glasses.py").pixel
        paths = load(SIM / "launch/sim_paths.py")
        sdf, self.pose = paths.add_glasses(WORLD, "grasp_box", "brown", glasses_settings(), SIZE_PX, FOCAL_PX)
        self.boxes = [[float(v) for v in m.findtext("pose").split()][:3] for m in ET.fromstring(sdf).findall("world/model")
                      if m.get("name").endswith("_box")]

    def test_pixel_of_known_points(self):
        straight = (0, 0, 0, 0, 0, 0)  # Gazebo camera: x ahead, y left, z up
        self.assertEqual(self.pixel((2, 0, 0), straight, 1408, 609), (704, 704))
        self.assertEqual(self.pixel((2, 1, 0), straight, 1408, 609), (704 - 304.5, 704))   # left of centre
        self.assertEqual(self.pixel((2, 0, -1), straight, 1408, 609), (704, 704 + 304.5))  # below centre
        self.assertIsNone(self.pixel((-1, 0, 0), straight, 1408, 609), "behind the glasses")
        self.assertIsNone(self.pixel((1, 5, 0), straight, 1408, 609), "outside the picture")
        u, v = self.pixel((0, 0, 0), (1, 0, 1, 0, math.pi / 4, math.pi), 1408, 609)        # turned round, looking down
        self.assertAlmostEqual(u, 704)
        self.assertAlmostEqual(v, 704)

    def test_both_boxes_are_well_inside_the_picture_and_apart(self):
        a, b = (self.pixel(p, self.pose, SIZE_PX, FOCAL_PX) for p in self.boxes)
        for u, v in (a, b):
            self.assertTrue(300 < u < SIZE_PX - 300 and 300 < v < SIZE_PX - 300, (u, v))
        radius = float(re.search(r"pick_radius_px: *([\d.]+)", text("aria/aria_config.yaml")).group(1))
        self.assertGreater(math.dist(a, b), radius, "a gaze on one box must not reach the other")


class OptionTests(unittest.TestCase):
    def setUp(self):
        self.o = load(REPO / "bench/nodes/sim_grasp_options.py")

    def test_glasses_are_off_unless_asked_for(self):
        self.assertIsNone(self.o.parse([], env={}).glasses)
        self.assertEqual(self.o.parse(["--glasses", "blue"], env={}).glasses, "blue")
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            self.o.parse(["--glasses", "red"], env={})
        self.assertRegex(text("nav/robot_sim/launch/robot_sim.launch.py"), r'"glasses", default_value=""')

    def test_which_box_a_wrist_pixel_is_on(self):
        outlines = {"grasp_box": ((300, 200), (360, 300)), "second_box": ((400, 200), (460, 300))}
        self.assertEqual(self.o.box_at((330, 250), outlines), "grasp_box")
        self.assertEqual(self.o.box_at((401, 299), outlines), "second_box")
        self.assertIsNone(self.o.box_at((380, 250), outlines))

    def test_result_says_which_box_the_wrist_picked(self):
        base = dict(lifted_m=0.0, lifted=False, ended="gave up", states=["IDLE"], node_log="", largest={}, folder="x")
        self.assertNotIn("glasses", self.o.result(**base))
        self.assertIn("looked at the blue box, the wrist camera picked the right box",
                      self.o.result(**base, looked_at="blue", picked="grasp_box"))
        self.assertIn("WRONG", self.o.result(**base, looked_at="blue", picked="second_box"))
        self.assertIn("picked nothing", self.o.result(**base, looked_at="blue", picked=None))

    def test_the_script_offers_the_glasses_check(self):
        script = text("bench/robot_sim.sh")
        self.assertIn("robot_sim.sh glasses", script)
        self.assertIn("test_robot_sim_glasses.py", text("bench/run.sh"))


if __name__ == "__main__":
    unittest.main()
