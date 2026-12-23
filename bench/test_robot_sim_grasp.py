"""L0: the grasp world, the sim gripper stand-in and the sim-time wiring (T0.25j). Stdlib only."""
import importlib.util
import math
import os
from pathlib import Path
from types import SimpleNamespace as NS
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "shared"))
SIM = REPO / "nav/robot_sim"


def load(path):
    spec = importlib.util.spec_from_file_location(path.stem, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def text(path):
    return (REPO / path).read_text()


def number(yaml_text, key):
    """The first "key: value" line. Stdlib only, so no yaml package on a bare machine."""
    line = next(l for l in yaml_text.splitlines() if l.strip().startswith(key + ":"))
    return line.split(":", 1)[1].split("#")[0].strip()


def floats(value):
    return [float(v) for v in value.strip("[]").split(",")]


class GraspWorldTests(unittest.TestCase):
    def setUp(self):
        self.world = ET.parse(SIM / "worlds/grasp.sdf").getroot().find("world")
        self.models = {m.get("name"): m for m in self.world.findall("model")}
        sim = text("nav/robot_sim/config/sim_config.yaml")
        self.size = floats(number(sim, "size_m_box"))
        arm = next(l for l in text("shared/global_config.yaml").splitlines() if l.strip().startswith("arm_mount:"))
        self.arm_z = floats(arm.split('"xyz_m": ')[1].split("]")[0] + "]")[2]
        self.table_top = self.arm_z + float(number(text("grasp/grasp_config.yaml"), "table_top_z_m"))

    def test_world_is_named_room(self):  # bridge.yaml names /world/room/...
        self.assertEqual(self.world.get("name"), "room")

    def test_table_top_matches_grasp_config(self):
        table = self.models["table"]
        x, y, z = [float(v) for v in table.findtext("pose").split()][:3]
        top = next(c for c in table.iter("collision") if c.get("name") == "top")
        size = [float(v) for v in top.findtext("geometry/box/size").split()]
        pose = [float(v) for v in top.findtext("pose").split()]
        self.assertAlmostEqual(z + pose[2] + size[2] / 2, self.table_top, delta=0.001)
        near_edge = x + pose[0] - size[0] / 2
        self.assertGreater(near_edge, 0.27, "table must clear the chassis front (0.23 m) and the base camera")

    def test_box_is_loose_and_rests_on_the_table(self):
        box = self.models["grasp_box"]
        self.assertNotEqual(box.findtext("static"), "true")
        link = box.find("link")
        self.assertEqual(link.get("name"), "link")
        size = [float(v) for v in link.findtext("collision/geometry/box/size").split()]
        self.assertEqual(size, self.size, "sim_config size_m_box and grasp.sdf must agree")
        self.assertEqual(min(size), 0.06)
        mass = float(link.findtext("inertial/mass"))
        self.assertTrue(0.02 <= mass <= 0.5, mass)
        for axis, (a, b) in zip("xyz", ((1, 2), (0, 2), (0, 1))):
            self.assertAlmostEqual(float(link.findtext(f"inertial/inertia/i{axis}{axis}")),
                                   mass * (size[a] ** 2 + size[b] ** 2) / 12, delta=1e-6)
        self.assertGreater(float(link.findtext("collision/surface/friction/ode/mu")), 0.3)
        z = float(box.findtext("pose").split()[2])
        self.assertAlmostEqual(z - size[2] / 2, self.table_top, delta=0.003)


    def test_box_is_where_the_grasp_was_planned_from_the_sim_arm(self):
        # In the arm's base_link (turned by pi): 0.55 m ahead, centred, centre 0.17 m above the arm base.
        arm_x = float(number(text("nav/robot_sim/config/sim_config.yaml"), "mount_x_m"))
        x, y, z = [float(v) for v in self.models["grasp_box"].findtext("pose").split()][:3]
        for got, want in zip((arm_x - x, -y, z - self.arm_z), (-0.55, 0.0, 0.17)):
            self.assertAlmostEqual(got, want, delta=0.002)


class GripperStandinTests(unittest.TestCase):
    """Pure geometry: grasp_frame y is the closing axis, x across the pads, z back along the approach."""
    LIMITS = dict(open_width_m=0.071, close_margin_m=0.0, across_tol_m=0.02, depth_tol_m=0.045)
    SIZE = [0.06, 0.06, 0.10]
    I = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]

    def between(self, centre, rotation=None):
        return load(SIM / "scripts/gripper_standin.py").between(centre, rotation or self.I, self.SIZE, **self.LIMITS)[0]

    def test_centred_box_is_between(self):
        self.assertTrue(self.between((0, 0, 0)))
        self.assertTrue(self.between((0, 0.004, 0.03)))

    def test_misses(self):
        self.assertFalse(self.between((0, 0.02, 0)), "a finger would be on the box")
        self.assertFalse(self.between((0.05, 0, 0)), "beside the pads")
        self.assertFalse(self.between((0, 0, 0.08)), "short of the box")
        self.assertFalse(self.between((0.4, 0.2, 0.1)), "far away")

    def test_box_turned_or_long_side_across_the_jaws_is_refused(self):
        c, s = math.cos(math.pi / 4), math.sin(math.pi / 4)
        self.assertFalse(self.between((0, 0, 0), [[c, -s, 0], [s, c, 0], [0, 0, 1]]), "85 mm diagonal")
        self.assertFalse(self.between((0, 0, 0), [[1, 0, 0], [0, 0, -1], [0, 1, 0]]), "10 cm side")

    def test_box_pose_is_expressed_in_grasp_frame(self):
        module = load(SIM / "scripts/gripper_standin.py")
        tf = lambda x, y, z, yaw=0.0: NS(translation=NS(x=x, y=y, z=z),
                                         rotation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))
        # robot at (1, 2) facing +y; grasp_frame 0.5 m ahead of it and 0.3 up, not turned
        base, frame = tf(1, 2, 0, math.pi / 2), tf(0.5, 0.0, 0.3)
        # box 1 cm to the frame's +y (world -x) and turned with the robot
        centre, rotation = module.box_in_frame(tf(0.99, 2.5, 0.3, math.pi / 2), base, frame)
        for got, want in zip(centre, (0.0, 0.01, 0.0)):
            self.assertAlmostEqual(got, want)
        for row, want_row in zip(rotation, self.I):
            for got, want in zip(row, want_row):
                self.assertAlmostEqual(got, want)

    def test_fingers_are_drawn_open(self):
        paths = load(SIM / "launch/sim_paths.py")
        urdf = ('<robot><joint name="gripper_joint2"><origin xyz="0 0.022341 0.035565"/></joint>'
                '<joint name="gripper_joint4"><origin xyz="0 -0.022341 0.035565"/></joint></robot>')
        root = ET.fromstring(paths.open_fingers(urdf, 0.071))
        ys = [float(j.find("origin").get("xyz").split()[1]) for j in root.findall("joint")]
        self.assertAlmostEqual(ys[0], 0.022341 - 0.0355)
        self.assertAlmostEqual(ys[1], -0.022341 + 0.0355)
        with self.assertRaises(ValueError):
            paths.open_fingers("<robot/>", 0.071)


class WiringTests(unittest.TestCase):
    def test_move_group_can_execute_mtc_solutions(self):
        self.assertIn("move_group/ExecuteTaskSolutionCapability", text("nav/robot_sim/launch/robot_sim.launch.py"))

    def test_state_machine_sim_time_defaults_off(self):
        launch = text("grasp/grasp_state_machine/launch/grasp_state_machine.launch.py")
        self.assertIn('DeclareLaunchArgument("use_sim_time", default_value="false"', launch)
        self.assertIn('DeclareLaunchArgument("params_file", default_value=""', launch)

    def test_state_machine_run_in_gazebo_is_refused_without_the_opt_in(self):
        env = {k: v for k, v in os.environ.items() if k != "GAPPLER_SIM_STATE_MACHINE_OK"}
        result = subprocess.run(["bash", str(REPO / "bench/robot_sim.sh"), "state-machine"],
                                env=env, capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
        self.assertIn("REFUSED", result.stdout)
        code = [l for l in text("bench/robot_sim.sh").splitlines() if not l.lstrip().startswith("#")]
        self.assertFalse([l for l in code if "GAPPLER_SIM_STATE_MACHINE_OK=" in l], "the bench must never set it")


if __name__ == "__main__":
    unittest.main()
