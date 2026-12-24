"""L0: the grasp world, the sim gripper stand-in and the sim-time wiring (T0.25j). Stdlib only."""
import contextlib
import importlib.util
import io
import math
import os
from pathlib import Path
import struct
from types import SimpleNamespace as NS
import subprocess
import tempfile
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
        # In the arm's base_link (turned by pi): 0.50 m ahead, centred, centre 0.17 m above the arm base.
        arm_x = float(number(text("nav/robot_sim/config/sim_config.yaml"), "mount_x_m"))
        x, y, z = [float(v) for v in self.models["grasp_box"].findtext("pose").split()][:3]
        for got, want in zip((arm_x - x, -y, z - self.arm_z), (-0.50, 0.0, 0.17)):
            self.assertAlmostEqual(got, want, delta=0.002)


class GripperStandinTests(unittest.TestCase):
    """Pure geometry: grasp_frame y is the closing axis, x across the pads, z back along the approach."""
    LIMITS = {key: float(number(text("nav/robot_sim/config/sim_config.yaml"), key)) for key in
              ("open_width_m", "close_margin_m", "pad_tip_m", "pad_length_m", "pad_half_width_m",
               "min_pad_overlap_m")}
    SIZE = [0.06, 0.06, 0.10]
    I = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]

    def between(self, centre, rotation=None, size=None):
        return load(SIM / "scripts/gripper_standin.py").between(centre, rotation or self.I, size or self.SIZE,
                                                               **self.LIMITS)[0]

    def test_pads_must_really_overlap_the_box(self):
        cube = [0.06, 0.06, 0.06]
        self.assertFalse(self.between((0, 0, -0.045), size=cube), "pads only reach the near face")
        self.assertFalse(self.between((0, 0, -0.038), size=cube), "7 mm of pad on the box")
        self.assertTrue(self.between((0, 0, -0.033), size=cube), "12 mm of pad on the box")
        self.assertFalse(self.between((0, 0, 0.04), size=cube), "box behind the pads")

    def test_the_bench_grasp_has_the_whole_pad_on_the_box(self):
        # 3 cm short of the box centre at 45 deg (test_robot_sim_grasp.py SHORT_M, APPROACH)
        module = load(SIM / "scripts/gripper_standin.py")
        for side in (1, -1):
            c = side * math.sqrt(0.5)
            tilted = [[c, 0, math.sqrt(0.5)], [0, 1, 0], [-c, 0, math.sqrt(0.5)]]  # box axes in grasp_frame
            overlap = module.pad_overlap((0, 0, -0.03), tilted, self.SIZE, self.LIMITS["pad_tip_m"],
                                         self.LIMITS["pad_length_m"])
            self.assertAlmostEqual(overlap, self.LIMITS["pad_length_m"], delta=0.0005)
            self.assertTrue(self.between((0, 0, -0.03), tilted))

    def test_configured_pad_tip_is_the_opened_mesh_tip(self):
        paths = load(SIM / "launch/sim_paths.py")
        triangles = gripper_triangles(paths.open_fingers(PATCH.read_text(), OPEN_WIDTH_M))["gripper_Link2"]
        tip = max(-p[2] for t in triangles for p in t)  # furthest along the approach
        self.assertAlmostEqual(self.LIMITS["pad_tip_m"], tip, delta=0.0005)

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

    def test_only_the_part_of_the_box_between_the_pads_has_to_fit(self):
        # the 10 cm side standing across the pads (grasp_frame x), then the gripper rolled about its approach
        def rolled(degrees):
            c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
            return [[0 * c - s, 0, c], [0 * s + c, 0, s], [0, 1, 0]]
        # 8 deg: the far top corner is 37 mm to the side, but beside the 18 mm wide pads the box reaches 31 mm
        self.assertTrue(self.between((0, 0, 0), rolled(8)))
        self.assertFalse(self.between((0, 0, 0), rolled(30)), "40 mm at the pads")

    def test_off_centre_along_the_box_is_still_between(self):
        # the robot has no limit on this (fits_gripper only measures the slice at the pads). 10 cm side across the pads
        upright = [[0, 0, 1], [1, 0, 0], [0, 1, 0]]
        self.assertTrue(self.between((0.024, 0, 0), upright), "AnyGrasp's usual top grasp")
        self.assertTrue(self.between((-0.040, 0, 0), upright), "whole pad on the box, near its edge")
        self.assertFalse(self.between((0.055, 0, 0), upright), "middle of the pad past the box")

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

# ---- the drawn-open gripper against the vendor meshes (T0.25j) ----
VENDOR = REPO / "arm/vendor"
PATCH = VENDOR / "rm_description/urdf/eg2_4b_description_patch.urdf"
ARM_WITH_GRIPPER = VENDOR / "rm_description/urdf/rm_65_w_gripper.urdf.xacro"
OPEN_WIDTH_M = 0.071
FINGERS = [f"gripper_Link{i}" for i in (1, 2, 3, 4)]


def joint_z(path, name):
    return float(ET.parse(path).getroot().find(f"joint[@name='{name}']/origin").get("xyz").split()[2])


def pose(origin):
    """4x4 rows from a URDF origin element."""
    x, y, z = (float(v) for v in origin.get("xyz", "0 0 0").split())
    r, p, w = (float(v) for v in origin.get("rpy", "0 0 0").split())
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    return [[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr, x],
            [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr, y],
            [-sp, cp * sr, cp * cr, z], [0, 0, 0, 1]]


def gripper_triangles(urdf):
    """Every gripper link's collision triangles, in grasp_frame (y closing, approach along -z)."""
    root = ET.fromstring(urdf)
    poses = {"gripper_base_link": [[float(i == j) for j in range(4)] for i in range(4)]}
    for joint in root.findall("joint"):  # parents come before children in this file
        a, b = poses[joint.find("parent").get("link")], pose(joint.find("origin"))
        poses[joint.find("child").get("link")] = [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
                                                  for i in range(4)]
    tip = joint_z(ARM_WITH_GRIPPER, "grasp_frame_joint") - joint_z(ARM_WITH_GRIPPER, "gripper_attach")
    result = {}
    for name, m in poses.items():
        data = (VENDOR / f"eg2_4b_description/meshes/{name}.STL").read_bytes()
        triangles = []
        for n in range(struct.unpack_from("<I", data, 80)[0]):
            values = struct.unpack_from("<9f", data, 84 + 50 * n + 12)
            points = []
            for k in range(3):
                p = values[3 * k:3 * k + 3]
                x, y, z = (sum(m[i][j] * p[j] for j in range(3)) + m[i][3] for i in range(3))
                points.append((x, -y, tip - z))  # the 90 deg gripper mount and grasp_frame's flip
            triangles.append(points)
        result[name] = triangles
    return result


def clearance(triangles, box):
    """Gap along the closing axis between these triangles and the box's two faces, metres (negative:
    inside the box). None if nothing lies beside it. box = (centre depth z, side axes, half sizes)."""
    depth, axes, half = box
    best = None
    for triangle in triangles:
        polygon = [(x * axes[0][0] + (z - depth) * axes[0][1], x * axes[1][0] + (z - depth) * axes[1][1], y)
                   for x, y, z in triangle]
        for axis, sign in ((0, 1), (0, -1), (1, 1), (1, -1)):  # clip to the box seen along y
            kept = []
            for i, b in enumerate(polygon):
                a = polygon[i - 1]
                da, db = sign * a[axis] - half[axis], sign * b[axis] - half[axis]
                if (da <= 0) != (db <= 0):
                    kept.append(tuple(a[j] + (b[j] - a[j]) * da / (da - db) for j in range(3)))
                if db <= 0:
                    kept.append(b)
            polygon = kept
            if not polygon:
                break
        if polygon:
            low, high = min(p[2] for p in polygon), max(p[2] for p in polygon)
            gap = (0.0 if low <= 0 <= high else min(abs(low), abs(high))) - half[2]
            best = gap if best is None else min(best, gap)
    return best


def square_box(depth, half_across=0.03, half_along=0.03):
    """A box face-on to the gripper: centre at grasp_frame z = depth."""
    return depth, ((1, 0), (0, 1)), (half_across, half_along, 0.03)


def tilted_box(depth, side):
    """The grasp.sdf box (6 x 6 x 10 cm, standing) met at 45 deg, as bench/nodes/test_robot_sim_grasp.py
    does. side picks which way the gripper is rolled."""
    c = side * math.sqrt(0.5)
    return depth, ((c, -math.sqrt(0.5)), (c, math.sqrt(0.5))), (0.03, 0.05, 0.03)


class OpenGripperTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.paths = load(SIM / "launch/sim_paths.py")
        cls.tris = gripper_triangles(cls.paths.open_fingers(PATCH.read_text(), OPEN_WIDTH_M))

    def test_no_gripper_mesh_is_inside_the_box(self):
        boxes = {"face-on box at grasp_frame": square_box(0.0),
                 "our grasp, 3 cm short, +": tilted_box(-0.03, 1), "our grasp, 3 cm short, -": tilted_box(-0.03, -1)}
        for label, box in boxes.items():
            for name, triangles in self.tris.items():
                with self.subTest(box=label, link=name):
                    gap = clearance(triangles, box)
                    self.assertTrue(gap is None or gap > 0.002, f"{(gap or 0) * 1000:.1f} mm")

    def test_pads_are_the_open_width_apart(self):
        for name, side in (("gripper_Link2", 1), ("gripper_Link4", -1)):
            with self.subTest(pad=name):
                inner = min(abs(p[1]) for t in self.tris[name] for p in t)
                self.assertAlmostEqual(inner, OPEN_WIDTH_M / 2, delta=0.0005)
                self.assertEqual({p[1] > 0 for t in self.tris[name] for p in t},
                                 {self.tris[name][0][0][1] > 0}, "the pad crosses the centre line")

    def test_a_description_without_the_finger_joints_is_refused(self):
        with self.assertRaises(ValueError):
            self.paths.open_fingers("<robot/>", OPEN_WIDTH_M)


class WiringTests(unittest.TestCase):
    def test_the_arm_is_moved_only_once_its_controller_runs(self):
        move_to = text("bench/nodes/test_robot_sim_arm.py").split("def move_to(")[1].split("\ndef ")[0]
        self.assertIn("wait_for_controller(probe)", move_to)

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

    def test_real_arm_guard_reads_the_checks_not_preflights_exit_code(self):
        # preflight exits 1 whenever any check fails, so with the arm's cable unplugged too
        script = text("bench/robot_sim.sh")
        guard = script[script.index("    # the same network guard as"):script.index("    pgrep -af rm_driver")]
        def run(checks):
            with tempfile.TemporaryDirectory() as folder:
                (Path(folder) / "bench").mkdir()
                rows = [{"name": name, "status": status} for name, status in checks.items()]
                (Path(folder) / "bench/preflight.py").write_text(
                    f"import json, sys\nprint(json.dumps({rows!r}))\nsys.exit(1)\n")
                return subprocess.run(["bash", "-c", "set -uo pipefail\nrefuse() { exit 7; }\n" + guard],
                                      cwd=folder, capture_output=True, text=True, timeout=30).returncode
        self.assertEqual(run({"arm-nic": "FAIL", "arm-ping": "SKIP", "arm-port": "SKIP"}), 0, "arm unplugged")
        self.assertEqual(run({"arm-ping": "PASS", "arm-port": "FAIL"}), 7, "arm answers ping")
        self.assertEqual(run({"arm-ping": "FAIL", "arm-port": "PASS"}), 7, "arm answers on its port")
        self.assertEqual(run({"arm-nic": "FAIL"}), 7, "arm checks missing")


class TryYourOwnCodeTests(unittest.TestCase):
    """The options of ./bench/robot_sim.sh state-machine (T0.25j)."""
    def setUp(self):
        self.o = load(REPO / "bench/nodes/sim_grasp_options.py")

    def test_no_options_means_the_committed_settings(self):
        options = self.o.parse([], env={})
        self.assertEqual((options.box, options.runs, options.windows, options.hands_on), (None, 1, False, False))
        self.assertEqual(self.o.params_yaml(options), "")

    def test_start_pose_and_mode_become_state_machine_parameters(self):
        text_out = self.o.params_yaml(self.o.parse(["--start", "look", "--mode", "anygrasp"], env={}))
        self.assertTrue(text_out.startswith("grasp_state_machine:\n  ros__parameters:\n"))
        self.assertIn("use_simple_execute: false", text_out)
        got = floats(number(text_out, "home_joints_rad"))
        for a, b in zip(got, (0, -60, 70, 0, 110, 90)):
            self.assertAlmostEqual(math.degrees(a), b, places=3)
        self.assertNotIn("use_simple_execute", self.o.params_yaml(self.o.parse(["--start", "0 -10 70 0 90 90"], env={})))

    def test_the_older_environment_switch_still_picks_anygrasp(self):
        self.assertEqual(self.o.parse([], env={"BENCH_SM_PATH": "candidates"}).mode, "anygrasp")
        self.assertEqual(self.o.parse(["--mode", "simple"], env={"BENCH_SM_PATH": "candidates"}).mode, "simple")

    def test_bad_options_are_refused(self):
        for bad in (["--start", "0 1 2 3 4"], ["--start", "0 0 140 0 0 0"], ["--start", "0 0 nan 0 0 0"], ["--box", "0.2"],
                    ["--box", "nan"], ["--runs", "0"], ["--hands-on", "--runs", "2"], ["--mode", "x"]):
            with self.subTest(bad), contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as stop:
                self.o.parse(bad, env={})
            self.assertEqual(stop.exception.code, 2)

    def test_a_bad_option_stops_the_script_before_ros_is_looked_for(self):
        result = subprocess.run(["bash", str(REPO / "bench/robot_sim.sh"), "state-machine", "--box", "9"],
                                env={**os.environ, "GAPPLER_SIM_STATE_MACHINE_OK": "yes"},
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 2, result.stdout + result.stderr)

    def test_moving_the_box_moves_the_table_by_the_same_amount(self):
        world = (SIM / "worlds/grasp.sdf").read_text()
        mount_x = float(number(text("nav/robot_sim/config/sim_config.yaml"), "mount_x_m"))
        def x(sdf, name):
            return float(ET.fromstring(sdf).findtext(f"world/model[@name='{name}']/pose").split()[0])
        moved = load(SIM / "launch/sim_paths.py").move_box(world, "grasp_box", mount_x, 0.43)
        self.assertAlmostEqual(x(moved, "grasp_box") - mount_x, 0.43)
        self.assertAlmostEqual(x(moved, "table") - x(world, "table"), x(moved, "grasp_box") - x(world, "grasp_box"))

    def test_largest_turn_is_per_move_not_over_the_whole_run(self):
        meter = self.o.MoveMeter()
        for value in (0, 30):
            meter.joints("SELECTING", {"joint1": value, "joint2": 0})
        meter.new_move()
        for value in (30, 60, 50):
            meter.joints("SELECTING", {"joint1": value, "joint2": 0})
        self.assertEqual(meter.largest["SELECTING"], (30, "joint1"))

    def test_result_names_the_last_state_and_the_step_that_failed(self):
        log = ("[grasp_state_machine-1] [WARN] [1.5] [grasp_state_machine]: old warning\n"
               "[grasp_state_machine-1] [INFO] [2.0] [grasp_state_machine]: Grasp request: accepting centroids for 10.0s\n"
               "[anygrasp-1] [WARN] [3.0] [anygrasp_detection_node]: not ours\n"
               "[grasp_state_machine-1] [WARN] [3.5] [grasp_state_machine]: Cartesian path only 50% complete\n"
               "[grasp_state_machine-1] [WARN] [4.0] [grasp_state_machine]: SELECTING: step failed\n")
        out = self.o.result(lifted_m=0.001, lifted=False, ended="gave up", states=["IDLE", "SELECTING", "IDLE"],
                            node_log=log, largest={"SELECTING": (158.2, "joint1")}, folder="log/x")
        for part in ("NOT LIFTED", "0.1 cm", "gave up", "only 50% complete", "SELECTING: step failed", "158 deg", "joint1", "log/x"):
            self.assertIn(part, out)
        self.assertIn("last state: SELECTING", out)
        self.assertNotIn("not ours", out)
        lapsed = log.split("[anygrasp-1]")[0] + ("[grasp_state_machine-1] [WARN] [9.0] [grasp_state_machine]: "
                                                 "Grasp request lapsed: no centroid within 10.0s\n")
        self.assertIn("lapsed", self.o.last_problem(lapsed))
        fine = self.o.result(lifted_m=0.2, lifted=True, ended="lifted", states=["IDLE", "SELECTING", "EXECUTING"],
                             node_log=log, largest={}, folder="log/x")
        self.assertIn("RESULT: LIFTED", fine)
        self.assertNotIn("step failed", fine)

    def test_the_state_machine_test_is_started_in_one_place_only(self):
        lines = [l for l in text("bench/robot_sim.sh").splitlines() if "python3 bench/nodes/test_robot_sim_state_machine.py" in l]
        self.assertEqual(len(lines), 1, lines)

    def test_a_command_inside_the_simulation_keeps_every_guard(self):
        result = subprocess.run(["bash", str(REPO / "bench/robot_sim.sh"), "state-machine", "in-sim", "true"],
                                env={k: v for k, v in os.environ.items() if k != "GAPPLER_SIM_STATE_MACHINE_OK"},
                                capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, 1)
        self.assertIn("REFUSED", result.stdout)
        script = text("bench/robot_sim.sh")
        block = script[script.index("= in-sim ]; then\n  shift"):]
        block = block[:block.index("\nfi\n")]
        self.assertLess(block.index("real_arm_guard"), block.index('exec "$@"'))
        self.assertLess(block.index('[ -n "$running" ]'), block.index('exec "$@"'))
        self.assertLess(script.index("export ROS_DOMAIN_ID="), script.index("= in-sim ]; then\n  shift"))


if __name__ == "__main__":
    unittest.main()
