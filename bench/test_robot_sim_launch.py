"""L0: guards of the simulation launch (T0.25a). Stdlib only, constructs and runs nothing."""
import importlib.util
from pathlib import Path
import unittest
import ast

REPO = Path(__file__).resolve().parents[1]
LAUNCH_DIR = REPO / "nav/robot_sim/launch"


def load_sim_paths():
    spec = importlib.util.spec_from_file_location("sim_paths", LAUNCH_DIR / "sim_paths.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class SimGuardTests(unittest.TestCase):
    def test_sim_map_dir_is_per_world(self):
        result = load_sim_paths().sim_map_dir("room", Path("/home/u/maps"), Path("/home/u/maps_sim"))
        self.assertEqual(result, Path("/home/u/maps_sim/room"))

    def test_sim_map_dir_refuses_real_dir(self):
        with self.assertRaises(ValueError):
            load_sim_paths().sim_map_dir("room", Path("/home/u/maps_sim/room"), Path("/home/u/maps_sim"))

    def test_domain_91_refused(self):
        paths = load_sim_paths()
        with self.assertRaises(ValueError):
            paths.check_domain("91")
        paths.check_domain("131")
        paths.check_domain(None)

    def test_arm_mode_refuses_beside_a_real_arm_driver(self):
        paths = load_sim_paths()
        with self.assertRaises(ValueError):
            paths.check_no_arm_driver("4242 /home/u/install/rm_driver/lib/rm_driver/rm_driver --ros-args\n")
        paths.check_no_arm_driver("4243 ign gazebo -s -r room.sdf\n")

    def test_arm_argument_defaults_off(self):
        tree = ast.parse((LAUNCH_DIR / "robot_sim.launch.py").read_text())
        arg = next(n for n in ast.walk(tree) if isinstance(n, ast.Call) and getattr(n.func, "id", "") ==
                   "DeclareLaunchArgument" and n.args[0].value == "arm")
        keywords = {k.arg: ast.literal_eval(k.value) for k in arg.keywords if k.arg != "description"}
        self.assertEqual(keywords, {"default_value": "false", "choices": ["true", "false"]})

    def test_launch_calls_both_guards(self):
        tree = ast.parse((LAUNCH_DIR / "robot_sim.launch.py").read_text())
        names = {n.func.id for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)}
        self.assertLessEqual({"check_domain", "sim_map_dir"}, names)
        strings = {n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)}
        self.assertIn("IGN_PARTITION", strings)
        gz = [[e.value for e in n.elts if isinstance(e, ast.Constant)] for n in ast.walk(tree) if isinstance(n, ast.List)]
        self.assertTrue(any(c[:2] == ["ign", "gazebo"] and "--headless-rendering" in c for c in gz), gz)
    def test_slam_include_switches_off_the_hardware(self):
        tree = ast.parse((LAUNCH_DIR / "robot_sim.launch.py").read_text())
        calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)]
        arg = next(c for c in calls if c.func.id == "DeclareLaunchArgument" and c.args[0].value == "slam")
        keywords = {k.arg: ast.literal_eval(k.value) for k in arg.keywords if k.arg != "description"}
        self.assertEqual(keywords, {"default_value": "false", "choices": ["true", "false"]})
        odom = next(c for c in calls if c.func.id == "DeclareLaunchArgument" and c.args[0].value == "odom_source")
        keywords = {k.arg: ast.literal_eval(k.value) for k in odom.keywords if k.arg != "description"}
        self.assertEqual(keywords, {"default_value": "wheel", "choices": ["wheel", "fastlivo"]})
        include = next(c for c in calls if c.func.id == "IncludeLaunchDescription")
        self.assertIn("slam_mapping.launch.py", ast.unparse(include))
        given = {k.arg: k.value for k in include.keywords}
        self.assertEqual(ast.unparse(given["condition"]), "IfCondition(LaunchConfiguration('slam'))")
        arguments = given["launch_arguments"].func.value
        passed = {k.value: ast.unparse(v) for k, v in zip(arguments.keys, arguments.values)}
        self.assertEqual(passed, {"use_sim_time": "'true'", "lidar_driver": "'false'", "robot_model": "'false'",
                                  "base_driver": "'false'", "rviz": "'false'", "nav2": "LaunchConfiguration('nav2')",
                                  "odom_source": "LaunchConfiguration('odom_source')",
                                  "scan_range_min": "str(settings['scan_range_min_m'])"})
        # In the same launch process, and only after the sim map folder is in the environment.
        start = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "start_sim")
        self.assertIn(include, list(ast.walk(start)))
        env = next(n for n in ast.walk(start) if isinstance(n, ast.Assign) and
                   ast.unparse(n.targets[0]) == "os.environ['GAPPLER_MAP_DIR']")
        self.assertLess(env.lineno, include.lineno)

    def test_odom_tf_topic_helper_and_use(self):
        paths = load_sim_paths()
        self.assertEqual(paths.odom_tf_topic("wheel"), "tf")
        self.assertEqual(paths.odom_tf_topic("fastlivo"), "wheel_tf_unused")
        with self.assertRaises(ValueError):
            paths.odom_tf_topic("bogus")
        tree = ast.parse((LAUNCH_DIR / "robot_sim.launch.py").read_text())
        start = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "start_sim")
        names = {n.func.id for n in ast.walk(start) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)}
        self.assertIn("odom_tf_topic", names)
        mappings = next(n.value for n in ast.walk(start) if isinstance(n, ast.Assign) and
                        ast.unparse(n.targets[0]) == "mappings")
        self.assertIn("odom_tf_topic", [k.value for k in mappings.keys if isinstance(k, ast.Constant)])

    def test_imu_numbers_are_the_manual_ones(self):
        # Livox Mid-360 user manual p.15: IMU chip position in the point-cloud frame. Literals on purpose.
        text = (REPO / "nav/robot_sim/config/sim_config.yaml").read_text()
        block = text.split("\nimu:", 1)[1].split("\n\n", 1)[0]
        rate = float(block.split("rate_hz:", 1)[1].split()[0])
        position = block.split("position_in_lidar_m:", 1)[1].split("[", 1)[1].split("]", 1)[0]
        self.assertEqual(rate, 200)
        self.assertEqual([float(v) for v in position.split(",")], [0.011, 0.02329, -0.04412])

    def test_imu_mappings_are_passed_to_the_xacro(self):
        tree = ast.parse((LAUNCH_DIR / "robot_sim.launch.py").read_text())
        start = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "start_sim")
        mappings = next(n.value for n in ast.walk(start) if isinstance(n, ast.Assign) and
                        ast.unparse(n.targets[0]) == "mappings")
        keys = [k.value for k in mappings.keys if isinstance(k, ast.Constant)]
        self.assertLessEqual({"imu_xyz", "imu_hz"}, set(keys))

    def test_lidar_cloud_topic_helper_and_use(self):
        paths = load_sim_paths()
        self.assertEqual(paths.lidar_cloud_topic("wheel"), "/livox/lidar")
        self.assertEqual(paths.lidar_cloud_topic("fastlivo"), "/sim/lidar_points")
        with self.assertRaises(ValueError):
            paths.lidar_cloud_topic("bogus")
        tree = ast.parse((LAUNCH_DIR / "robot_sim.launch.py").read_text())
        start = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "start_sim")
        names = {n.func.id for n in ast.walk(start) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)}
        self.assertIn("lidar_cloud_topic", names)
        strings = {n.value for n in ast.walk(start) if isinstance(n, ast.Constant) and isinstance(n.value, str)}
        self.assertIn("cloud_to_livox_custom.py", strings)

    def test_converter_is_installed_and_configured(self):
        sim = REPO / "nav/robot_sim"
        cmake = (sim / "CMakeLists.txt").read_text()
        self.assertIn("PROGRAMS scripts/cloud_to_livox_custom.py", cmake)
        self.assertIn("<exec_depend>livox_ros_driver2</exec_depend>", (sim / "package.xml").read_text())
        lidar = (sim / "config/sim_config.yaml").read_text().split("\nlidar:", 1)[1].split("\n\n", 1)[0]
        self.assertIn("custom_msg_lines: 4", lidar)

    def test_sim_scan_cuts_the_robot_own_frame(self):
        # The sim frame returns points at 0.10 to 0.15 m. They ride with the robot and stall SLAM (0.66 m lost in 1.5 m).
        text = (REPO / "nav/robot_sim/config/sim_config.yaml").read_text()
        value = float(text.split("\nscan_range_min_m:", 1)[1].split()[0])
        self.assertGreater(value, 0.15)
        self.assertLessEqual(value, 0.5)

    def test_moveit_plans_with_the_gripper_that_gazebo_draws(self):
        # MoveIt planned with closed fingers until 2026-12-24, and the open ones scraped the table (T12.5).
        moveit = (LAUNCH_DIR / "robot_sim.launch.py").read_text().split("to_moveit_configs()")[1].split("move_group")[0]
        self.assertIn('moveit.robot_description["robot_description"] = open_fingers(', moveit)

    def test_spawn_for_picks_world_entry_or_default(self):
        paths = load_sim_paths()
        spawn = {"default": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
                 "lab": {"x_m": 2.1, "y_m": 0.0, "yaw_rad": 0.0}}
        self.assertEqual(paths.spawn_for("lab", spawn)["x_m"], 2.1)
        self.assertEqual(paths.spawn_for("room", spawn), spawn["default"])

    def test_spawn_for_raises_on_missing_key(self):
        with self.assertRaises(ValueError):
            load_sim_paths().spawn_for("lab", {"default": {"x_m": 0.0, "y_m": 0.0}})
        with self.assertRaises(ValueError):
            load_sim_paths().spawn_for("lab", {"default": {"x_m": 0.0, "y_m": 0.0, "yaw_rad": 0.0},
                                               "lab": {"x_m": 1.0, "yaw_rad": 0.0}})


if __name__ == "__main__":
    unittest.main()