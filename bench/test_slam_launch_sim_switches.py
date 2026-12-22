"""Simulation switches of slam_mapping.launch.py. Static (AST), constructs and runs nothing.

Every default is today's hardware behaviour. robot_sim.launch.py turns the hardware parts off and puts the nodes on the
simulation clock.
"""
import ast
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_fastlivo_launch_wiring import assigned, calls, const, kw, parse, returned_names  # noqa: E402

LAUNCH = "nav/robot_slam/launch/slam_mapping.launch.py"
SWITCHES = {"use_sim_time": "false", "lidar_driver": "true", "robot_model": "true", "rviz": "true"}
MODEL_NODES = ("robot_state_publisher", "joint_state_publisher", "static_tf_node", "arm_mount_tf")


def condition_of(tree, name):
    condition = kw(assigned(tree, name), "condition")
    return ast.unparse(condition) if condition is not None else ""


def reads(switch):
    return "IfCondition(LaunchConfiguration('%s'))" % switch


class SimSwitchTests(unittest.TestCase):
    def setUp(self):
        self.tree = parse(LAUNCH)

    def arg(self, name):
        return next(c for c in calls(self.tree, "DeclareLaunchArgument") if const(c.args[0]) == name)

    def test_new_args_default_to_hardware(self):
        for name, default in SWITCHES.items():
            with self.subTest(arg=name):
                self.assertEqual(const(kw(self.arg(name), "default_value")), default)
                self.assertEqual([const(e) for e in kw(self.arg(name), "choices").elts], ["true", "false"])
                self.assertIn(name + "_arg", returned_names(self.tree))
        params = self.arg("nav2_params_file")
        self.assertEqual(ast.unparse(kw(params, "default_value")), "nav2_params_file")
        default = ast.unparse(assigned(self.tree, "nav2_params_file"))
        for part in ("get_package_share_directory('robot_slam')", "'config'", "'nav2_params.yaml'"):
            self.assertIn(part, default)
        self.assertIn("nav2_params_file_arg", returned_names(self.tree))

    def test_scan_range_min_defaults_to_hardware(self):
        self.assertEqual(const(kw(self.arg("scan_range_min"), "default_value")), "0.1")
        self.assertIn("scan_range_min_arg", returned_names(self.tree))
        override = kw(assigned(self.tree, "pointcloud_to_laserscan"), "parameters").elts[1]
        self.assertEqual([const(k) for k in override.keys], ["range_min"])
        self.assertEqual(ast.unparse(override.values[0]),
                         "ParameterValue(LaunchConfiguration('scan_range_min'), value_type=float)")

    def test_lidar_driver_gates_only_the_livox_include(self):
        self.assertEqual(condition_of(self.tree, "livox_launch"), reads("lidar_driver"))
        self.assertEqual(ast.unparse(self.tree).count("LaunchConfiguration('lidar_driver')"), 1)

    def test_robot_model_gates_model_and_mount_tf(self):
        for name in MODEL_NODES:
            self.assertEqual(condition_of(self.tree, name), reads("robot_model"), name)
        self.assertEqual(ast.unparse(self.tree).count("LaunchConfiguration('robot_model')"), len(MODEL_NODES))

    def test_rviz_gated(self):
        self.assertEqual(condition_of(self.tree, "rviz"), reads("rviz"))

    def test_every_node_receives_use_sim_time(self):
        nodes = calls(self.tree, "Node")
        self.assertTrue(nodes)
        for node in nodes:
            executable = const(kw(node, "executable"))
            with self.subTest(node=executable):
                parameters = kw(node, "parameters")
                self.assertIsInstance(parameters, ast.List)
                last = parameters.elts[-1]
                if isinstance(last, ast.Name):
                    last = assigned(self.tree, last.id)
                self.assertIsInstance(last, ast.Dict)
                self.assertEqual([const(k) for k in last.keys], ["use_sim_time"])
                self.assertEqual(ast.unparse(last.values[0]),
                                 "ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)")

    def test_nav2_include_uses_both_configurations(self):
        arguments = kw(assigned(self.tree, "nav2"), "launch_arguments").func.value
        given = {const(k): ast.unparse(v) for k, v in zip(arguments.keys, arguments.values)}
        self.assertEqual(given, {"autostart": "'false'", "use_sim_time": "LaunchConfiguration('use_sim_time')",
                                 "params_file": "LaunchConfiguration('nav2_params_file')"})


if __name__ == "__main__":
    unittest.main()