"""odom_source:=wheel|fastlivo wiring in the two SLAM launches. Static (AST), constructs and runs nothing.

wheel (the default) must stay exactly what it was. fastlivo: the wheel driver stops publishing its TF (unscoped SetParameter,
because the vendor launch starts the driver in a 15 s TimerAction and a scoped group closes before that fires, measured with stub
nodes on the box), the driver runs CustomMsg, the converter replaces qos_relay, and the bridge publishes odom -> robot_base_link.
"""
import ast
from pathlib import Path
import re
import unittest

REPO = Path(__file__).resolve().parents[1]
LAUNCHES = ("nav/robot_slam/launch/slam_mapping.launch.py", "nav/robot_slam/launch/slam_localization.launch.py")
LIDAR = REPO / "nav/robot_slam/launch/lidar_only.launch.py"
BASE_CHECK = "nav/robot_slam/launch/base_driver_check.launch.py"


def parse(relative):
    return ast.parse((REPO / relative).read_text())


def calls(tree, name):
    return [n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == name]


def kw(call, key):
    return next((k.value for k in call.keywords if k.arg == key), None)


def const(node):
    return node.value if isinstance(node, ast.Constant) else None


def assigned(tree, name):
    return next(n.value for n in ast.walk(tree) if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == name for t in n.targets))


def returned_names(tree):
    ld = next(n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "LaunchDescription")
    return [e.id for e in ld.args[0].elts if isinstance(e, ast.Name)]


class LaunchWiringTests(unittest.TestCase):
    def test_launch_files_compile(self):
        """ast.parse accepts a repeated keyword argument (a merge can create one); compile does not."""
        for path in sorted((REPO / "nav/robot_slam/launch").glob("*.py")):
            with self.subTest(launch=path.name):
                compile(path.read_text(), str(path), "exec")

    def test_odom_source_argument_defaults_to_wheel_and_only_allows_two_values(self):
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                tree = parse(relative)
                arg = next(c for c in calls(tree, "DeclareLaunchArgument") if const(c.args[0]) == "odom_source")
                self.assertEqual(const(kw(arg, "default_value")), "wheel")
                self.assertEqual([const(e) for e in kw(arg, "choices").elts], ["wheel", "fastlivo"])
                self.assertIn("odom_source_arg", returned_names(tree))

    def test_pub_tf_is_set_false_once_inside_an_unscoped_group_around_the_vendor_include(self):
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                tree = parse(relative)
                setters = [c for c in calls(tree, "SetParameter")]
                self.assertEqual(len(setters), 1, "wheel mode must never set pub_tf")
                self.assertEqual((const(kw(setters[0], "name")), const(kw(setters[0], "value"))), ("pub_tf", False))
                group = next(g for g in calls(tree, "GroupAction") if setters[0] in list(ast.walk(g)))
                self.assertIs(const(kw(group, "scoped")), False, "a scoped group closes before the vendor 15 s timer fires")
                includes = [i for i in calls(group, "IncludeLaunchDescription")]
                self.assertEqual(len(includes), 1)
                strings = [n.value for n in ast.walk(includes[0]) if isinstance(n, ast.Constant) and isinstance(n.value, str)]
                self.assertIn("bringup_basic_ctrl.launch.py", strings)
                self.assertEqual(calls(group, "IfCondition") and len(calls(group, "IfCondition")), 1, "fastlivo only")
                actions = group.keywords[[k.arg for k in group.keywords].index("actions")].value.elts
                self.assertIsInstance(actions[0], ast.Call)
                self.assertEqual(actions[0].func.id, "SetParameter", "the parameter must be set before the include")

    def test_vendor_launch_is_included_in_both_modes_not_copied(self):
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                tree = parse(relative)
                for include in calls(tree, "IncludeLaunchDescription"):
                    strings = [n.value for n in ast.walk(include) if isinstance(n, ast.Constant) and isinstance(n.value, str)]
                    if "bringup_basic_ctrl.launch.py" in strings:
                        self.assertIn("xpkg_demo", strings, "must come from the vendor package, not a copy")
                self.assertEqual(sum("bringup_basic_ctrl.launch.py" in (n.value for n in ast.walk(i) if isinstance(n, ast.Constant) and isinstance(n.value, str))
                                     for i in calls(tree, "IncludeLaunchDescription")), 2, "one wheel include, one fastlivo include")

    def test_wheel_only_and_fastlivo_only_actions_carry_conditions(self):
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                tree = parse(relative)
                self.assertIsNotNone(kw(assigned(tree, "echo_launch"), "condition"), "wheel vendor include is wheel only")
                self.assertEqual(kw(assigned(tree, "qos_relay_node"), "condition").func.id, "UnlessCondition")
                for name in ("custom_to_cloud_node", "odom_bridge_node"):
                    self.assertEqual(kw(assigned(tree, name), "condition").func.id, "IfCondition", name)
                for name in ("echo_launch", "echo_launch_fastlivo", "qos_relay_node", "custom_to_cloud_node", "odom_bridge_node", "odom_source_arg"):
                    self.assertIn(name, returned_names(tree), name)

    def test_bridge_reads_its_parameter_file_from_the_package_share(self):
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                node = assigned(parse(relative), "odom_bridge_node")
                self.assertEqual(const(kw(node, "executable")), "fastlivo_odom_bridge.py")
                strings = [n.value for n in ast.walk(kw(node, "parameters")) if isinstance(n, ast.Constant)]
                self.assertIn("fastlivo_bridge.yaml", strings)

    def test_converter_replaces_qos_relay_on_the_same_topics(self):
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                node = assigned(parse(relative), "custom_to_cloud_node")
                self.assertEqual(const(kw(node, "executable")), "livox_custom_to_cloud.py")
        script = (REPO / "nav/robot_slam/scripts/livox_custom_to_cloud.py").read_text()
        self.assertIn('declare_parameter("livox_topic", "/livox/lidar")', script)
        self.assertIn('declare_parameter("cloud_topic", "/cloud_relay")', script)  # what pointcloud_to_laserscan reads

    def test_converter_reads_its_parameter_file_and_deskew_defaults_off(self):
        """T3.5h: every tunable lives in the yaml. Deskew stays off: on the bags it thins walls by far less than one 5 cm cell."""
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                node = assigned(parse(relative), "custom_to_cloud_node")
                strings = [n.value for n in ast.walk(kw(node, "parameters")) if isinstance(n, ast.Constant)]
                self.assertIn("livox_custom_to_cloud.yaml", strings)
        config = (REPO / "nav/robot_slam/config/livox_custom_to_cloud.yaml").read_text()
        script = (REPO / "nav/robot_slam/scripts/livox_custom_to_cloud.py").read_text()
        for name in re.findall(r'declare_parameter\("(\w+)"', script):
            self.assertRegex(config, r"\n    %s:" % name, "%s is declared in the node but missing from the yaml" % name)
        self.assertRegex(config, r"\n    deskew: false\b")

    def test_lidar_include_passes_the_driver_format_and_defaults_to_the_old_one(self):
        lidar = ast.parse(LIDAR.read_text())
        arg = next(c for c in calls(lidar, "DeclareLaunchArgument") if const(c.args[0]) == "xfer_format")
        self.assertEqual(const(kw(arg, "default_value")), "0", "PointCloud2, as before")
        self.assertNotIn('"xfer_format": 0', LIDAR.read_text(), "the format must come from the launch argument")
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                include = assigned(parse(relative), "livox_launch")
                self.assertIn("xfer_format", [n.value for n in ast.walk(include) if isinstance(n, ast.Constant)])


    def test_only_the_base_driver_declares_pub_tf(self):
        """The unscoped SetParameter reaches every node launched after it, so no other node may give pub_tf a meaning.

        Searches all source under nav/ and the other launched subsystems for the name: owned code may mention it only in the two
        SLAM launches (the SetParameter), vendor code only in the base driver's package xpkg_vehicle."""
        hits = []
        for root in ("nav", "shared", "aria", "arm", "grasp", "launchers"):
            for path in (REPO / root).rglob("*"):
                if path.suffix in (".py", ".cpp", ".h", ".hpp", ".yaml", ".json", ".xml", ".txt") and path.is_file() and "__pycache__" not in path.parts:
                    try:
                        text = path.read_text(errors="ignore")
                    except OSError:
                        continue
                    if "pub_tf" in text:
                        hits.append(path.relative_to(REPO).as_posix())
        owned = sorted(h for h in hits if "/vendor/" not in h and "/open_vins/" not in h)
        expected = sorted(LAUNCHES + (BASE_CHECK,))
        self.assertEqual(owned, expected, "owned code that mentions pub_tf: %s" % owned)
        vendor = sorted(h for h in hits if "/vendor/" in h)
        # the base driver's own package, and the vendor XML launch of that same driver node (not the one we include)
        self.assertTrue(vendor and all("/xpkg_vehicle/" in h or h.endswith("bringup_basic_ctrl.launch.xml") for h in vendor),
                        "vendor code other than the base driver mentions pub_tf: %s" % vendor)
        # The launch we include must not set pub_tf itself: a node-level value would override the global one. The vendor
        # XML variant sets it to true, so switching the include to it would silently break fastlivo mode.
        included = REPO / "nav/vendor/demo/demo_general_chassis/demo_vehicle/ROS2/launch/bringup_basic_ctrl.launch.py"
        self.assertNotIn("pub_tf", included.read_text())
        self.assertEqual(sum(h.endswith("ros2_interface.cpp") for h in vendor), 1, "the base driver declares it exactly once")


    def test_nav2_switch_defaults_to_true_and_only_gates_the_delayed_nav2_start(self):
        """nav2:=false lets the runbook run the chain with no Nav2 servers (nothing can be sent a goal). Default true: nothing changes."""
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                tree = parse(relative)
                arg = assigned(tree, "nav2_arg")
                self.assertEqual(const(arg.args[0]), "nav2")
                self.assertEqual(const(kw(arg, "default_value")), "true")
                self.assertEqual([const(e) for e in kw(arg, "choices").elts], ["true", "false"])
                delayed = assigned(tree, "delayed_nav2")
                self.assertEqual(delayed.func.id, "TimerAction")
                self.assertEqual(const(kw(delayed, "period")), 25.0, "the start delay is unchanged")
                condition = kw(delayed, "condition")
                self.assertEqual(condition.func.id, "IfCondition")
                self.assertEqual(ast.unparse(condition.args[0]), "LaunchConfiguration('nav2')")
                self.assertIn("nav2_arg", returned_names(tree))
                self.assertIn("delayed_nav2", returned_names(tree))

    def test_nothing_else_is_gated_on_the_nav2_switch(self):
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                text = (REPO / relative).read_text()
                gated = {node.targets[0].id for node in ast.walk(parse(relative)) if isinstance(node, ast.Assign)
                         and "LaunchConfiguration('nav2')" in ast.unparse(node)}
                self.assertEqual(gated, {"delayed_nav2", "start_nav2"}, "only Nav2's load and start read the switch")
                self.assertEqual(text.count("LaunchConfiguration(\"nav2\")"), 2)


    def test_base_driver_switch_defaults_to_true_and_gates_both_vendor_includes(self):
        """base_driver:=false pushes the base by hand with no driver running. Default true: wheel and fastlivo start it as before."""
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                tree = parse(relative)
                arg = assigned(tree, "base_driver_arg")
                self.assertEqual(const(arg.args[0]), "base_driver")
                self.assertEqual(const(kw(arg, "default_value")), "true")
                self.assertEqual([const(e) for e in kw(arg, "choices").elts], ["true", "false"])
                self.assertIn("base_driver_arg", returned_names(tree))
                wheel = ast.unparse(kw(assigned(tree, "echo_launch"), "condition"))
                fastlivo = ast.unparse(kw(assigned(tree, "echo_launch_fastlivo"), "condition"))
                for text in (wheel, fastlivo):
                    self.assertIn("base_driver_on", text)
                self.assertIn("'not '", wheel, "the wheel include is still wheel only")
                self.assertIn("odom_is_fastlivo", wheel)
                self.assertNotIn("'not '", fastlivo, "the fastlivo group is still fastlivo only")
                self.assertIn("odom_is_fastlivo", fastlivo)
                base_on = ast.unparse(assigned(tree, "base_driver_on"))
                self.assertIn("LaunchConfiguration('base_driver')", base_on)
                self.assertIn("== 'true'", base_on)

    def test_the_base_driver_check_launch_starts_only_the_driver_with_pub_tf_off(self):
        tree = parse(BASE_CHECK)
        setters = calls(tree, "SetParameter")
        self.assertEqual(len(setters), 1)
        self.assertEqual((const(kw(setters[0], "name")), const(kw(setters[0], "value"))), ("pub_tf", False))
        group = next(g for g in calls(tree, "GroupAction") if setters[0] in list(ast.walk(g)))
        self.assertIs(const(kw(group, "scoped")), False)
        includes = calls(tree, "IncludeLaunchDescription")
        self.assertEqual(len(includes), 1)
        strings = [n.value for n in ast.walk(includes[0]) if isinstance(n, ast.Constant) and isinstance(n.value, str)]
        self.assertIn("bringup_basic_ctrl.launch.py", strings)
        self.assertIn("xpkg_demo", strings, "the vendor launch, not a copy")
        self.assertEqual(calls(tree, "Node"), [], "no other node")
        self.assertEqual(calls(tree, "ExecuteProcess"), [])


if __name__ == "__main__":
    unittest.main()
