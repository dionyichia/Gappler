"""Network-preserving LiDAR includes; construct ROS actions, never execute them."""
import ast
import os
from pathlib import Path
import re
import runpy
import sys
import tempfile
import unittest
from unittest.mock import patch

from test_fastlivo_launch_wiring import LIDAR, assigned, calls, const, kw, parse, returned_names

REPO = Path(__file__).resolve().parents[1]
LAUNCHES = (
    "nav/robot_slam/launch/slam_mapping.launch.py",
    "nav/robot_slam/launch/slam_localization.launch.py",
    "nav/robot_navigation/launch/navigation.launch.py",
)


class NavigationLaunchTests(unittest.TestCase):
    def test_launches_do_not_mutate_network(self):
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                tree = ast.parse((REPO / relative).read_text())
                strings = [node.value for node in ast.walk(tree) if isinstance(node, ast.Constant) and isinstance(node.value, str)]
                self.assertFalse(any("ip addr" in value or "sudo" in value or "ifconfig" in value for value in strings))
                self.assertFalse(any(isinstance(node, ast.Name) and node.id == "network_setup" for node in ast.walk(tree)))

    def test_all_entry_points_use_owned_lidar_launch(self):
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                tree = ast.parse((REPO / relative).read_text())
                include = next(node.value for node in ast.walk(tree) if isinstance(node, ast.Assign) and
                               any(isinstance(target, ast.Name) and target.id == "livox_launch" for target in node.targets))
                strings = [node.value for node in ast.walk(include) if isinstance(node, ast.Constant) and isinstance(node.value, str)]
                self.assertIn("robot_slam", strings)
                self.assertIn("launch", strings)
                self.assertEqual(strings.count("lidar_only.launch.py"), 1)
                self.assertNotIn("msg_MID360_launch.py", strings)
                description = next(node for node in ast.walk(tree) if isinstance(node, ast.Call) and
                                   isinstance(node.func, ast.Name) and node.func.id == "LaunchDescription")
                self.assertTrue(any(isinstance(node, ast.Name) and node.id == "livox_launch"
                                    for node in description.args[0].elts), "LiDAR include constructed but not returned")

    def test_nav_scan_input_has_a_pointcloud_source_in_its_own_launch(self):
        for relative in LAUNCHES:
            with self.subTest(launch=relative):
                check_scan_source((REPO / relative).read_text())

    def test_scan_source_check_rejects_broken_launches(self):
        mapping, navigation = LAUNCHES[0], LAUNCHES[2]
        include_end = "'lidar_only.launch.py'\n            ])\n        ])"
        for name, relative, old, new, reason in (
                ("remap only", navigation, "('cloud_in', '/livox/lidar')", "('cloud_in', '/cloud_relay')", "qos_relay_node"),
                ("no fastlivo converter", mapping, "            custom_to_cloud_node,\n", "", "custom_to_cloud_node"),
                ("CustomMsg driver", navigation, include_end,
                 include_end + ", launch_arguments={'xfer_format': '1'}.items()", "launch arguments")):
            with self.subTest(mutation=name):
                source = (REPO / relative).read_text()
                mutated = source.replace(old, new)
                self.assertNotEqual(mutated, source, "mutation changed nothing")
                with self.assertRaisesRegex(ValueError, reason):
                    check_scan_source(mutated)

    def test_every_nav2_speed_command_passes_the_velocity_smoother(self):
        """behavior_server (spin, back up) publishes cmd_vel straight to the wheels in Humble's navigation_launch.py, past the limits."""
        for relative in LAUNCHES[:2]:
            with self.subTest(launch=relative):
                source = (REPO / relative).read_text()
                check_nav2_is_smoothed(source)
                for old, new in (("actions=[nav2_smoothed]", "actions=[nav2]"), ('dst="cmd_vel_nav"', 'dst="cmd_vel"')):
                    mutated = source.replace(old, new)
                    self.assertNotEqual(mutated, source, "mutation changed nothing")
                    with self.assertRaises(ValueError):
                        check_nav2_is_smoothed(mutated)

    def test_nav2_is_told_to_start_after_its_programs_have_connected(self):
        """autostart asks for the first step at once. If the reply finds no reader yet it is lost, and the manager waits forever."""
        for relative in LAUNCHES[:2]:
            with self.subTest(launch=relative):
                source = (REPO / relative).read_text()
                check_nav2_starts_late(source)
                for old, new in (('"autostart": "false"', '"autostart": "true"'), ("            start_nav2,\n", ""),
                                 ("period=30.0", "period=25.0"), ("{command: 0}", "{command: 4}")):
                    mutated = source.replace(old, new)
                    self.assertNotEqual(mutated, source, "mutation changed nothing")
                    with self.subTest(mutation=new), self.assertRaises(ValueError):
                        check_nav2_starts_late(mutated)

    def test_recovery_spin_brakes_no_harder_than_the_smoother_allows(self):
        """Otherwise the smoother stretches the stop and the spin overshoots: 2.00 rad for 1.57 asked, measured 2026-12-22."""
        for name in ("nav2_params.yaml", "nav2_params_rpp_fallback.yaml", "nav2_params_slow.yaml"):
            with self.subTest(config=name):
                text = (REPO / "nav/robot_slam/config" / name).read_text()
                spin = float(re.search(r"^    rotational_acc_lim: ([\d.]+)", text, re.M)[1])
                smoother = abs(float(re.search(r"^    max_decel: \[.*, (-[\d.]+)\]", text, re.M)[1]))
                self.assertLessEqual(spin, 0.8 * smoother)  # at 1.0 of it the spin still ran 0.11 rad over


def check_nav2_is_smoothed(source: str) -> None:
    """Nav2 starts only inside a group that remaps cmd_vel to the smoother's input."""
    tree = ast.parse(source)
    group = ast.unparse(assigned(tree, "nav2_smoothed"))
    if group != "GroupAction([SetRemap(src='cmd_vel', dst='cmd_vel_nav'), nav2])":
        raise ValueError(f"unexpected Nav2 group: {group}")
    if ast.unparse(kw(assigned(tree, "delayed_nav2"), "actions")) != "[nav2_smoothed]" or "nav2" in returned_names(tree):
        raise ValueError("Nav2 is started outside the remapped group")


def check_nav2_starts_late(source: str) -> None:
    """Raise ValueError unless Nav2 loads with autostart off and gets STARTUP (command 0) at least 5 s later, under the same switch."""
    tree = ast.parse(source)
    if not {"start_nav2", "delayed_nav2"} <= set(returned_names(tree)):
        raise ValueError("start_nav2 or delayed_nav2 is not returned")
    nav2, load, start = (assigned(tree, name) for name in ("nav2", "delayed_nav2", "start_nav2"))
    if '"autostart": "false"' not in ast.unparse(nav2).replace("'", '"'):
        raise ValueError("Nav2 still starts itself")
    if const(kw(start, "period")) - const(kw(load, "period")) < 5:
        raise ValueError("less than 5 s between loading and starting Nav2")
    words = [n.value for n in ast.walk(start) if isinstance(n, ast.Constant) and isinstance(n.value, str)]
    if not {"/lifecycle_manager_navigation/manage_nodes", "{command: 0}"} <= set(words):
        raise ValueError("start_nav2 does not send STARTUP to Nav2's manager")
    if ast.dump(kw(start, "condition")) != ast.dump(kw(load, "condition")):
        raise ValueError("start_nav2 and delayed_nav2 have different switches")


def check_scan_source(source: str) -> None:
    """The scan converter's cloud input needs a running PointCloud2 publisher in that same launch (static, from source)."""
    tree = ast.parse(source)
    returned = returned_names(tree)
    if "pointcloud_to_laserscan" not in returned:
        raise ValueError("converter not returned")
    remappings = ast.literal_eval(kw(assigned(tree, "pointcloud_to_laserscan"), "remappings"))
    cloud = {key.lstrip("/"): value for key, value in remappings}.get("cloud_in")
    if cloud == "/cloud_relay":
        if "qos_relay_node" not in returned:
            raise ValueError("reads /cloud_relay but qos_relay_node is not returned")
        fastlivo = any(const(c.args[0]) == "odom_source" for c in calls(tree, "DeclareLaunchArgument"))
        if fastlivo and "custom_to_cloud_node" not in returned:
            raise ValueError("declares odom_source but custom_to_cloud_node is not returned")
    elif cloud == "/livox/lidar":
        # The driver's own topic is PointCloud2 only while lidar_only's default stands, so no launch arguments at all.
        if "livox_launch" not in returned or kw(assigned(tree, "livox_launch"), "launch_arguments") is not None:
            raise ValueError("reads /livox/lidar: livox_launch must be returned with no launch arguments")
        default = next(const(kw(c, "default_value")) for c in calls(parse(LIDAR), "DeclareLaunchArgument")
                       if const(c.args[0]) == "xfer_format")
        if default != "0":
            raise ValueError(f"lidar_only xfer_format defaults to {default}, not PointCloud2")
    else:
        raise ValueError(f"unsupported scan input: {cloud}")


def runtime_check() -> None:
    """Use source-backed package shares without changing the installed overlay."""
    try:
        from launch import LaunchContext
        from launch.actions import IncludeLaunchDescription
        from launch.launch_description_sources import PythonLaunchDescriptionSource
        from launch.utilities import normalize_to_list_of_substitutions, perform_substitutions
        from launch_ros.actions import Node
    except ImportError as error:
        print(f"SKIP: ROS launch construction unavailable: {error}")
        sys.exit(3)
    (REPO / "log").mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=REPO / "log") as folder:
        prefix = Path(folder)
        index = prefix / "share/ament_index/resource_index/packages"
        index.mkdir(parents=True)
        for package in ("robot_slam", "robot_navigation"):
            (index / package).touch()
            (prefix / "share" / package).symlink_to(REPO / "nav" / package, target_is_directory=True)
        environment = {"AMENT_PREFIX_PATH": str(prefix) + os.pathsep + os.environ.get("AMENT_PREFIX_PATH", ""),
                       "PYTHONPATH": str(REPO / "shared") + os.pathsep + os.environ.get("PYTHONPATH", "")}
        sys.path.insert(0, str(REPO / "shared"))
        # Construction fixtures only: nonempty bytes are NOT valid serialized maps.
        maps = prefix / "maps with spaces"
        maps.mkdir()
        fixture_files = {"completed_map.posegraph": b"construction fixture only",
                         "completed_map.data": b"construction fixture only",
                         "current_map.yaml": b"image: current_map.pgm\n",
                         "current_map.pgm": b"P5 construction fixture\n"}
        import hashlib as _hashlib
        import json as _json
        for name, content in fixture_files.items():
            (maps / name).write_bytes(content)
        (maps / "manifest.json").write_text(_json.dumps(
            {"frame": "map", "width": 160, "height": 120, "resolution": 0.05,
             "sha256": {name: _hashlib.sha256(content).hexdigest() for name, content in fixture_files.items()}}))
        environment["GAPPLER_MAP_DIR"] = str(maps)
        environment["GAPPLER_MAP_START_POSE"] = "0.9,0.5,0.25"
        try:
            with patch.dict(os.environ, environment):
                context = LaunchContext()
                with patch.dict(os.environ, {"GAPPLER_MAP_DIR": str(prefix / "missing maps"),
                                             "GAPPLER_MAP_START_POSE": "0.9,0.5,0.25"}), \
                        patch("launch_ros.actions.Node") as hardware_node, \
                        patch("launch.actions.IncludeLaunchDescription") as hardware_include:
                    module = runpy.run_path(str(REPO / LAUNCHES[1]))
                    try:
                        module["generate_launch_description"]()
                    except ValueError as error:
                        assert "serialized map" in str(error)
                    else:
                        raise AssertionError("missing serialized map did not refuse startup")
                    hardware_node.assert_not_called()
                    hardware_include.assert_not_called()
                print("PASS missing-map refusal before node/include construction; no actions executed")
                with patch.dict(os.environ, {"GAPPLER_MAP_START_POSE": ""}), \
                        patch("launch_ros.actions.Node") as hardware_node, \
                        patch("launch.actions.IncludeLaunchDescription") as hardware_include:
                    module = runpy.run_path(str(REPO / LAUNCHES[1]))
                    try:
                        module["generate_launch_description"]()
                    except ValueError as error:
                        assert "initial pose" in str(error)
                    else:
                        raise AssertionError("missing start pose did not refuse startup")
                    hardware_node.assert_not_called()
                    hardware_include.assert_not_called()
                print("PASS missing-pose refusal before node/include construction; no actions executed")
                no_manifest = prefix / "graphs without manifest"
                no_manifest.mkdir()
                for suffix in (".posegraph", ".data"):
                    (no_manifest / ("completed_map" + suffix)).write_bytes(b"construction fixture only")
                with patch.dict(os.environ, {"GAPPLER_MAP_DIR": str(no_manifest)}), \
                        patch("launch_ros.actions.Node") as hardware_node, \
                        patch("launch.actions.IncludeLaunchDescription") as hardware_include:
                    module = runpy.run_path(str(REPO / LAUNCHES[1]))
                    try:
                        module["generate_launch_description"]()
                    except ValueError as error:
                        assert "manifest" in str(error), f"wrong gate refused: {error}"
                    else:
                        raise AssertionError("missing snapshot manifest did not refuse startup")
                    hardware_node.assert_not_called()
                    hardware_include.assert_not_called()
                print("PASS missing-manifest refusal before node/include construction; no actions executed")
                for relative in LAUNCHES:
                    locations = []
                    sources = {}
                    includes = []

                    def source(location):
                        resolved = perform_substitutions(context, normalize_to_list_of_substitutions(location))
                        locations.append(resolved)
                        if not Path(resolved).is_file():
                            raise RuntimeError(f"included launch missing: {resolved}")
                        description_source = PythonLaunchDescriptionSource(location)
                        sources[description_source] = resolved
                        return description_source

                    def include(description_source, *args, **kwargs):
                        action = IncludeLaunchDescription(description_source, *args, **kwargs)
                        includes.append((action, sources[description_source]))
                        return action

                    with patch("launch.launch_description_sources.PythonLaunchDescriptionSource", side_effect=source), \
                            patch("launch.actions.IncludeLaunchDescription", side_effect=include):
                        module = runpy.run_path(str(REPO / relative))
                        description = module["generate_launch_description"]()
                    assert description.entities, "empty launch description"
                    expected = str(prefix / "share/robot_slam/launch/lidar_only.launch.py")
                    assert locations.count(expected) == 1, f"owned LiDAR include missing: {locations}"
                    lidar_actions = [action for action, location in includes if location == expected]
                    assert len(lidar_actions) == 1 and lidar_actions[0] in description.entities, "LiDAR include not returned"
                    assert all("msg_MID360_launch.py" not in location for location in locations)
                    print(f"PASS construction and resolved includes: {relative}")
                with patch("launch_ros.actions.Node", wraps=Node) as constructor:
                    module = runpy.run_path(str(REPO / "nav/robot_slam/launch/lidar_only.launch.py"))
                    description = module["generate_launch_description"]()
                    assert len(description.entities) == 1
                    parameters = constructor.call_args.kwargs["parameters"][0]
                    assert parameters["xfer_format"] == 0 and parameters["publish_freq"] == 10.0
                    assert parameters["frame_id"] == "livox_frame"
                    assert Path(parameters["user_config_path"]).is_file()
                print("PASS owned LiDAR parameters/config; source-backed shares, no actions executed")
        finally:
            sys.path.pop(0)


if __name__ == "__main__":
    if "--runtime" in sys.argv:
        runtime_check()
    else:
        unittest.main()
