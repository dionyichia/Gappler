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

    def test_path_angle_critic_stays_on_until_the_goal_is_reached(self):
        # T3.10: switched off farther out than the goal tolerance, nothing turns the robot to a goal behind it and it stands.
        text = (REPO / "nav/robot_slam/config/nav2_params.yaml").read_text()
        block = text.split("\n      PathAngleCritic:\n")[1].split("\n      PreferForwardCritic:")[0]
        on_until = float(re.search(r"threshold_to_consider: ([\d.]+)", block).group(1))
        tolerance = float(re.search(r"\n      xy_goal_tolerance: ([\d.]+)", text).group(1))
        self.assertEqual(on_until, tolerance)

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

    def nav_scan_cloud_in_target(self):
        """Where navigation.launch.py remaps pointcloud_to_laserscan's cloud_in, or None if it cannot be found."""
        tree = ast.parse((REPO / "nav/robot_navigation/launch/navigation.launch.py").read_text())
        for call in (n for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name) and n.func.id == "Node"):
            given = {k.arg: k.value for k in call.keywords}
            package = given.get("package")
            if not (isinstance(package, ast.Constant) and package.value == "pointcloud_to_laserscan"):
                continue
            remappings = given.get("remappings")
            for pair in (remappings.elts if isinstance(remappings, ast.List) else []):
                names = [e.value for e in pair.elts if isinstance(e, ast.Constant)] if isinstance(pair, ast.Tuple) else []
                if len(names) == 2 and names[0] in ("cloud_in", "/cloud_in"):
                    return names[1]
        return None

    def test_nav_scan_has_a_cloud_in_remap(self):
        # Not an expected failure: if this breaks, the expected failure below would pass silently for the wrong reason.
        target = self.nav_scan_cloud_in_target()
        self.assertIsInstance(target, str, "no pointcloud_to_laserscan Node with a cloud_in remap in navigation.launch.py")
        self.assertTrue(target)

    @unittest.expectedFailure
    def test_nav_scan_reads_a_pointcloud_in_both_odometry_modes(self):
        """T3.6 bug, recorded by T0.25g. With odom_source:=fastlivo, /livox/lidar carries livox_ros_driver2/CustomMsg, so
        pointcloud_to_laserscan gets nothing and /livox/lidar_2d stays empty. /cloud_relay is a PointCloud2 in both modes
        (qos_relay, or livox_custom_to_cloud in fastlivo mode), as slam_mapping.launch.py already reads it.
        On an unexpected success T3.6 has fixed the remap: remove the decorator. If T3.6 picks a different PointCloud2
        topic than /cloud_relay, change the expected value."""
        self.assertEqual(self.nav_scan_cloud_in_target(), "/cloud_relay")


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
