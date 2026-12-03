"""Simulated Gappler base in Gazebo Fortress, headless (T0.25a). Starts no hardware driver.

Requires shared/ on PYTHONPATH for gappler_common. Refuses ROS domain 91 and points
GAPPLER_MAP_DIR at a sim-only folder, so a SLAM run can never overwrite the real lab map.
"""
import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro
import yaml

import gappler_common

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # sim_paths.py sits beside this file
from sim_paths import check_domain, sim_map_dir  # noqa: E402


def words(values):
    return " ".join(map(str, values))


def start_sim(context, share, settings):
    world = LaunchConfiguration("world").perform(context)
    map_dir = sim_map_dir(world, real=gappler_common.path("map_dir"),
                          root=Path(settings["map_dir_root"]).expanduser())
    map_dir.mkdir(parents=True, exist_ok=True)
    os.environ["GAPPLER_MAP_DIR"] = str(map_dir)

    geometry = gappler_common.config()["geometry"]
    chassis, wheels = settings["chassis"], settings["wheels"]
    stack, posts = settings["frame_stack"], settings["posts"]
    frame_top = stack["top_z_m"] if stack["top_z_m"] is not None else geometry["arm_mount"]["xyz_m"][2]
    mappings = {
        "lidar_xyz": words(geometry["lidar_mount"]["xyz_m"]),
        "lidar_rpy": words(geometry["lidar_mount"]["rpy_rad"]),
        "frame_top_z": frame_top,
        "chassis_mass": chassis["mass_kg"],
        "chassis_bottom_z": chassis["collision_bottom_z_m"],
        "chassis_top_z": chassis["collision_top_z_m"],
        "chassis_length": chassis["length_m"],
        "chassis_width": chassis["width_m"],
        "wheel_radius": wheels["radius_m"],
        "wheel_width": wheels["width_m"],
        "wheel_mass": wheels["mass_kg"],
        "wheel_separation": wheels["separation_m"],
        "caster_radius": settings["casters"]["radius_m"],
        "stack_mass": stack["mass_kg"],
        "stack_rear_overhang": stack["rear_overhang_m"],
        "post_top_z": posts["top_z_m"],
        "post_size": posts["size_m"],
        "post_mass": posts["mass_kg"],
        "odom_hz": settings["drive"]["odom_publish_hz"],
    }
    description = xacro.process_file(
        str(share / "urdf/gappler_robot.urdf.xacro"),
        mappings={key: str(value) for key, value in mappings.items()},
    ).toxml()

    spawn = settings["spawn"]
    return [
        ExecuteProcess(cmd=["ign", "gazebo", "-s", "-r", "--headless-rendering",
                            str(share / "worlds" / f"{world}.sdf")], output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": description, "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-topic", "robot_description", "-name", "gappler",
                        "-x", str(spawn["x_m"]), "-y", str(spawn["y_m"]), "-Y", str(spawn["yaw_rad"])]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": str(share / "config/bridge.yaml"), "use_sim_time": True}]),
    ]


def generate_launch_description():
    domain = os.environ.get("ROS_DOMAIN_ID")
    check_domain(domain)
    share = Path(get_package_share_directory("robot_sim"))
    settings = yaml.safe_load((share / "config/sim_config.yaml").read_text())
    # package://xpkg_urdf_echo_plus/... mesh paths resolve from the folder above that share folder.
    meshes = str(Path(get_package_share_directory("xpkg_urdf_echo_plus")).parent)
    resources = os.pathsep.join(filter(None, [meshes, os.environ.get("IGN_GAZEBO_RESOURCE_PATH")]))
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="room", description="worlds/<world>.sdf"),
        # Gazebo transport ignores ROS_DOMAIN_ID: the partition keeps people's sims apart on a shared box.
        SetEnvironmentVariable("IGN_PARTITION", f"gappler_sim_{domain or 'default'}"),
        SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", resources),
        OpaqueFunction(function=start_sim, args=[share, settings]),
    ])
