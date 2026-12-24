"""LiDAR self-filter (T3.12): starts nav/robot_slam/scripts/self_filter.py with the robot's shape from the simulation model.

Works for the simulated and the real robot, and moves nothing. The filter only publishes a new topic, so nothing changes until
something reads it: slam_mapping.launch.py scan_cloud_topic:=/cloud_self_filtered (robot_sim.launch.py self_filter:=true does both).
On the real robot the frame sizes are still partly photo estimates: tape them before trusting this there.
"""
import os
from pathlib import Path
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml

import gappler_common

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # frame_parts.py sits beside this file
from frame_parts import body_boxes  # noqa: E402


def start(context):
    settings = yaml.safe_load((Path(get_package_share_directory("robot_sim")) / "config/sim_config.yaml").read_text())
    arm_z = gappler_common.config()["geometry"]["arm_mount"]["xyz_m"][2]
    actions = []
    try:
        arm = xacro.process_file(os.path.join(get_package_share_directory("rm_description"),
                                              "urdf/rm_65_w_gripper.urdf.xacro")).toxml()
    except PackageNotFoundError:
        arm = ""
        actions.append(LogInfo(msg="self-filter: rm_description is not sourced (./build.sh arm), so the arm is NOT filtered"))
    parameters = [os.path.join(get_package_share_directory("robot_slam"), "config/self_filter.yaml"),
                  {"body_boxes": body_boxes(settings["frame"], settings["posts"], settings["chassis"], arm_z),
                   "arm_description": ParameterValue(arm, value_type=str),
                   "use_sim_time": LaunchConfiguration("use_sim_time").perform(context) == "true"}]
    names = ["self_filter"]
    if LaunchConfiguration("fastlivo_input").perform(context) == "true":
        names.append("self_filter_fastlivo")
    return actions + [Node(package="robot_slam", executable="self_filter.py", name=name, output="screen", parameters=parameters)
                      for name in names]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"],
                              description="true: run on the simulation clock (/clock)"),
        DeclareLaunchArgument("fastlivo_input", default_value="false", choices=["true", "false"],
                              description="true: also publish a filtered CustomMsg on /livox/lidar_self_filtered for FAST-LIVO2"),
        OpaqueFunction(function=start),
    ])
