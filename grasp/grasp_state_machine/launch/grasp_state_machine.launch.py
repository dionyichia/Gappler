from gappler_common import ROOT
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

# Read from the repo, not install/, so editing a config file needs no rebuild. Later files win.
CONFIG_FILES = [str(ROOT / "shared/global_config.yaml"), str(ROOT / "grasp/grasp_config.yaml")]


def state_machine(context):
    moveit_config = MoveItConfigsBuilder(
        "rm_65_with_gripper", package_name="rm_65_w_gripper_config"
    ).to_moveit_configs()
    # Gazebo stamps camera frames with sim time: without it every centroid looks too old (T0.25j).
    sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
    extra = LaunchConfiguration("params_file").perform(context)
    return [Node(
        package="grasp_state_machine",
        executable="grasp_state_machine",
        output="screen",
        parameters=[moveit_config.to_dict(), *CONFIG_FILES, *([extra] if extra else []),
                    {"use_sim_time": sim_time}],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"],
                              description="true only against a simulator that publishes /clock"),
        DeclareLaunchArgument("params_file", default_value="",
                              description="simulation: one more parameter file, read after grasp_config.yaml"),
        OpaqueFunction(function=state_machine),
    ])
