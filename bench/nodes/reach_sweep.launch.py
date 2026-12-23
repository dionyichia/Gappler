"""MoveIt alone (no arm, no controllers), with the gripper drawn open. Started by bench/reach_sweep.sh only."""
from pathlib import Path
import sys

from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "nav/robot_sim/launch"))
from sim_paths import open_fingers  # noqa: E402
import yaml  # noqa: E402

WIDTH = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())["gripper_standin"]["open_width_m"]


def generate_launch_description():
    config = MoveItConfigsBuilder("rm_65_with_gripper", package_name="rm_65_w_gripper_config").to_moveit_configs()
    text = config.robot_description["robot_description"]
    config.robot_description["robot_description"] = open_fingers(text, WIDTH)
    return LaunchDescription([Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                                   parameters=[config.to_dict(), {"allow_trajectory_execution": False}])])
