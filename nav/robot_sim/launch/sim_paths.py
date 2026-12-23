"""Guards for the simulation launch (T0.25a). Stdlib only, so bench L0 can import it without ROS."""
from pathlib import Path
import xml.etree.ElementTree as ET

REAL_ROBOT_DOMAIN = "91"  # quickstart_terminals.sh runs real robot sessions here


def sim_map_dir(world: str, real: Path, root: Path) -> Path:
    """The map folder for one sim world. Refuses to hand back the real lab map folder."""
    result = root / world
    if result.resolve() == real.resolve():
        raise ValueError(f"REFUSED: sim map folder {result} is the real map folder")
    return result


def check_domain(domain: str | None) -> None:
    """Refuse to start the simulation on the real robot's ROS domain."""
    if domain is not None and domain.strip() == REAL_ROBOT_DOMAIN:
        raise ValueError(f"REFUSED: ROS_DOMAIN_ID {REAL_ROBOT_DOMAIN} is for real robot sessions")


def check_no_arm_driver(process_list: str) -> None:
    """Refuse the simulated arm while a real arm driver runs on this machine."""
    if "rm_driver" in process_list:
        raise ValueError(f"REFUSED: a real arm driver is running: {process_list.strip()[:200]}")


def open_fingers(urdf: str, width_m: float) -> str:
    """The description with the gripper drawn open (T0.25j). The vendor model's fixed finger joints are
    closed, which would push the box away. Moves the two pad joints apart by width_m in total."""
    root = ET.fromstring(urdf)
    for name, side in (("gripper_joint2", -1), ("gripper_joint4", 1)):
        origin = root.find(f".//joint[@name='{name}']/origin")
        if origin is None:
            raise ValueError(f"no joint {name} with an origin in the robot description")
        x, y, z = (float(v) for v in origin.get("xyz").split())
        origin.set("xyz", f"{x} {y + side * width_m / 2} {z}")
    return ET.tostring(root, encoding="unicode")


def spawn_for(world: str, spawn: dict) -> dict:
    """The start pose for one world: its own entry in the spawn config, else the "default" entry."""
    chosen = spawn.get(world, spawn["default"])
    missing = [key for key in ("x_m", "y_m", "yaw_rad") if key not in chosen]
    if missing:
        raise ValueError(f"spawn entry for {world!r} lacks {missing}")
    return chosen


def lidar_cloud_topic(odom_source: str) -> str:
    """ROS topic the bridge puts Gazebo's PointCloud2 on. In fastlivo mode /livox/lidar carries CustomMsg instead."""
    if odom_source == "wheel":
        return "/livox/lidar"
    if odom_source == "fastlivo":
        return "/sim/lidar_points"  # cloud_to_livox_custom.py turns it into CustomMsg on /livox/lidar
    raise ValueError(f"odom_source must be wheel or fastlivo, got {odom_source!r}")


def odom_tf_topic(odom_source: str) -> str:
    """Gazebo topic DiffDrive puts odom -> robot_base_link on. Only "tf" is bridged into ROS (bridge.yaml)."""
    if odom_source == "wheel":
        return "tf"
    if odom_source == "fastlivo":
        return "wheel_tf_unused"  # nothing bridges it, so fastlivo_odom_bridge owns the edge alone
    raise ValueError(f"odom_source must be wheel or fastlivo, got {odom_source!r}")
