"""Guards for the simulation launch (T0.25a). Stdlib only, so bench L0 can import it without ROS."""
from pathlib import Path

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

def odom_tf_topic(odom_source: str) -> str:
    """Gazebo topic DiffDrive puts odom -> robot_base_link on. Only "tf" is bridged into ROS (bridge.yaml)."""
    if odom_source == "wheel":
        return "tf"
    if odom_source == "fastlivo":
        return "wheel_tf_unused"  # nothing bridges it, so fastlivo_odom_bridge owns the edge alone
    raise ValueError(f"odom_source must be wheel or fastlivo, got {odom_source!r}")
