"""Guards for the simulation launch (T0.25a). Stdlib only, so bench L0 can import it without ROS."""
import copy
import math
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


def check_meshes(world_file: Path) -> None:
    """Refuse a world whose furniture meshes are missing: Gazebo starts anyway and the LiDAR sees through them."""
    missing = [uri.text for uri in ET.parse(world_file).getroot().iter("uri")
               if "://" not in uri.text and not (world_file.parent / uri.text).is_file()]
    if missing:
        raise ValueError(f"REFUSED: {len(missing)} furniture meshes missing, first {missing[0]}. "
                         "Run nav/robot_sim/scripts/fetch_furniture.py, then build again")


def open_fingers(urdf: str, width_m: float) -> str:
    """The description with the gripper drawn open (T0.25j), pads width_m apart.

    The vendor model's fixed finger joints are closed, which would push a box away. This turns them the
    way the real linkage moves: each finger swings out about its first joint (gripper_joint1, 3) and its
    pad turns back by the same angle (gripper_joint2, 4), so the pads stay parallel. Moving the pads
    alone leaves the first links in the box's way. Signs follow the vendor joint axes
    (arm/vendor/eg2_4b_description: joint1 and 4 about +x, joint2 and 3 about -x). The pads also move
    about 4 mm forward, as on the real gripper. Assumes the pads touch at angle 0, as the meshes do.
    """
    root = ET.fromstring(urdf)
    origins = {}
    for number in range(1, 5):
        origins[number] = root.find(f".//joint[@name='gripper_joint{number}']/origin")
        if origins[number] is None:
            raise ValueError(f"no joint gripper_joint{number} with an origin in the robot description")
    # One pad moves out a * (1 - cos q) + b * sin q, where (a, b) is the pad joint's offset from the
    # finger joint. Solved for q. 71 mm gives 0.88 rad, a hair past the vendor limit of 0.872.
    _, a, b = (float(v) for v in origins[2].get("xyz").split())
    a, b = abs(a), abs(b)
    reach = (width_m / 2 - a) / math.hypot(a, b)
    if not -1 <= reach <= 1:
        raise ValueError(f"the gripper cannot open to {width_m} m")
    angle = math.asin(reach) + math.atan2(a, b)
    for number, sign in ((1, 1), (2, -1), (3, -1), (4, 1)):
        origins[number].set("rpy", f"{sign * angle} 0 0")
    return ET.tostring(root, encoding="unicode")


def move_box(world: str, box: str, mount_x_m: float, distance_m: float) -> str:
    """The grasp world with its box distance_m ahead of the simulated arm's base, the table moved along with it."""
    root = ET.fromstring(world)
    poses = [root.find(f"world/model[@name='{name}']/pose") for name in (box, "table")]
    shift = mount_x_m + distance_m - float(poses[0].text.split()[0])
    for pose in poses:
        x, *rest = pose.text.split()
        pose.text = " ".join([f"{float(x) + shift:.4f}", *rest])
    return ET.tostring(root, encoding="unicode")


def add_glasses(world: str, box: str, look_at: str, settings: dict, size_px: int, focal_px: float):
    """The grasp world with a blue box beside the brown one and a camera at the glasses' place.
    Returns (world, camera pose x y z roll pitch yaw). The scene is the same for both values of look_at. Only the names
    differ: the box looked at is called `box`, the one the gripper stand-in can hold, and the other "second_box"."""
    root = ET.fromstring(world)
    brown = root.find(f"world/model[@name='{box}']")
    blue = copy.deepcopy(brown)
    place = [float(v) for v in brown.findtext("pose").split()]
    aside = [place[0], place[1] + settings["second_box_beside_m"], *place[2:]]
    blue.find("pose").text = " ".join(map(str, aside))
    for name, model in (("brown", brown), ("blue", blue)):
        model.set("name", box if name == look_at else "second_box")
        next(model.iter("albedo_map")).text = settings["colours"][name]
    eyes = [a + b for a, b in zip(place, settings["from_box_m"])]
    dx, dy, dz = ((a + b) / 2 - e for a, b, e in zip(place, aside, eyes))  # at the middle of the two boxes
    pose = [*eyes, 0.0, math.atan2(-dz, math.hypot(dx, dy)), math.atan2(dy, dx)]
    glasses = ET.fromstring(f"""<model name="glasses"><static>true</static><pose>{" ".join(map(str, pose))}</pose>
      <link name="link"><sensor name="glasses_camera" type="camera"><topic>/sim/glasses/image</topic>
        <update_rate>{settings["rate_hz"]}</update_rate><always_on>true</always_on>
        <camera><horizontal_fov>{2 * math.atan(size_px / (2 * focal_px))}</horizontal_fov>
          <image><width>{size_px}</width><height>{size_px}</height><format>R8G8B8</format></image>
          <clip><near>0.1</near><far>10</far></clip></camera></sensor></link></model>""")
    root.find("world").extend([blue, glasses])
    return ET.tostring(root, encoding="unicode"), pose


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
