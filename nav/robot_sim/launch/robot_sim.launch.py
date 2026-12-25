"""Simulated Gappler base in Gazebo Fortress, headless (T0.25a). Starts no hardware driver.

Requires shared/ on PYTHONPATH for gappler_common. Refuses ROS domain 91 and points
GAPPLER_MAP_DIR at a sim-only folder, so a SLAM run can never overwrite the real lab map.
slam:=true also runs the real robot_slam mapping launch on the simulated LiDAR, hardware parts off.
"""
import math
import os
from pathlib import Path
import subprocess
import sys

from ament_index_python.packages import PackageNotFoundError, get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro
import yaml

import gappler_common

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # sim_paths.py sits beside this file
from sim_paths import (add_glasses, check_domain, check_meshes, check_no_arm_driver, lidar_cloud_topic, move_box, odom_tf_topic,  # noqa: E402
                       open_fingers, sim_map_dir, spawn_for)
from frame_parts import frame_boxes  # noqa: E402


def words(values):
    return " ".join(map(str, values))


ARM_PACKAGES = ("rm_description", "rm_65_w_gripper_config", "eg2_4b_description", "realsense2_description")


def arm_resource_paths():
    """Folders Gazebo searches for the arm's shapes. Fails with the fix if the arm build is not sourced."""
    try:
        shares = {name: get_package_share_directory(name) for name in ARM_PACKAGES}
    except PackageNotFoundError as error:
        raise RuntimeError(f"arm:=true needs ./build.sh arm, then source install/setup.bash ({error})") from error
    return [str(Path(path).parent) for path in shares.values()]


def start_sim(context, share, settings):
    world = LaunchConfiguration("world").perform(context)
    map_dir = sim_map_dir(world, real=gappler_common.path("map_dir"),
                          root=Path(settings["map_dir_root"]).expanduser())
    map_dir.mkdir(parents=True, exist_ok=True)
    os.environ["GAPPLER_MAP_DIR"] = str(map_dir)

    odom_source = LaunchConfiguration("odom_source").perform(context)
    cloud_topic = lidar_cloud_topic(odom_source)
    geometry = gappler_common.config()["geometry"]
    chassis, wheels, lidar = settings["chassis"], settings["wheels"], settings["lidar"]
    camera = settings["camera"]
    boxes = frame_boxes(settings["frame"], settings["posts"], chassis, geometry["arm_mount"]["xyz_m"][2])
    mappings = {
        "lidar_xyz": words(geometry["lidar_mount"]["xyz_m"]),
        "lidar_rpy": words(geometry["lidar_mount"]["rpy_rad"]),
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
        "odom_hz": settings["drive"]["odom_publish_hz"],
        "odom_tf_topic": odom_tf_topic(odom_source),
        "lidar_hz": lidar["rate_hz"],
        "imu_xyz": words(settings["imu"]["position_in_lidar_m"]),
        "imu_hz": settings["imu"]["rate_hz"],
        "lidar_h_samples": lidar["horizontal_samples"],
        "lidar_v_samples": lidar["vertical_samples"],
        "lidar_v_min_deg": lidar["vertical_min_deg"],
        "lidar_v_max_deg": lidar["vertical_max_deg"],
        "lidar_range_min": lidar["range_min_m"],
        "lidar_range_max": lidar["range_max_m"],
        "camera_xyz": words(camera["position_in_lidar_m"]),
        "camera_hz": camera["rate_hz"],
        "camera_width": camera["width"],
        "camera_height": camera["height"],
        "camera_fx": camera["fx"],
        "camera_fy": camera["fy"],
        "camera_cx": camera["cx"],
        "camera_cy": camera["cy"],
        "camera_near": camera["clip_near_m"],
        "camera_far": camera["clip_far_m"],
        "camera_hfov": 2 * math.atan(camera["width"] / (2 * camera["fx"])),
        **{name: words(box) for name, box in boxes.items()},
    }
    self_filter = LaunchConfiguration("self_filter").perform(context) == "true"
    arm = LaunchConfiguration("arm").perform(context) == "true"
    before_sim = []
    if arm:
        check_no_arm_driver(subprocess.run(["pgrep", "-af", "rm_driver"], capture_output=True, text=True).stdout)
        resources = os.pathsep.join(filter(None, arm_resource_paths() + [context.environment.get("IGN_GAZEBO_RESOURCE_PATH")]))
        before_sim.append(SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", resources))
        # Gazebo does not look in ROS's lib folder for plugins, and the arm's controller plugin lives there.
        plugins = os.pathsep.join(filter(None, [str(Path(get_package_prefix("gz_ros2_control")) / "lib"),
                                                context.environment.get("IGN_GAZEBO_SYSTEM_PLUGIN_PATH")]))
        before_sim.append(SetEnvironmentVariable("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", plugins))
        mount = geometry["arm_mount"]
        arm_xyz = [settings["arm"]["mount_x_m"], *mount["xyz_m"][1:]]  # sim-only x, see sim_config.yaml
        mappings.update(arm="true", arm_xyz=words(arm_xyz), arm_rpy=words(mount["rpy_rad"]),
                        arm_start=words(settings["arm"]["start_pose_rad"]))
        wrist = settings["wrist_camera"]
        mappings.update(wrist_hz=wrist["rate_hz"], wrist_width=wrist["width"], wrist_height=wrist["height"],
                        wrist_fx=wrist["fx"], wrist_fy=wrist["fy"], wrist_cx=wrist["cx"], wrist_cy=wrist["cy"],
                        wrist_near=wrist["clip_near_m"], wrist_far=wrist["clip_far_m"],
                        wrist_hfov=2 * math.atan(wrist["width"] / (2 * wrist["fx"])))
    standin = settings["gripper_standin"]
    grasping = arm and world in standin["worlds"]  # this world has the loose box (T0.25j)
    if grasping:
        mappings["grasp_box"] = standin["model"]
    description = xacro.process_file(
        str(share / "urdf/gappler_robot.urdf.xacro"),
        mappings={key: str(value) for key, value in mappings.items()},
    ).toxml()
    if grasping:
        description = open_fingers(description, standin["open_width_m"])

    world_file = share / "worlds" / f"{world}.sdf"
    check_meshes(world_file)
    distance = LaunchConfiguration("box_distance_m").perform(context)
    look_at = LaunchConfiguration("glasses").perform(context)
    if distance or look_at:
        if not grasping:
            raise RuntimeError(f"box_distance_m and glasses need arm:=true and a world in {standin['worlds']}")
        # A changed copy in the sim's own folder, beside links to the textures: the world names them by relative path.
        folder = map_dir / "moved_box"
        folder.mkdir(exist_ok=True)
        for textures in (share / "worlds").iterdir():
            if textures.is_dir():
                (folder / textures.name).unlink(missing_ok=True)
                (folder / textures.name).symlink_to(textures.resolve())
        changed = world_file.read_text()
        if distance:
            changed = move_box(changed, standin["model"], settings["arm"]["mount_x_m"], float(distance))
        if look_at:
            worn = gappler_common.config("aria", "aria_device")  # the size the real glasses app publishes
            size_px, focal_px = worn["undistorted_image_size_px"], float(worn["undistorted_focal_length_px"])
            glasses = settings["glasses"]
            glasses["colours"] = {name: glasses[name] for name in ("brown", "blue")}
            changed, glasses_pose = add_glasses(changed, standin["model"], look_at, glasses, size_px, focal_px)
        world_file = folder / world_file.name
        world_file.write_text(changed)

    spawn = spawn_for(world, settings["spawn"])
    actions = before_sim + [
        ExecuteProcess(cmd=["ign", "gazebo", "-s", "-r", "--headless-rendering",
                            str(world_file)], output="screen"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": description, "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-topic", "robot_description", "-name", "gappler",
                        "-x", str(spawn["x_m"]), "-y", str(spawn["y_m"]), "-Y", str(spawn["yaw_rad"])]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": str(share / "config/bridge.yaml"), "use_sim_time": True}],
             remappings=[] if cloud_topic == "/livox/lidar" else [("/livox/lidar", cloud_topic)]),
        # Included here, not run as a second launch: it reads GAPPLER_MAP_DIR (set above) when it is loaded.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("robot_slam"), "launch", "slam_mapping.launch.py"])),
            launch_arguments={"use_sim_time": "true", "lidar_driver": "false", "robot_model": "false",
                              "base_driver": "false", "rviz": "false", "nav2": LaunchConfiguration("nav2"),
                              "odom_source": LaunchConfiguration("odom_source"),
                              # The self-filter removes the frame itself, so the scan starts where the LiDAR does.
                              "scan_range_min": str(lidar["range_min_m"] if self_filter else settings["scan_range_min_m"]),
                              "scan_cloud_topic": "/cloud_self_filtered" if self_filter else "/cloud_relay"}.items(),
            condition=IfCondition(LaunchConfiguration("slam")),
        ),
    ]
    if self_filter:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/self_filter.launch.py")),
            launch_arguments={"use_sim_time": "true",
                              "fastlivo_input": "true" if odom_source == "fastlivo" else "false"}.items()))
    if LaunchConfiguration("gui").perform(context) == "true":
        actions.append(ExecuteProcess(cmd=["ign", "gazebo", "-g"], output="log"))
        actions.append(Node(package="rviz2", executable="rviz2", output="log", parameters=[{"use_sim_time": True}],
                            arguments=["-d", str(share / "config/robot_view.rviz")]))
    if odom_source == "fastlivo":  # the real driver publishes CustomMsg here, so the sim does too
        actions.append(Node(package="robot_sim", executable="cloud_to_livox_custom.py", output="screen",
                            parameters=[{"lines": lidar["custom_msg_lines"], "use_sim_time": True}]))
    if arm:  # no joint_state_broadcaster: Gazebo already bridges every joint to /joint_states
        actions.append(Node(package="controller_manager", executable="spawner", output="screen",
                            arguments=["rm_group_controller", "--controller-manager-timeout", "60"]))
        from moveit_configs_utils import MoveItConfigsBuilder  # here, so arm:=false does not need MoveIt
        moveit = MoveItConfigsBuilder("rm_65_with_gripper",
                                      package_name="rm_65_w_gripper_config").to_moveit_configs()
        actions.append(Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                            # MoveIt Task Constructor plans are run through this capability, as in the
                            # vendor's move_group.launch.py. The AnyGrasp path needs it.
                            parameters=[moveit.to_dict(), {"use_sim_time": True,
                                        "capabilities": "move_group/ExecuteTaskSolutionCapability"}]))
        actions.append(Node(package="ros_gz_bridge", executable="parameter_bridge", name="wrist_camera_bridge",
                            output="screen", parameters=[{"config_file": str(share / "config/bridge_wrist_camera.yaml"),
                                                          "use_sim_time": True}]))
        # Gazebo gives depth as float metres, the grasp code reads 16-bit millimetres (0 = nothing).
        actions.append(Node(package="depth_image_proc", executable="convert_metric_node", output="screen",
                            parameters=[{"use_sim_time": True}],
                            remappings=[("image_raw", "/sim/wrist_camera/depth_m"),
                                        ("image", "/camera/camera/aligned_depth_to_color/image_raw")]))
    if grasping:
        actions.append(Node(package="ros_gz_bridge", executable="parameter_bridge", name="gripper_bridge",
                            output="screen", parameters=[{"config_file": str(share / "config/bridge_gripper.yaml"),
                                                          "use_sim_time": True}]))
        keys = ("model", "size_m_box", "open_width_m", "close_margin_m", "pad_tip_m",
                "pad_length_m", "pad_half_width_m", "min_pad_overlap_m",
                "release_position_min")
        actions.append(Node(package="robot_sim", executable="gripper_standin.py", output="screen",
                            parameters=[{**{key: standin[key] for key in keys}, "use_sim_time": True}]))
    if look_at:
        actions.append(Node(package="ros_gz_bridge", executable="parameter_bridge", name="glasses_bridge",
                            output="screen", parameters=[{"config_file": str(share / "config/bridge_glasses.yaml"),
                                                          "use_sim_time": True}]))
        actions.append(Node(package="robot_sim", executable="sim_glasses.py", output="screen",
                            parameters=[{"look_at": standin["model"], "pose": glasses_pose, "size_px": size_px,
                                         "focal_px": focal_px, "use_sim_time": True}]))
    return actions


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
        DeclareLaunchArgument("slam", default_value="false", choices=["true", "false"],
                              description="true: run robot_slam/slam_mapping.launch.py against the simulation"),
        DeclareLaunchArgument("nav2", default_value="false", choices=["true", "false"],
                              description="true: also start Nav2 (needs slam:=true)"),
        DeclareLaunchArgument("odom_source", default_value="wheel", choices=["wheel", "fastlivo"],
                              description="wheel: DiffDrive publishes odom -> robot_base_link; fastlivo: fastlivo_odom_bridge does"),
        # Gazebo transport ignores ROS_DOMAIN_ID: the partition keeps people's sims apart on a shared box.
        SetEnvironmentVariable("IGN_PARTITION", f"gappler_sim_{domain or 'default'}"),
        SetEnvironmentVariable("IGN_GAZEBO_RESOURCE_PATH", resources),
        DeclareLaunchArgument("arm", default_value="false", choices=["true", "false"],
                              description="true: add the RM65 arm and wrist camera (needs ./build.sh arm)"),
        DeclareLaunchArgument("self_filter", default_value="false", choices=["true", "false"],
                              description="true: cut the robot's own shape out of /scan instead of everything closer than scan_range_min_m"),
        DeclareLaunchArgument("gui", default_value="false", choices=["true", "false"],
                              description="true: also open the Gazebo and RViz windows (needs a desktop)"),
        DeclareLaunchArgument("glasses", default_value="", choices=["", "brown", "blue"],
                              description="grasp world: add a second, blue box and simulated glasses looking at this box"),
        DeclareLaunchArgument("box_distance_m", default_value="",
                              description="grasp world: box centre ahead of the arm's base, table moved along. Empty: as in the world file"),
        OpaqueFunction(function=start_sim, args=[share, settings]),
    ])