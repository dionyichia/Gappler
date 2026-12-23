import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node, SetParameter, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

from gappler_common import path, static_transform_args


# Where saved maps live: `map_dir` in shared/global_config.yaml, overridden by
# exporting GAPPLER_MAP_DIR. Needs `source nav/nav_env.sh` (or global_env.sh) first, so gappler_common imports.
#   mapping writes  <map_dir>/current_map
#   localisation reads <map_dir>/completed_map
MAP_DIR = str(path("map_dir"))


def generate_launch_description():
    # Network addresses are an operator prerequisite, not a launch side effect.

    # Simulation switches. Every default is today's hardware behaviour; robot_sim.launch.py sets them for the simulated robot.
    use_sim_time_arg = DeclareLaunchArgument(
        "use_sim_time", default_value="false", choices=["true", "false"],
        description="true: every node here and Nav2 run on the simulation clock (/clock)",
    )
    lidar_driver_arg = DeclareLaunchArgument(
        "lidar_driver", default_value="true", choices=["true", "false"],
        description="false: do not start the Livox driver (something else publishes /livox/lidar)",
    )
    robot_model_arg = DeclareLaunchArgument(
        "robot_model", default_value="true", choices=["true", "false"],
        description="false: do not publish the robot model or the LiDAR and arm mount transforms (something else does)",
    )
    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="true", choices=["true", "false"],
        description="false: do not start RViz",
    )
    nav2_params_file = os.path.join(
        get_package_share_directory("robot_slam"), "config", "nav2_params.yaml"
    )
    nav2_params_file_arg = DeclareLaunchArgument(
        "nav2_params_file", default_value=nav2_params_file,
        description="parameter file handed to Nav2",
    )
    scan_range_min_arg = DeclareLaunchArgument(
        "scan_range_min", default_value="0.1",
        description="closest return kept in /scan, in metres (the simulation raises it to cut hits on its own frame)",
    )
    # Last in every node's parameter list, so it wins over any use_sim_time in a parameter file.
    sim_time = {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}

    # Auto-saves the map every 30 s during mapping so progress is not lost
    map_autosave = ExecuteProcess(
        cmd=[
            "bash",
            "-c",
            "while true; do sleep 30; "
            f"ros2 run nav2_map_server map_saver_cli -f {MAP_DIR}/current_map "
            "--ros-args -p save_map_timeout:=5.0; done",
        ],
        output="screen",
    )

    urdf_file_path = PathJoinSubstitution(
        [FindPackageShare("xpkg_urdf_echo_plus"), "urdf", "model.urdf"]
    )
    robot_description = ParameterValue(
        Command(["xacro ", urdf_file_path]), value_type=str
    )
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}, sim_time],
        condition=IfCondition(LaunchConfiguration("robot_model")),
    )
    joint_state_publisher = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        output="screen",
        parameters=[sim_time],
        condition=IfCondition(LaunchConfiguration("robot_model")),
    )

    # odom_source: wheel (default, unchanged) or fastlivo. In fastlivo mode FAST-LIVO2 owns odom -> robot_base_link through
    # fastlivo_odom_bridge, so the base driver must not publish that TF. The vendor launch starts the driver in a 15 s TimerAction
    # and reads pub_tf once, so the SetParameter group must be unscoped or it closes before the timer fires (measured with stub nodes,
    # T3.5e write-up). The vendor launch is included, not copied. /odom stays on the wheels either way (the mapper's twist is zero).
    odom_source_arg = DeclareLaunchArgument(
        "odom_source", default_value="wheel", choices=["wheel", "fastlivo"],
        description="wheel: the base driver publishes odom -> robot_base_link. fastlivo: FAST-LIVO2 does, through fastlivo_odom_bridge.",
    )
    odom_is_fastlivo = PythonExpression(["'", LaunchConfiguration("odom_source"), "' == 'fastlivo'"])

    # base_driver:=false starts no base driver at all (the live runbook pushes the base by hand and starts the driver once at the end,
    # through base_driver_check.launch.py, to confirm it publishes no odom TF). Default true: both modes start it as before.
    base_driver_arg = DeclareLaunchArgument(
        "base_driver", default_value="true", choices=["true", "false"],
        description="false: do not start the base driver (xnode_comm, xnode_vehicle)",
    )
    base_driver_on = PythonExpression(["'", LaunchConfiguration("base_driver"), "' == 'true'"])

    echo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("xpkg_demo"),
                        "demo_vehicle/ROS2/launch",
                        "bringup_basic_ctrl.launch.py",
                    ]
                )
            ]
        ),
        condition=IfCondition(PythonExpression(["not ", odom_is_fastlivo, " and ", base_driver_on])),
    )
    echo_launch_fastlivo = GroupAction(
        scoped=False,
        condition=IfCondition(PythonExpression([odom_is_fastlivo, " and ", base_driver_on])),
        actions=[
            SetParameter(name="pub_tf", value=False),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [
                        PathJoinSubstitution(
                            [
                                FindPackageShare("xpkg_demo"),
                                "demo_vehicle/ROS2/launch",
                                "bringup_basic_ctrl.launch.py",
                            ]
                        )
                    ]
                )
            ),
        ],
    )

    livox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        FindPackageShare("robot_slam"),
                        "launch",
                        "lidar_only.launch.py",
                    ]
                )
            ]
        ),
        # CustomMsg for FAST-LIVO2, PointCloud2 for the SLAM Toolbox path otherwise.
        launch_arguments={"xfer_format": PythonExpression(["1 if ", odom_is_fastlivo, " else 0"])}.items(),
        condition=IfCondition(LaunchConfiguration("lidar_driver")),
    )

    # QoS relay: bridges RELIABLE livox → BEST_EFFORT for pointcloud_to_laserscan
    qos_relay_node = Node(
        package="qos_relay",
        executable="qos_relay.py",
        name="qos_relay",
        output="screen",
        parameters=[sim_time],
        condition=UnlessCondition(odom_is_fastlivo),
    )

    # fastlivo mode: the driver publishes CustomMsg, so this replaces qos_relay (/livox/lidar -> /cloud_relay, best effort).
    custom_to_cloud_node = Node(
        package="robot_slam",
        executable="livox_custom_to_cloud.py",
        name="livox_custom_to_cloud",
        parameters=[os.path.join(get_package_share_directory("robot_slam"), "config", "livox_custom_to_cloud.yaml"), sim_time],
        output="screen",
        condition=IfCondition(odom_is_fastlivo),
    )

    # fastlivo mode: odom -> robot_base_link from the mapper's /aft_mapped_to_init. The mapper itself runs outside this launch
    # and must have its own /tf remapped off the shared tree (-r /tf:=/fastlivo/tf -r /tf_static:=/fastlivo/tf_static).
    odom_bridge_node = Node(
        package="robot_slam",
        executable="fastlivo_odom_bridge.py",
        name="fastlivo_odom_bridge",
        output="screen",
        parameters=[os.path.join(get_package_share_directory("robot_slam"), "config", "fastlivo_bridge.yaml"), sim_time],
        condition=IfCondition(odom_is_fastlivo),
    )

    # Static TF: robot_base_link → livox_frame (LiDAR offset from robot centre)
    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_livox",
        arguments=static_transform_args("lidar_mount"),
        parameters=[sim_time],
        condition=IfCondition(LaunchConfiguration("robot_model")),
    )

    # Arm is physically mounted 0.18 m forward and 0.558 m above robot_base_link (the floor).
    # Yaw=π rotates the arm frame 180° so its X-axis (forward) aligns with the
    # robot's forward direction (arm was mounted facing backward).
    # This static TF bridges the SLAM tree and the arm tree so object_approach_node
    # can transform directly from base_link (arm frame) → map via TF.
    # Both SLAM launches read shared/global_config.yaml geometry.arm_mount.
    # A future combined URDF with this fixed joint would retire both publishers.
    arm_mount_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="robot_base_to_arm",
        arguments=static_transform_args("arm_mount"),
        parameters=[sim_time],
        condition=IfCondition(LaunchConfiguration("robot_model")),
    )

    pointcloud_to_laserscan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        parameters=[
            {
                "target_frame": "livox_frame",
                "transform_tolerance": 0.01,
                "min_height": -0.1,
                "max_height": 0.5,
                "angle_min": -3.14159,
                "angle_max": 3.14159,
                "angle_increment": 0.00872,
                "scan_time": 0.1,
                "range_min": 0.1,
                "range_max": 40.0,
                "use_inf": True,
            },
            {"range_min": ParameterValue(LaunchConfiguration("scan_range_min"), value_type=float)},
            sim_time,
        ],
        remappings=[("/cloud_in", "/cloud_relay")],
    )

    slam_toolbox_dir = get_package_share_directory("robot_slam")
    # fastlivo mode maps from the FAST-LIVO2 poses alone: scan matching and loop closing off (the fastlivo SLAM yaml, T3.5e).
    slam_config_dir = os.path.join(slam_toolbox_dir, "config")
    slam_params_file = PythonExpression(
        ["'", slam_config_dir, "/slam_toolbox_fastlivo.yaml' if ", odom_is_fastlivo, " else '", slam_config_dir, "/slam_toolbox.yaml'"]
    )

    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_params_file, sim_time],
        remappings=[("scan", "/scan")],
        arguments=["--ros-args", "--log-level", "WARN"],
    )

    pose_publisher_node = Node(
        package="pose_publisher",
        executable="pose_publisher.py",
        name="pose_publisher",
        output="screen",
        parameters=[sim_time],
    )
    goal_reached_node = Node(
        package="goal_reached",
        executable="goal_reached_publisher.py",
        name="goal_reached_publisher",
        output="screen",
        parameters=[sim_time],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=[
            "-d",
            os.path.join(
                get_package_share_directory("robot_slam"), "config", "slam.rviz"
            ),
            "--ros-args",
            "--log-level",
            "WARN",
        ],
        parameters=[sim_time],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"]
                )
            ]
        ),
        launch_arguments={
            "autostart": "false",  # start_nav2 below sends the start
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "params_file": LaunchConfiguration("nav2_params_file"),
        }.items(),
    )
    # Every Nav2 speed command must pass velocity_smoother, which holds the speed limits. Humble's navigation_launch.py sends only the
    # controller through it: behavior_server (spin, back up) publishes /cmd_vel straight to the wheels. This remap closes that gap.
    nav2_smoothed = GroupAction([SetRemap(src="cmd_vel", dst="cmd_vel_nav"), nav2])
    # nav2:=false starts the chain without any Nav2 server (the live runbook: nothing can be sent a goal). Default true, as before.
    nav2_arg = DeclareLaunchArgument("nav2", default_value="true", choices=["true", "false"],
                                     description="false: do not start Nav2 (the 25 s delayed start is skipped)")
    delayed_nav2 = TimerAction(period=25.0, actions=[nav2_smoothed], condition=IfCondition(LaunchConfiguration("nav2")))
    # With autostart, Nav2's manager asks for the first step at once. If the reply comes before the programs have found each other it is
    # lost ("client will not receive response") and the manager waits forever: docs/bench-runs/2026-12-22-pluto-nav2-startup-hang.txt.
    # So load Nav2 first and send STARTUP (command 0) 5 s later.
    start_nav2 = TimerAction(period=30.0, condition=IfCondition(LaunchConfiguration("nav2")), actions=[ExecuteProcess(
        cmd=["ros2", "service", "call", "/lifecycle_manager_navigation/manage_nodes", "nav2_msgs/srv/ManageLifecycleNodes",
             "{command: 0}"], output="screen")])

    return LaunchDescription(
        [
            odom_source_arg,
            nav2_arg,
            base_driver_arg,
            use_sim_time_arg,
            lidar_driver_arg,
            robot_model_arg,
            rviz_arg,
            nav2_params_file_arg,
            scan_range_min_arg,
            map_autosave,
            robot_state_publisher,
            joint_state_publisher,
            echo_launch,
            echo_launch_fastlivo,
            livox_launch,
            qos_relay_node,
            custom_to_cloud_node,
            odom_bridge_node,
            static_tf_node,
            arm_mount_tf,
            pointcloud_to_laserscan,
            slam_toolbox,
            delayed_nav2,
            start_nav2,
            pose_publisher_node,
            goal_reached_node,
            rviz,
        ]
    )
