"""L4: the simulated Mid-360 feeds our real SLAM mapping launch (T0.25a). Domain 131, simulation only.

Cloud on /livox/lidar, through qos_relay and pointcloud_to_laserscan to /scan, into slam_toolbox, which publishes /map and
map -> odom. The robot then drives, and the mapped position must follow it. The real lab map in ~/maps must not be written.

--odom-source fastlivo (T0.25g): the sim runs odom_source:=fastlivo. /livox/lidar is then CustomMsg, the launch starts the real
fastlivo_odom_bridge and livox_custom_to_cloud, and the bench stand-in plays FAST-LIVO2. The same 0.15 m limit holds.
"""
import argparse
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan, PointCloud2
    from sensor_msgs_py import point_cloud2
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformListener
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_drive import Probe as DriveProbe, stop_process

REPO = Path(__file__).resolve().parents[2]
REAL_MAP = Path("~/maps/current_map.yaml").expanduser()
SIM_MAP = Path("~/maps_sim/room/current_map.yaml").expanduser()
LOG = REPO / "log/robot_sim_slam.log"  # main() points it at robot_sim_slam_fastlivo.log in fastlivo mode


def mtime(path: Path):
    return path.stat().st_mtime if path.exists() else None


class Probe:
    spin_sim = DriveProbe.spin_sim
    _on_truth = DriveProbe._on_truth

    def __init__(self, cloud_topic: bool = True):
        self.node = rclpy.create_node("_robot_sim_slam_probe")
        self.launch = None  # the ros2 launch process, set by main(); fail fast if it dies
        self.sim_time = None
        self.cloud_stamps = []
        self.cloud_frames = set()
        self.scans = []
        self.clouds = []
        self.truth = None  # true pose of the gappler model (bench only)
        self.cmd = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.node.create_subscription(TFMessage, "/sim/ground_truth/poses", self._on_truth, 10)
        self.map_at = None  # simulation time when the first /map arrived
        self.node.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
        if cloud_topic:  # in fastlivo mode /livox/lidar is CustomMsg: one topic, one type
            self.node.create_subscription(PointCloud2, "/livox/lidar", self._on_cloud, qos_profile_sensor_data)
        self.node.create_subscription(LaserScan, "/scan", self.scans.append, qos_profile_sensor_data)
        self.node.create_subscription(OccupancyGrid, "/map", self._on_map,
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node)

    def _on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_cloud(self, msg):
        self.cloud_frames.add(msg.header.frame_id)
        self.cloud_stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self.clouds = self.clouds[-19:] + [msg]

    def _on_map(self, _msg):
        if self.map_at is None:
            self.map_at = self.sim_time

    def wait_until(self, done, wall_limit: float, what: str) -> None:
        end = time.monotonic() + wall_limit
        while not done():
            assert time.monotonic() < end, f"timed out after {wall_limit:.0f} s waiting for {what}"
            assert self.launch is None or self.launch.poll() is None, \
                f"the launch exited (code {self.launch.returncode}) while waiting for {what}: read {LOG}"
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def fresh_scans(self, count: int) -> list:
        self.scans.clear()
        self.wait_until(lambda: len(self.scans) >= count, 60, f"{count} /scan messages")
        return self.scans[:count]


def angle_of(scan, index: int) -> float:
    return math.degrees(scan.angle_min + index * scan.angle_increment)


def test_cloud_frame_and_rate(probe: Probe) -> None:
    probe.wait_until(lambda: probe.cloud_stamps, 60, "/livox/lidar")
    probe.cloud_stamps.clear()
    probe.wait_until(lambda: len(probe.cloud_stamps) >= 21, 60, "21 /livox/lidar clouds")
    # Rate on the simulation clock (header stamps): the simulation need not run at wall speed.
    rate = 20 / (probe.cloud_stamps[20] - probe.cloud_stamps[0])
    assert probe.cloud_frames == {"livox_frame"}, f"frame ids {probe.cloud_frames}"
    assert 8 <= rate <= 12, f"/livox/lidar at {rate:.2f} Hz, expected 8 to 12"
    print(f"PASS test_cloud_frame_and_rate: frame livox_frame, {rate:.2f} Hz", flush=True)


def test_scan_sees_box_ahead(probe: Probe) -> None:
    scan = probe.fresh_scans(1)[0]
    # Take the return nearest angle 0, and require it to be within 1 degree.
    index = min((i for i, value in enumerate(scan.ranges) if math.isfinite(value)), key=lambda i: abs(angle_of(scan, i)))
    centre = round(-scan.angle_min / scan.angle_increment)
    print("/scan bins around 0 deg:", [(round(angle_of(scan, i), 2), round(scan.ranges[i], 3))
                                       for i in range(centre - 3, centre + 4)], flush=True)
    angle, got = angle_of(scan, index), scan.ranges[index]
    assert abs(angle) <= 1, f"no /scan return within 1 deg of straight ahead, nearest is at {angle:.2f} deg"
    # Cube front face at x = 1.25 m minus the LiDAR's x of 0.18 m.
    assert abs(got - 1.07) <= 0.1, f"/scan at {angle:.2f} deg reads {got:.3f} m, expected 1.07 +- 0.1"
    print(f"PASS test_scan_sees_box_ahead: {got:.3f} m at {angle:.2f} deg", flush=True)


def test_slam_publishes_map_and_tf(probe: Probe) -> None:
    probe.wait_until(lambda: probe.map_at is not None, 90, "/map")
    assert probe.map_at <= 40, f"first /map at {probe.map_at:.1f} s of simulation time, expected within 40"
    probe.wait_until(lambda: probe.tf.can_transform("map", "robot_base_link", Time()), 20, "TF map -> robot_base_link")
    print(f"PASS test_slam_publishes_map_and_tf: /map at sim time {probe.map_at:.1f} s, TF available", flush=True)


def test_self_hits_like_real_robot(probe: Probe) -> None:
    # The real LiDAR sees its own frame behind and to the sides, never in front (real /scan, 2026-10-21 bag).
    # Checked on the raw cloud: the sim cuts these hits out of /scan, or they stall SLAM.
    probe.clouds.clear()
    probe.wait_until(lambda: len(probe.clouds) >= 20, 60, "20 /livox/lidar clouds")
    front, behind = [], 0
    for cloud in probe.clouds[:20]:
        seen_behind = False
        for x, y, z in point_cloud2.read_points(cloud, field_names=("x", "y", "z"), skip_nans=True):
            radius = math.hypot(x, y)
            if not (-0.1 <= z <= 0.5 and radius < 0.35):  # the height slice /scan is made from
                continue
            angle = math.degrees(math.atan2(y, x))
            if -75 <= angle <= 75:
                front.append((round(angle, 1), round(radius, 3)))
            if radius < 0.25 and abs(angle) >= 135:
                seen_behind = True
        behind += seen_behind
    assert not front, f"returns under 0.35 m from -75 to +75 deg: {front[:20]}"
    assert behind >= 10, f"only {behind} of 20 clouds have a return under 0.25 m behind"
    nearest = min(value for scan in probe.fresh_scans(5) for value in scan.ranges if math.isfinite(value))
    assert nearest >= 0.45, f"/scan still holds the robot's own frame: a return at {nearest:.3f} m"
    print(f"PASS test_self_hits_like_real_robot: none in front, behind in {behind} of 20 clouds, "
          f"nearest /scan return {nearest:.2f} m", flush=True)


def test_map_position_follows_a_drive(probe: Probe) -> None:
    command = Twist()
    command.linear.x = -0.2  # backwards: the cube is ahead
    probe.wait_until(lambda: probe.cmd.get_subscription_count() >= 1, 20, "a /cmd_vel subscriber")
    probe.spin_sim(7.5, command)
    probe.spin_sim(1.0, Twist())  # the sim holds the last command, so send the stop
    probe.spin_sim(3.0)
    true = probe.truth.translation
    assert true.x <= -1.3, f"the robot did not drive: true x {true.x:.2f} m"
    mapped = probe.tf.lookup_transform("map", "robot_base_link", Time()).transform.translation
    error = math.hypot(mapped.x - true.x, mapped.y - true.y)
    assert error <= 0.15, f"SLAM position is {error:.2f} m from the true one after a 1.5 m drive"
    print(f"PASS test_map_position_follows_a_drive: {error:.2f} m from the true position", flush=True)


def test_real_map_untouched(probe: Probe, started: float, real_before) -> None:
    # map_autosave first saves 30 s after launch, so look after 40 s.
    probe.wait_until(lambda: probe.sim_time >= 40 and time.time() - started >= 40, 90, "40 s")
    probe.wait_until(lambda: (mtime(SIM_MAP) or 0) >= started, 20, f"a map saved by this run at {SIM_MAP}")
    assert mtime(REAL_MAP) == real_before, f"{REAL_MAP} changed: {real_before} -> {mtime(REAL_MAP)}"
    state = "still absent" if real_before is None else "modification time unchanged"
    print(f"PASS test_real_map_untouched: {SIM_MAP} saved, {REAL_MAP} {state}", flush=True)


def main() -> None:
    global LOG
    parser = argparse.ArgumentParser()
    parser.add_argument("--odom-source", choices=["wheel", "fastlivo"], default="wheel")
    fastlivo = parser.parse_args().odom_source == "fastlivo"
    if sys.flags.optimize:
        raise RuntimeError("REFUSED: Python optimization disables test assertions")
    if shutil.which("ign") is None:
        print("SKIP: ign (Gazebo Fortress) is not on PATH")
        sys.exit(3)
    if os.environ.get("ROS_DOMAIN_ID") != "131" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs ROS_DOMAIN_ID=131 ROS_LOCALHOST_ONLY=1")
    real_before = mtime(REAL_MAP)
    rclpy.init()
    probe = Probe(cloud_topic=not fastlivo)
    process = None
    standin, logs = None, []
    if fastlivo:
        from test_robot_sim_fastlivo import start_standin  # imported here: it needs numpy and the Livox messages
        LOG = REPO / "log/robot_sim_slam_fastlivo.log"
    LOG.parent.mkdir(exist_ok=True)
    try:
        with LOG.open("w") as log:
            started = time.time()
            arguments = ["slam:=true"] + (["odom_source:=fastlivo"] if fastlivo else [])
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py"] + arguments,
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            probe.wait_until(lambda: probe.sim_time is not None, 60, f"/clock (launch log: {LOG})")
            if fastlivo:
                # The stand-in plays FAST-LIVO2. The launch starts the real bridge, so none is started here.
                standin = start_standin("none", "robot_sim_slam_fastlivo_standin.log", logs)
                test_scan_sees_box_ahead(probe)
                test_slam_publishes_map_and_tf(probe)
                test_map_position_follows_a_drive(probe)
                test_real_map_untouched(probe, started, real_before)
            else:
                test_cloud_frame_and_rate(probe)
                test_scan_sees_box_ahead(probe)
                test_slam_publishes_map_and_tf(probe)
                test_map_position_follows_a_drive(probe)
                test_self_hits_like_real_robot(probe)
                test_real_map_untouched(probe, started, real_before)
    finally:
        if standin is not None:
            stop_process(standin)
        for log in logs:
            log.close()
        if process is not None:
            stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
