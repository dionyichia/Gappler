"""L4: the simulated Mid-360 feeds our real SLAM mapping launch (T0.25a). Domain 131, simulation only.

Cloud on /livox/lidar, through qos_relay and pointcloud_to_laserscan to /scan, into slam_toolbox, which publishes /map and
map -> odom. The real lab map in ~/maps must not be written.
"""
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

try:
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan, PointCloud2
    from tf2_ros import Buffer, TransformListener
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_drive import stop_process

REPO = Path(__file__).resolve().parents[2]
REAL_MAP = Path("~/maps/current_map.yaml").expanduser()
SIM_MAP = Path("~/maps_sim/room/current_map.yaml").expanduser()
LOG = REPO / "log/robot_sim_slam.log"


def mtime(path: Path):
    return path.stat().st_mtime if path.exists() else None


class Probe:
    def __init__(self):
        self.node = rclpy.create_node("_robot_sim_slam_probe")
        self.launch = None  # the ros2 launch process, set by main(); fail fast if it dies
        self.sim_time = None
        self.cloud_stamps = []
        self.cloud_frames = set()
        self.scans = []
        self.map_at = None  # simulation time when the first /map arrived
        self.node.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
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
    scans = probe.fresh_scans(20)
    close = {}  # angle in degrees -> ranges under 0.35 m seen there
    front, behind = [], 0
    for scan in scans:
        seen_behind = False
        for index, value in enumerate(scan.ranges):
            if not (math.isfinite(value) and value < 0.35):
                continue
            angle = angle_of(scan, index)
            close.setdefault(round(angle, 1), []).append(value)
            if -75 <= angle <= 75:
                front.append((round(angle, 1), round(value, 3)))
            if value < 0.25 and abs(angle) >= 135:
                seen_behind = True
        behind += seen_behind
    print(f"ranges under 0.35 m over {len(scans)} scans (angle: min to max range, scans seen):", flush=True)
    for angle, values in sorted(close.items()):
        print(f"  {angle:7.1f} deg: {min(values):.3f} to {max(values):.3f} m, {len(values)}", flush=True)
    assert not front, f"returns under 0.35 m from -75 to +75 deg: {front[:20]}"
    assert behind >= len(scans) / 2, f"only {behind} of {len(scans)} scans have a return under 0.25 m behind"
    print(f"PASS test_self_hits_like_real_robot: none in front, behind in {behind} of {len(scans)} scans", flush=True)


def test_real_map_untouched(probe: Probe, started: float, real_before) -> None:
    # map_autosave first saves 30 s after launch, so look after 40 s.
    probe.wait_until(lambda: probe.sim_time >= 40 and time.time() - started >= 40, 90, "40 s")
    probe.wait_until(lambda: (mtime(SIM_MAP) or 0) >= started, 20, f"a map saved by this run at {SIM_MAP}")
    assert mtime(REAL_MAP) == real_before, f"{REAL_MAP} changed: {real_before} -> {mtime(REAL_MAP)}"
    state = "still absent" if real_before is None else "modification time unchanged"
    print(f"PASS test_real_map_untouched: {SIM_MAP} saved, {REAL_MAP} {state}", flush=True)


def main() -> None:
    if sys.flags.optimize:
        raise RuntimeError("REFUSED: Python optimization disables test assertions")
    if shutil.which("ign") is None:
        print("SKIP: ign (Gazebo Fortress) is not on PATH")
        sys.exit(3)
    if os.environ.get("ROS_DOMAIN_ID") != "131" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs ROS_DOMAIN_ID=131 ROS_LOCALHOST_ONLY=1")
    real_before = mtime(REAL_MAP)
    rclpy.init()
    probe = Probe()
    process = None
    LOG.parent.mkdir(exist_ok=True)
    try:
        with LOG.open("w") as log:
            started = time.time()
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py", "slam:=true"],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            probe.wait_until(lambda: probe.sim_time is not None, 60, f"/clock (launch log: {LOG})")
            test_cloud_frame_and_rate(probe)
            test_scan_sees_box_ahead(probe)
            test_slam_publishes_map_and_tf(probe)
            test_self_hits_like_real_robot(probe)
            test_real_map_untouched(probe, started, real_before)
    finally:
        if process is not None:
            stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
