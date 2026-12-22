"""L4: the simulated base comes up and drives from /cmd_vel (T0.25a). Domain 131, simulation only."""
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformListener
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

REPO = Path(__file__).resolve().parents[2]
LOG = REPO / "log/robot_sim_drive.log"
LINKS = {"robot_base_link", "lw_Link", "rw_link", "livox_frame", "frc_Link", "flc_Link", "brc_Link", "blc_Link",
         "cage_post_front_left", "cage_post_front_right", "cage_post_rear_left", "cage_post_rear_right",
         "middle_plate", "top_plate", "battery_box", "computer_box", "post_left", "post_right",
         "rail_bottom_left", "rail_bottom_right", "rail_top_left", "rail_top_right"}


def stop_process(process: subprocess.Popen) -> None:
    """Reap only this test's process group, including ros2 run children."""
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            continue
        # The launcher may exit before its child. Check the whole owned group.
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            break
    process.wait(timeout=3)

class Probe:
    def __init__(self):
        self.node = rclpy.create_node("_robot_sim_drive_probe")
        self.launch = None  # the ros2 launch process, set by main(); fail fast if it dies
        self.sim_time = None
        self.odom = None
        self.description = None
        self.truth = None  # true pose of the gappler model, from /sim/ground_truth/poses (bench only)
        self.node.create_subscription(TFMessage, "/sim/ground_truth/poses", self._on_truth, 10)
        self.node.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, "/odom", lambda msg: setattr(self, "odom", msg), 10)
        self.node.create_subscription(String, "/robot_description",
                                      lambda msg: setattr(self, "description", msg.data),
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.cmd = self.node.create_publisher(Twist, "/cmd_vel", 10)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node)

    def _on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_truth(self, msg):
        for transform in msg.transforms:
            if transform.child_frame_id == "gappler":
                self.truth = transform.transform
                return

    def wait_until(self, done, wall_limit: float, what: str) -> None:
        end = time.monotonic() + wall_limit
        while not done():
            assert time.monotonic() < end, f"timed out after {wall_limit:.0f} s waiting for {what}"
            assert self.launch is None or self.launch.poll() is None, \
                f"the launch exited (code {self.launch.returncode}) while waiting for {what}: read {LOG}"
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def spin_sim(self, seconds: float, command: Twist | None = None) -> None:
        """Spin for a stretch of simulation time, optionally holding a drive command."""
        start = self.sim_time
        next_publish = 0.0

        def done():
            nonlocal next_publish
            if command is not None and time.monotonic() >= next_publish:
                self.cmd.publish(command)
                next_publish = time.monotonic() + 0.05
            return self.sim_time - start >= seconds

        self.wait_until(done, 60, f"{seconds} s of simulation time")

def test_processed_urdf_has_expected_links(probe: Probe) -> None:
    from gappler_common import config

    probe.wait_until(lambda: probe.description is not None, 20, "/robot_description")
    robot = ET.fromstring(probe.description)
    links = {link.get("name") for link in robot.findall("link")}
    assert LINKS <= links, f"missing links: {sorted(LINKS - links)}"
    joint = next(j for j in robot.findall("joint") if j.find("child").get("link") == "livox_frame")
    got = [float(value) for value in joint.find("origin").get("xyz").split()]
    want = [float(value) for value in config()["geometry"]["lidar_mount"]["xyz_m"]]
    assert got == want, f"livox_frame origin {got} != geometry.lidar_mount.xyz_m {want}"
    print(f"PASS test_processed_urdf_has_expected_links: livox_frame at {got}", flush=True)


def test_robot_rests_level(probe: Probe) -> None:
    # The true model pose, not /odom: wheel odometry is 2D, so it cannot show a tilt or a sink.
    probe.spin_sim(5.0)
    probe.wait_until(lambda: probe.truth is not None, 10, "/sim/ground_truth/poses with child gappler")
    position, q = probe.truth.translation, probe.truth.rotation
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    # robot_base_link is on the floor by design, so the model origin should rest at z = 0.
    numbers = f"true z={position.z:.4f} m roll={roll:.4f} pitch={pitch:.4f} rad"
    assert abs(position.z) <= 0.01 and abs(roll) <= 0.02 and abs(pitch) <= 0.02, numbers
    print(f"PASS test_robot_rests_level: {numbers}", flush=True)


def test_cmd_vel_moves_odom(probe: Probe) -> None:
    probe.wait_until(lambda: probe.cmd.get_subscription_count() >= 1, 20, "a /cmd_vel subscriber")
    start_x = probe.odom.pose.pose.position.x
    forward = Twist()
    forward.linear.x = 0.2
    probe.spin_sim(2.0, forward)
    probe.spin_sim(1.0, Twist())  # stop, and let the base settle
    moved = probe.odom.pose.pose.position.x - start_x
    assert 0.3 <= moved <= 0.5, f"/odom x moved {moved:.3f} m, expected 0.3 to 0.5"
    probe.wait_until(lambda: probe.tf.can_transform("odom", "robot_base_link", Time()), 10,
                     "TF odom -> robot_base_link")
    print(f"PASS test_cmd_vel_moves_odom: x moved {moved:.3f} m, TF available", flush=True)


def main() -> None:
    if sys.flags.optimize:
        raise RuntimeError("REFUSED: Python optimization disables test assertions")
    if shutil.which("ign") is None:
        print("SKIP: ign (Gazebo Fortress) is not on PATH")
        sys.exit(3)
    if os.environ.get("ROS_DOMAIN_ID") != "131" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs ROS_DOMAIN_ID=131 ROS_LOCALHOST_ONLY=1")
    rclpy.init()
    probe = Probe()
    process = None
    LOG.parent.mkdir(exist_ok=True)
    try:
        with LOG.open("w") as log:
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py"],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            probe.wait_until(lambda: probe.sim_time is not None and probe.odom is not None, 60,
                             f"/clock and /odom (launch log: {LOG})")
            test_processed_urdf_has_expected_links(probe)
            test_robot_rests_level(probe)
            test_cmd_vel_moves_odom(probe)
    finally:
        if process is not None:
            stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()