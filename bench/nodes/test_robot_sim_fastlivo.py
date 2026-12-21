"""L4: the simulated robot in odom_source:=fastlivo mode (T0.25g). Domain 131, simulation only.

/livox/lidar must carry livox_ros_driver2/CustomMsg like the real driver, the IMU must still flow, and the Gazebo wheel TF
(odom -> robot_base_link) must be off, because fastlivo_odom_bridge owns that edge in this mode.
"""
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu
    from tf2_ros import Buffer, TransformListener
    import numpy as np
    import yaml
    from livox_ros_driver2.msg import CustomMsg
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_drive import Probe as DriveProbe, stop_process

REPO = Path(__file__).resolve().parents[2]
LOG = REPO / "log/robot_sim_fastlivo.log"
LIDAR = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())["lidar"]


def load_decoder():
    spec = importlib.util.spec_from_file_location("livox_custom_to_cloud", REPO / "nav/robot_slam/scripts/livox_custom_to_cloud.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.decode_custom_msg_numpy


decode = load_decoder()


class Probe:
    spin_sim = DriveProbe.spin_sim

    def __init__(self):
        self.node = rclpy.create_node("_robot_sim_fastlivo_probe")
        self.launch = None  # the ros2 launch process, set by main(); fail fast if it dies
        self.sim_time = None
        self.odom = None
        self.imu = []
        self.lidar = []  # (sim time, raw CDR bytes) of every /livox/lidar message
        self.node.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, "/odom", lambda msg: setattr(self, "odom", msg), 10)
        self.node.create_subscription(Imu, "/livox/imu", self.imu.append, qos_profile_sensor_data)
        self.node.create_subscription(CustomMsg, "/livox/lidar", self._on_lidar, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE), raw=True)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node)

    def _on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_lidar(self, data):
        self.lidar.append((self.sim_time, data))

    def wait_until(self, done, wall_limit: float, what: str) -> None:
        end = time.monotonic() + wall_limit
        while not done():
            assert time.monotonic() < end, f"timed out after {wall_limit:.0f} s waiting for {what}"
            assert self.launch is None or self.launch.poll() is None, \
                f"the launch exited (code {self.launch.returncode}) while waiting for {what}: read {LOG}"
            rclpy.spin_once(self.node, timeout_sec=0.01)


def test_custom_msg_rate_and_shape(probe: Probe) -> None:
    probe.wait_until(lambda: probe.lidar, 60, "/livox/lidar CustomMsg")
    probe.lidar.clear()
    probe.spin_sim(3.0)
    rate = len(probe.lidar) / 3.0
    assert 9 <= rate <= 11, f"/livox/lidar at {rate:.2f} Hz, expected 9 to 11"
    msg = decode(probe.lidar[-1][1])
    array = msg["array"]
    expect = LIDAR["horizontal_samples"] * LIDAR["vertical_samples"]
    assert msg["frame_id"] == "livox_frame", f"frame {msg['frame_id']!r}"
    assert msg["point_num"] == expect and len(array) == expect, f"point_num {msg['point_num']}, array {len(array)}, expected {expect}"
    assert not array["tag"].any() and not array["t"].any(), "tags or offset times are not all 0"
    assert set(np.unique(array["line"])) == {0, 1, 2, 3}, f"lines {set(np.unique(array['line']))}"
    assert np.isfinite(np.column_stack([array["x"], array["y"], array["z"]])).all(), "non-finite xyz"
    print(f"PASS test_custom_msg_rate_and_shape: {rate:.2f} Hz, {len(array)} points, frame {msg['frame_id']}, lines 0-3", flush=True)


def test_no_returns_are_zeros(probe: Probe) -> None:
    # room has no ceiling, so the upward rings hit nothing.
    array = decode(probe.lidar[-1][1])["array"]
    zero = (array["x"] == 0) & (array["y"] == 0) & (array["z"] == 0)
    assert zero.sum() >= 1, "no (0, 0, 0) no-return points in the cloud"
    assert not array["refl"][zero].any(), "a no-return point has reflectivity"
    print(f"PASS test_no_returns_are_zeros: {int(zero.sum())} of {len(array)} points are no-returns", flush=True)


def test_frame_seen_like_real_robot(probe: Probe) -> None:
    array = decode(probe.lidar[-1][1])["array"]
    valid = array[(array["x"] != 0) | (array["y"] != 0) | (array["z"] != 0)]
    radius = np.sqrt(valid["x"].astype(np.float64) ** 2 + valid["y"] ** 2 + valid["z"] ** 2)
    near = int((radius < 0.3).sum())
    assert near >= 1, "no return closer than 0.3 m: the robot's own frame must reach FAST-LIVO2 as on the real robot"
    assert radius.min() >= LIDAR["range_min_m"] - 1e-3, f"a return at {radius.min():.3f} m, below range_min_m {LIDAR['range_min_m']}"
    print(f"PASS test_frame_seen_like_real_robot: {near} returns under 0.3 m, nearest {radius.min():.3f} m", flush=True)


def test_wheel_tf_off(probe: Probe) -> None:
    probe.wait_until(lambda: probe.odom is not None, 20, "/odom")
    probe.spin_sim(3.0)
    assert not probe.tf.can_transform("odom", "robot_base_link", Time()), "odom -> robot_base_link exists in fastlivo mode"
    print("PASS test_wheel_tf_off: /odom arrives, no TF odom -> robot_base_link", flush=True)


def test_imu_still_flows(probe: Probe) -> None:
    probe.imu.clear()
    probe.spin_sim(2.0)
    rate = len(probe.imu) / 2.0
    assert 180 <= rate <= 220, f"/livox/imu at {rate:.1f} Hz, expected 180 to 220"
    print(f"PASS test_imu_still_flows: {rate:.1f} Hz", flush=True)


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
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py", "odom_source:=fastlivo"],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            probe.wait_until(lambda: probe.sim_time is not None, 60, f"/clock (launch log: {LOG})")
            test_custom_msg_rate_and_shape(probe)
            test_no_returns_are_zeros(probe)
            test_frame_seen_like_real_robot(probe)
            test_wheel_tf_off(probe)
            test_imu_still_flows(probe)
    finally:
        if process is not None:
            stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
