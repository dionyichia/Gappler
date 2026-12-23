"""L4: the simulated robot in odom_source:=fastlivo mode (T0.25g). Domain 131, simulation only.

/livox/lidar must carry livox_ros_driver2/CustomMsg like the real driver, the IMU must still flow, and the Gazebo wheel TF
(odom -> robot_base_link) must be off, because fastlivo_odom_bridge owns that edge in this mode.
"""
import importlib.util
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
    from nav_msgs.msg import Odometry
    from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu
    from tf2_msgs.msg import TFMessage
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
    _on_truth = DriveProbe._on_truth

    def __init__(self):
        self.node = rclpy.create_node("_robot_sim_fastlivo_probe")
        self.launch = None  # the ros2 launch process, set by main(); fail fast if it dies
        self.sim_time = None
        self.odom = None
        self.imu = []
        self.truth = None  # true pose of the gappler model (bench only)
        self.cmd = self.node.create_publisher(Twist, "/cmd_vel", 10)  # spin_sim publishes here
        self.node.create_subscription(TFMessage, "/sim/ground_truth/poses", self._on_truth, 10)
        self.tf_arrivals = []  # sim time of every odom -> robot_base_link transform on /tf
        self.aft_arrivals = []  # sim time of every /aft_mapped_to_init message (the stand-in's output)
        self.node.create_subscription(TFMessage, "/tf", self._on_tf, 100)
        self.node.create_subscription(Odometry, "/aft_mapped_to_init", lambda msg: self.aft_arrivals.append(self.sim_time), 100)
        self.lidar = []  # (sim time, raw CDR bytes) of every /livox/lidar message
        self.node.create_subscription(Clock, "/clock", self._on_clock, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, "/odom", lambda msg: setattr(self, "odom", msg), 10)
        self.node.create_subscription(Imu, "/livox/imu", self.imu.append, qos_profile_sensor_data)
        self.node.create_subscription(CustomMsg, "/livox/lidar", self._on_lidar, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE), raw=True)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node)

    def _on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_tf(self, msg):
        for t in msg.transforms:
            if t.header.frame_id == "odom" and t.child_frame_id == "robot_base_link":
                self.tf_arrivals.append(self.sim_time)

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


def planar(position, q):
    """x, y and yaw of a pose."""
    return position.x, position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def relative(start, now):
    """(x, y, yaw) of `now` in the frame of `start`, all (x, y, yaw) in one parent frame."""
    dx, dy = now[0] - start[0], now[1] - start[1]
    c, s = math.cos(start[2]), math.sin(start[2])
    return c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(now[2] - start[2]), math.cos(now[2] - start[2]))


def check_tracking(probe: Probe, start, what: str) -> None:
    truth = relative(start, planar(probe.truth.translation, probe.truth.rotation))
    tf = probe.tf.lookup_transform("odom", "robot_base_link", Time()).transform
    bridge = planar(tf.translation, tf.rotation)  # odom is robot_base_link at startup, so this is already relative
    position = math.hypot(bridge[0] - truth[0], bridge[1] - truth[1])
    heading = math.degrees(math.atan2(math.sin(bridge[2] - truth[2]), math.cos(bridge[2] - truth[2])))
    numbers = (f"{what}: truth moved {math.hypot(truth[0], truth[1]):.3f} m, turned {math.degrees(truth[2]):.1f} deg; "
               f"bridge TF error {position:.4f} m, {heading:.2f} deg")
    assert position <= 0.02 and abs(heading) <= 1.0, numbers
    print(f"PASS test_bridge_tracks_truth, {numbers}", flush=True)


def test_bridge_tracks_truth(probe: Probe) -> None:
    probe.wait_until(lambda: probe.tf.can_transform("odom", "robot_base_link", Time()), 30, "TF odom -> robot_base_link from the bridge")
    probe.wait_until(lambda: probe.truth is not None, 10, "/sim/ground_truth/poses with child gappler")
    start = planar(probe.truth.translation, probe.truth.rotation)
    probe.wait_until(lambda: probe.cmd.get_subscription_count() >= 1, 20, "a /cmd_vel subscriber")
    forward = Twist()
    forward.linear.x = 0.2
    probe.spin_sim(2.0, forward)
    probe.spin_sim(1.0, Twist())
    check_tracking(probe, start, "after the straight drive")
    turn = Twist()
    turn.angular.z = 0.5
    probe.spin_sim(math.pi, turn)  # about 90 deg
    probe.spin_sim(1.0, Twist())
    check_tracking(probe, start, "after the turn in place")


def restart_pair(probe: Probe, helpers: list, logs: list, profile: str) -> tuple:
    """Stop the running stand-in and bridge, then start a fresh pair with a fault profile. Returns the two log paths.

    A fresh pair is needed: the bridge stays refused after a jump, and the stand-in's time and origin restart with it."""
    for helper in helpers:
        stop_process(helper)
    probe.spin_sim(1.0)
    bridge_log, standin_log = f"robot_sim_fastlivo_bridge_{profile}.log", f"robot_sim_fastlivo_standin_{profile}.log"
    helpers.append(start_standin(profile, standin_log, logs))
    helpers.append(start_bridge(bridge_log, logs))
    probe.tf_arrivals.clear()
    probe.aft_arrivals.clear()
    return REPO / "log" / bridge_log, REPO / "log" / standin_log


def log_text(probe: Probe, path: Path) -> str:
    probe.spin_sim(1.0)  # let the bridge flush its log
    return path.read_text()


def test_bridge_quiet_on_dropout(probe: Probe, helpers: list, logs: list) -> None:
    bridge_log, _ = restart_pair(probe, helpers, logs, "dropout")
    probe.wait_until(lambda: probe.tf_arrivals, 30, "the first odom -> robot_base_link from the bridge")
    probe.spin_sim(10.0)
    end, arrivals = probe.sim_time, list(probe.tf_arrivals)
    longest = max(b - a for a, b in zip(arrivals, arrivals[1:]))
    assert longest >= 0.6, f"longest gap between odom -> robot_base_link transforms {longest:.2f} s, expected a gap of 0.6 s or more"
    assert end - arrivals[-1] <= 0.5, f"no odom -> robot_base_link for the last {end - arrivals[-1]:.2f} s: the bridge did not resume"
    text = log_text(probe, bridge_log)
    assert "no mapper pose for" in text and "mapper output is back" in text, f"bridge log lacks the warning and the resume line: {bridge_log}"
    print(f"PASS test_bridge_quiet_on_dropout: longest gap {longest:.2f} s, resumed, warning and resume logged", flush=True)


def test_bridge_refuses_jump(probe: Probe, helpers: list, logs: list) -> None:
    bridge_log, _ = restart_pair(probe, helpers, logs, "jump")
    probe.wait_until(lambda: probe.tf_arrivals, 30, "the first odom -> robot_base_link from the bridge")
    first = probe.tf_arrivals[0]
    probe.spin_sim(10.0)
    end, arrivals, aft = probe.sim_time, list(probe.tf_arrivals), list(probe.aft_arrivals)
    assert [a for a in arrivals if a - first <= 4.0], "no odom -> robot_base_link in the first 4 s"
    late = [a for a in arrivals if a >= end - 4.0]
    assert not late, f"{len(late)} odom -> robot_base_link transforms in the last 4 s: the bridge did not refuse the jump"
    standin_late = [a for a in aft if a >= end - 4.0]
    assert standin_late, "the stand-in published nothing in the last 4 s, so the silence does not show the bridge refusing"
    text = log_text(probe, bridge_log)
    assert "refusing mapper pose" in text, f"bridge log lacks the refusal: {bridge_log}"
    print(f"PASS test_bridge_refuses_jump: last transform {arrivals[-1] - first:.2f} s after the first, "
          f"stand-in still published {len(standin_late)} poses in the last 4 s, refusal logged", flush=True)


def start_helper(command: list, log_name: str, files: list):
    log = (REPO / "log" / log_name).open("w")
    files.append(log)
    return subprocess.Popen(command, cwd=REPO, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def start_standin(profile: str, log_name: str, files: list):
    """The bench stand-in for FAST-LIVO2, with a fault profile from fastlivo_standin.yaml."""
    return start_helper([sys.executable, str(REPO / "bench/nodes/fastlivo_standin.py"), "--ros-args",
                         "--params-file", str(REPO / "bench/nodes/fastlivo_standin.yaml"),
                         "-p", "use_sim_time:=true", "-p", f"profile:={profile}"], log_name, files)


def start_bridge(log_name: str, files: list, extra: tuple = ()):
    """The real fastlivo_odom_bridge, as the robot runs it. extra: more ros2 arguments, e.g. ("-p", "select_final_pose:=false")."""
    return start_helper(["ros2", "run", "robot_slam", "fastlivo_odom_bridge.py", "--ros-args",
                         "--params-file", str(REPO / "nav/robot_slam/config/fastlivo_bridge.yaml"),
                         "-p", "use_sim_time:=true", *extra], log_name, files)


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
    helpers, logs = [], []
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
            # The stand-in publishes what FAST-LIVO2 would, from the true pose; the real bridge turns it into odom -> robot_base_link.
            helpers.append(start_standin("none", "robot_sim_fastlivo_standin.log", logs))
            helpers.append(start_bridge("robot_sim_fastlivo_bridge.log", logs))
            test_bridge_tracks_truth(probe)
            test_bridge_quiet_on_dropout(probe, helpers, logs)
            test_bridge_refuses_jump(probe, helpers, logs)
    finally:
        for helper in helpers:
            stop_process(helper)
        for log in logs:
            log.close()
        if process is not None:
            stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
