#!/usr/bin/env python3
"""Bench-only stand-in for FAST-LIVO2 in the simulation (T0.25g). Never started by a launch file under nav/.

It publishes what FAST-LIVO2 publishes, /aft_mapped_to_init (camera_init -> aft_mapped, the pose of the IMU body), from Gazebo's
true pose, so the real fastlivo_odom_bridge can be tested in the sim without the real mapper. It reads ground truth, which only
bench/ may do (bench/test_sim_ground_truth_guard.py).

The body pose is T_world_imu = T_world_base (truth) * T_base_imu, with T_base_imu from the TF tree (robot_base_link ->
livox_imu, placed from the Livox manual). It never uses the bridge's own offset, so a wrong offset in the bridge shows as an error.
The published pose is relative to the first one: P(t) = T_world_imu(t0)^-1 * T_world_imu(t), as the real mapper starts its world
at its first pose. Per scan, two poses go out with one stamp, the partial one then the final one, as in the mapper's visual mode.

Faults (profile): drift, lag, dropout, jump. Defined in fastlivo_standin.yaml. The pure functions are stdlib, tested at L0.
Run: python3 bench/nodes/fastlivo_standin.py --ros-args --params-file bench/nodes/fastlivo_standin.yaml -p use_sim_time:=true -p profile:=none
"""
import importlib.util
import math
from pathlib import Path
import struct

REPO = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location("fastlivo_odom_bridge", REPO / "nav/robot_slam/scripts/fastlivo_odom_bridge.py")
bridge = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(bridge)

TRUTH_CHILD = "gappler"  # child_frame_id of the true model pose in /sim/ground_truth/poses


def compose(a, b):
    """a * b for poses (position, quaternion x y z w)."""
    ra, rb = bridge.quat_to_mat(a[1]), bridge.quat_to_mat(b[1])
    moved = bridge._vec(ra, b[0])
    return (tuple(a[0][i] + moved[i] for i in range(3)), bridge.mat_to_quat(bridge._mul(ra, rb)))


def inverse(a):
    rt = bridge._transpose(bridge.quat_to_mat(a[1]))
    p = bridge._vec(rt, a[0])
    return (tuple(-c for c in p), bridge.mat_to_quat(rt))


def _shift_x(pose, dx):
    return ((pose[0][0] + dx, pose[0][1], pose[0][2]), pose[1])


def poses_for_scan(t, stamp, pose, faults, cfg):
    """The (stamp, pose) list for one scan. t: sim seconds since the first published pose. stamp: (sec, nanosec).

    No entries during a dropout, otherwise two: the partial pose, then the final pose."""
    if "dropout" in faults and cfg["fault_after_s"] <= t < cfg["fault_after_s"] + cfg["dropout_s"]:
        return []
    if "drift" in faults:  # ponytail: a sinusoid stands in for the measured wander, replace with a recorded error trace if needed
        pose = _shift_x(pose, cfg["drift_amplitude_m"] * math.sin(2 * math.pi * t / cfg["drift_period_s"]))
    if "jump" in faults and t >= cfg["fault_after_s"]:
        pose = _shift_x(pose, cfg["jump_m"])
    if "lag" in faults:
        stamp = bridge.shift_stamp(stamp[0], stamp[1], cfg["lag_s"])
    return [(stamp, _shift_x(pose, cfg["partial_offset_m"])), (stamp, pose)]


def main():
    """ROS node. Imports stay inside so the L0 tests need no ROS."""
    import rclpy
    from livox_ros_driver2.msg import CustomMsg
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformListener

    NUMBERS = ("partial_offset_m", "drift_amplitude_m", "drift_period_s", "lag_s", "fault_after_s", "dropout_s", "jump_m")
    PROFILES = ("none", "corrected", "uncorrected", "dropout", "jump")

    class Standin(Node):
        def __init__(self):
            super().__init__("fastlivo_standin")
            self.declare_parameter("profile", "none")
            for name in NUMBERS:
                self.declare_parameter(name, rclpy.Parameter.Type.DOUBLE)  # no default: the params file supplies them
            for name in PROFILES:
                self.declare_parameter("profile_" + name, rclpy.Parameter.Type.STRING)
            profile = self.get_parameter("profile").value
            if profile not in PROFILES:
                raise ValueError("profile must be one of %s, got %r" % (PROFILES, profile))
            self._faults = [f for f in self.get_parameter("profile_" + profile).value.split(",") if f]
            self._cfg = {name: self.get_parameter(name).value for name in NUMBERS}
            self._truth = None
            self._base_imu = None
            self._first_imu = None
            self._t0 = None
            self._tf = Buffer()
            self._listener = TransformListener(self._tf, self)
            self._pub = self.create_publisher(Odometry, "/aft_mapped_to_init", 10)
            self.create_subscription(TFMessage, "/sim/ground_truth/poses", self._on_truth, 10)
            self.create_subscription(CustomMsg, "/livox/lidar", self._on_scan, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE), raw=True)
            self._timer = self.create_timer(0.5, self._find_imu)
            self.get_logger().info("stand-in profile %s, faults %s" % (profile, self._faults or "none"))

        def _find_imu(self):
            if not self._tf.can_transform("robot_base_link", "livox_imu", Time()):
                return
            t = self._tf.lookup_transform("robot_base_link", "livox_imu", Time()).transform
            self._base_imu = ((t.translation.x, t.translation.y, t.translation.z), (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w))
            self.get_logger().info("livox_imu in robot_base_link: %s" % (self._base_imu[0],))
            self._timer.cancel()

        def _on_truth(self, msg):
            for t in msg.transforms:
                if t.child_frame_id == TRUTH_CHILD:
                    self._truth = ((t.transform.translation.x, t.transform.translation.y, t.transform.translation.z),
                                   (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w))
                    return

        def _on_scan(self, data):
            if self._truth is None or self._base_imu is None:
                return
            sec, nanosec = struct.unpack_from("<iI", data, 4)  # the message stamp, read from the raw CDR bytes after the 4-byte encapsulation header
            imu = compose(self._truth, self._base_imu)  # ponytail: latest truth sample, not interpolated; error up to one ground-truth period, interpolate if a test needs better
            if self._first_imu is None:
                self._first_imu, self._t0 = imu, sec + nanosec * 1e-9
            pose = compose(inverse(self._first_imu), imu)
            for stamp, (position, quat) in poses_for_scan(sec + nanosec * 1e-9 - self._t0, (sec, nanosec), pose, self._faults, self._cfg):
                o = Odometry()
                o.header.stamp.sec, o.header.stamp.nanosec = stamp
                o.header.frame_id, o.child_frame_id = bridge.MAPPER_FRAME, bridge.MAPPER_CHILD
                o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = position
                o.pose.pose.orientation.x, o.pose.pose.orientation.y, o.pose.pose.orientation.z, o.pose.pose.orientation.w = quat
                self._pub.publish(o)

    rclpy.init()
    node = Standin()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
