#!/usr/bin/env python3
"""Sim only (T0.25j): the gripper of the Gazebo arm, whose fingers are fixed.

Listens to the same gripper commands rm_driver gets on the robot. On "close" it fixes the box to the
wrist (Gazebo DetachableJoint) ONLY if the box's true pose is between the fingertips, else it logs a
miss. On "open" it releases. No grip force or slip is modelled: a pass here says the gripper was in
the right place, not that it would hold. Numbers: config/sim_config.yaml gripper_standin.

The DetachableJoint attaches by itself when the robot spawns, so this node sends "detach" for
detach_at_start_s after it first sees the robot.

Existing packages were checked first: the grasp plugins found (gazebo_grasp_plugin in gazebo-pkgs,
IFRA_LinkAttacher) are Gazebo Classic only, so this uses Fortress's own DetachableJoint.
"""
import itertools
import math

DETACH_AT_START_S = 3.0  # sim seconds. Long enough for the bridge to discover us, not a robot setting


def pad_overlap(centre, rotation, size, pad_tip_m, pad_length_m):
    """Metres of pad that lie beside the box, along the approach (grasp_frame -z). Cuts the pad's centre
    line against the box, so the box's size and tilt count. centre and rotation as for between()."""
    start, end = pad_tip_m - pad_length_m, pad_tip_m  # distance past grasp_frame
    for i in range(3):  # the box's own axes
        # the line's position along box axis i is offset + rate * distance, and must stay within size / 2
        offset = -rotation[0][i] * centre[0] - rotation[2][i] * centre[2]
        rate = -rotation[2][i]
        if abs(rate) < 1e-9:
            if abs(offset) > size[i] / 2:
                return 0.0
            continue
        low, high = sorted(((-size[i] / 2 - offset) / rate, (size[i] / 2 - offset) / rate))
        start, end = max(start, low), min(end, high)
    return max(0.0, end - start)


def reach_between_pads(centre, rotation, size, pad_tip_m, pad_length_m, pad_half_width_m):
    """Furthest the box goes along the closing axis (|y|) in the space the two pads sweep, 0 if it is not
    there. The rest of the box may be wider than the jaws: a tall box leaning a few degrees still fits."""
    def det(a, b, c):
        return (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0])
                + a[2] * (b[0] * c[1] - b[1] * c[0]))
    planes = [((1, 0, 0), pad_half_width_m), ((-1, 0, 0), pad_half_width_m),  # (n, d): n . p <= d
              ((0, 0, 1), pad_length_m - pad_tip_m), ((0, 0, -1), pad_tip_m)]
    for i in range(3):  # the box's faces
        axis = tuple(rotation[j][i] for j in range(3))
        along = sum(a * c for a, c in zip(axis, centre))
        planes += [(axis, size[i] / 2 + along), (tuple(-a for a in axis), size[i] / 2 - along)]
    reach = 0.0
    for three in itertools.combinations(planes, 3):  # every corner of the shared volume is where 3 faces meet
        rows, limits = [n for n, _ in three], [d for _, d in three]
        whole = det(*rows)
        if abs(whole) < 1e-9:
            continue
        point = [det(*[[limits[r] if c == column else rows[r][c] for c in range(3)] for r in range(3)]) / whole
                 for column in range(3)]
        if all(sum(a * b for a, b in zip(n, point)) <= d + 1e-9 for n, d in planes):
            reach = max(reach, abs(point[1]))
    return reach


def between(centre, rotation, size, *, open_width_m, close_margin_m, across_tol_m, pad_tip_m, pad_length_m,
            pad_half_width_m, min_pad_overlap_m):
    """Is the box between the open fingertips? centre and rotation (rows) are the box in grasp_frame,
    whose y is the closing axis, x runs across the pads and z runs back along the approach.
    Returns (yes, a sentence saying the numbers)."""
    reach = reach_between_pads(centre, rotation, size, pad_tip_m, pad_length_m, pad_half_width_m)
    overlap = pad_overlap(centre, rotation, size, pad_tip_m, pad_length_m)
    ok = (reach <= open_width_m / 2 + close_margin_m and abs(centre[0]) <= across_tol_m
          and overlap >= min_pad_overlap_m)
    return ok, (f"box centre in grasp_frame {[round(v, 3) for v in centre]} m, reaches {reach:.3f} m "
                f"from the middle of the jaws (open pads at {open_width_m / 2:.4f} m), "
                f"{overlap * 1000:.1f} of {pad_length_m * 1000:.0f} mm of pad beside it")


def rotate(q, v):
    """v rotated by quaternion q = (x, y, z, w)."""
    x, y, z, w = q
    tx, ty, tz = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + y * tz - z * ty, v[1] + w * ty + z * tx - x * tz, v[2] + w * tz + x * ty - y * tx)


def xyzw(q):
    return (q.x, q.y, q.z, q.w)


def box_in_frame(box, base, frame):
    """The box's centre and rotation rows in a frame. box and base are true world transforms,
    frame is base -> grasp_frame from TF. All geometry_msgs/Transform."""
    conj = lambda q: (-q[0], -q[1], -q[2], q[3])
    def into_frame(vector, point):
        v = (vector[0] - (base.translation.x if point else 0), vector[1] - (base.translation.y if point else 0),
             vector[2] - (base.translation.z if point else 0))
        v = rotate(conj(xyzw(base.rotation)), v)
        if point:
            v = (v[0] - frame.translation.x, v[1] - frame.translation.y, v[2] - frame.translation.z)
        return rotate(conj(xyzw(frame.rotation)), v)
    centre = into_frame((box.translation.x, box.translation.y, box.translation.z), True)
    columns = [into_frame(rotate(xyzw(box.rotation), axis), False) for axis in ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
    return centre, [list(row) for row in zip(*columns)]


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.time import Time
    from rm_ros_interfaces.msg import Gripperpick, Gripperset
    from std_msgs.msg import Empty
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException, TransformListener

    from gappler_common import config

    class GripperStandin(Node):
        def __init__(self):
            super().__init__("gripper_standin")
            p = {name: self.declare_parameter(name, value).value for name, value in (
                ("model", ""), ("size_m_box", [0.0]), ("open_width_m", 0.0), ("close_margin_m", 0.0),
                ("across_tol_m", 0.0), ("pad_tip_m", 0.0), ("pad_length_m", 0.0), ("pad_half_width_m", 0.0),
                ("min_pad_overlap_m", 0.0),
                ("release_position_min", 0))}
            self.p = p
            self.box = self.base = self.started = None
            topics = config()["topics"]
            self.attach = self.create_publisher(Empty, "/sim/gripper/attach", 10)
            self.detach = self.create_publisher(Empty, "/sim/gripper/detach", 10)
            self.create_subscription(TFMessage, "/sim/ground_truth/poses", self.on_truth, 10)
            self.create_subscription(Gripperpick, topics["rm_driver_set_gripper_pick_on_cmd"],
                                     lambda _: self.close(), 10)
            self.create_subscription(Gripperset, topics["rm_driver_set_gripper_position_cmd"], self.on_position, 10)
            self.tf = Buffer()
            self.listener = TransformListener(self.tf, self)
            self.timer = self.create_timer(0.25, self.detach_at_start)

        def on_truth(self, msg):
            for t in msg.transforms:
                if t.child_frame_id == self.p["model"]:
                    self.box = t.transform
                elif t.child_frame_id == "gappler":
                    self.base = t.transform

        def detach_at_start(self):
            if self.base is None:
                return
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.started is None:
                self.started = now
            if now - self.started > DETACH_AT_START_S:
                self.timer.cancel()
                self.get_logger().info("Gripper ready: released")
                return
            self.detach.publish(Empty())

        def on_position(self, msg):
            if msg.position >= self.p["release_position_min"]:
                self.detach.publish(Empty())
                self.get_logger().info("Gripper open: released")
            else:
                self.close()

        def close(self):
            if self.box is None or self.base is None:
                self.get_logger().warn("Gripper close MISS: no true pose yet")
                return
            try:
                frame = self.tf.lookup_transform("robot_base_link", "grasp_frame", Time()).transform
            except TransformException as error:
                self.get_logger().warn(f"Gripper close MISS: no TF to grasp_frame ({error})")
                return
            centre, rotation = box_in_frame(self.box, self.base, frame)
            ok, why = between(centre, rotation, list(self.p["size_m_box"]), **{
                key: self.p[key] for key in ("open_width_m", "close_margin_m", "across_tol_m", "pad_tip_m",
                                             "pad_length_m", "pad_half_width_m",
                                             "min_pad_overlap_m")})
            if ok:
                self.attach.publish(Empty())
                self.get_logger().info(f"Gripper close ATTACH: {why}")
            else:
                self.get_logger().warn(f"Gripper close MISS: {why}")

    rclpy.init()
    node = GripperStandin()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
