#!/usr/bin/env python3
"""Gazebo PointCloud2 to livox_ros_driver2/CustomMsg, so the sim feeds FAST-LIVO2 like the real Livox driver (T0.25g).

With odom_source:=fastlivo the real driver publishes CustomMsg on /livox/lidar. The bridge then puts Gazebo's cloud on
/sim/lidar_points and this node publishes /livox/lidar. In wheel mode this node does not run.

It builds the CDR bytes itself and publishes them. rclpy needs longer than the 100 ms scan period to build 23,040
CustomPoint objects (the reverse direction measured 110.6 ms for 19,968, see nav/robot_slam/scripts/livox_custom_to_cloud.py).
That file's docstring gives the layout: a 4-byte CDR header, then the message, 20 bytes per point except the last (19, no pad).

Per point: offset_time 0 and tag 0 (Gazebo has no motion distortion), line = ring % lines (FAST-LIVO2 keeps only the first
scan_line lines). A point with a non-finite x, y or z is a no-return and goes out as 0 0 0, reflectivity 0, as the real driver
does. Every point is kept, so point_num = width * height.
"""
import math
import struct

_HEADER = b"\x00\x01\x00\x00"  # CDR, little-endian
_POINT = struct.Struct("<IfffBBB")
_STRIDE = 20


def _reflectivity(intensity):
    if math.isnan(intensity):
        return 0
    return int(min(255, max(0, round(intensity)))) if math.isfinite(intensity) else (255 if intensity > 0 else 0)


def custom_points(xyzi_rows, width, lines):
    """(x, y, z, intensity) rows of an organized cloud to (offset_time, x, y, z, reflectivity, tag, line) tuples."""
    out = []
    for i, (x, y, z, intensity) in enumerate(xyzi_rows):
        line = (i // max(width, 1)) % lines
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
            out.append((0, x, y, z, _reflectivity(intensity), 0, line))
        else:
            out.append((0, 0.0, 0.0, 0.0, 0, 0, line))
    return out


def _message_head(sec, nanosec, frame_id, count):
    name = frame_id.encode() + b"\0"
    head = bytearray(struct.pack("<iII", sec, nanosec, len(name)) + name)
    head += b"\0" * (-len(head) % 8)  # timebase is a uint64, aligned to 8 after the header
    head += struct.pack("<QIB3x", sec * 1_000_000_000 + nanosec, count, 0)  # timebase, point_num, lidar_id, rsvd
    head += struct.pack("<I", count)  # element count of the point array
    return bytes(head)


def custom_msg_cdr(sec, nanosec, frame_id, points):
    """Pure-stdlib reference encoder. points are (offset_time, x, y, z, reflectivity, tag, line) tuples."""
    body = b"\0".join(_POINT.pack(*p) for p in points)  # 19-byte points, one pad byte between them, none after the last
    return _HEADER + _message_head(sec, nanosec, frame_id, len(points)) + body


def custom_msg_cdr_numpy(sec, nanosec, frame_id, xyzi, width, lines):
    """Fast encoder, byte-identical to custom_msg_cdr(custom_points(...)). xyzi is an (N, 4) float32 array."""
    import numpy as np
    n = len(xyzi)
    dtype = np.dtype({"names": ["t", "x", "y", "z", "refl", "tag", "line"],
                      "formats": ["<u4", "<f4", "<f4", "<f4", "u1", "u1", "u1"],
                      "offsets": [0, 4, 8, 12, 16, 17, 18], "itemsize": _STRIDE})
    points = np.zeros(n, dtype)
    finite = np.isfinite(xyzi[:, :3]).all(axis=1)
    for column, name in enumerate("xyz"):
        points[name] = np.where(finite, xyzi[:, column], 0.0)
    intensity = np.nan_to_num(xyzi[:, 3], nan=0.0, posinf=255.0, neginf=0.0)
    points["refl"] = np.where(finite, np.clip(np.rint(intensity), 0, 255), 0)
    points["line"] = (np.arange(n) // max(width, 1)) % lines
    body = points.tobytes()[:-1] if n else b""
    return _HEADER + _message_head(sec, nanosec, frame_id, n) + body


def main():
    """ROS node. Imports stay inside so the L0 tests need no ROS."""
    import numpy as np
    import rclpy
    from livox_ros_driver2.msg import CustomMsg
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, PointField

    class Converter(Node):
        def __init__(self):
            super().__init__("cloud_to_livox_custom")
            self.declare_parameter("lines", rclpy.Parameter.Type.INTEGER)  # no default: the launch passes sim_config.yaml's value
            self.declare_parameter("input_topic", "/sim/lidar_points")
            self.declare_parameter("output_topic", "/livox/lidar")
            self._lines = self.get_parameter("lines").value
            qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
            self._pub = self.create_publisher(CustomMsg, self.get_parameter("output_topic").value, qos)
            self.create_subscription(PointCloud2, self.get_parameter("input_topic").value, self._on_cloud,
                                     qos_profile_sensor_data)
            self._count = 0

        def _xyzi(self, msg):
            """(N, 4) float32 from the offsets the message states, not assumed ones."""
            offsets = {f.name: f.offset for f in msg.fields if f.datatype == PointField.FLOAT32}
            if not {"x", "y", "z"} <= set(offsets):
                raise ValueError("cloud has no float32 x y z fields")
            order = ">" if msg.is_bigendian else "<"
            names = [n for n in ("x", "y", "z", "intensity") if n in offsets]
            dtype = np.dtype({"names": names, "formats": [order + "f4"] * len(names),
                              "offsets": [offsets[n] for n in names], "itemsize": msg.point_step})
            count = msg.width * msg.height
            raw = np.frombuffer(msg.data, dtype, count=count)
            out = np.zeros((count, 4), np.float32)
            for column, name in enumerate(names):
                out[:, column] = raw[name]
            return out

        def _on_cloud(self, msg):
            try:
                xyzi = self._xyzi(msg)
            except ValueError as err:
                self.get_logger().error("dropping a cloud: %s" % err)
                return
            stamp = msg.header.stamp
            data = custom_msg_cdr_numpy(stamp.sec, stamp.nanosec, msg.header.frame_id, xyzi, msg.width, self._lines)
            self._pub.publish(data)  # bytes: rclpy publishes an already serialized message as is
            self._count += 1
            if self._count == 1:
                self.get_logger().info("first CustomMsg: %d points, frame %s" % (len(xyzi), msg.header.frame_id))

    rclpy.init()
    node = Converter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
