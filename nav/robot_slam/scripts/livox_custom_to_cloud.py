#!/usr/bin/env python3
"""livox_ros_driver2/CustomMsg to sensor_msgs/PointCloud2, for nav's /scan path when FAST-LIVO2 owns the LiDAR format.

The Livox driver publishes one format per run. FAST-LIVO2 needs CustomMsg (per-point times), nav's pointcloud_to_laserscan needs
PointCloud2. With odom_source:=fastlivo the driver runs CustomMsg and this node replaces qos_relay: it subscribes /livox/lidar and
publishes /cloud_relay (best effort, x y z intensity float32, same header).

It reads the raw CDR bytes and decodes them itself. rclpy decodes one 19,968-point CustomMsg in 110.6 ms, longer than the 100 ms
LiDAR period; the numpy decode below takes 0.38 ms and equals rclpy on every field (T3.5e write-up, Phase 1).

CDR layout of CustomMsg after the 4-byte encapsulation header (offsets relative to what follows it): header stamp int32 sec,
uint32 nanosec, string frame_id (uint32 length including the NUL, bytes), then timebase uint64 aligned to 8, point_num uint32,
lidar_id uint8, rsvd[3], a uint32 element count, then 20-byte points (offset_time uint32, x y z float32, reflectivity, tag, line,
one pad byte; the last point has no pad).
"""
import math
import struct

POINT_STEP = 16
FIELDS = [("x", 0), ("y", 4), ("z", 8), ("intensity", 12)]  # all FLOAT32
_STRIDE = 20


def _header(data):
    """Parse up to the point array. Returns (msg dict without points, offset of the first point, point count, view)."""
    if len(data) < 4:
        raise ValueError("shorter than the CDR encapsulation header")
    d = memoryview(data)[4:]
    if len(d) < 12:
        raise ValueError("truncated header")
    sec, nsec, n = struct.unpack_from("<iII", d, 0)
    if n < 1 or 12 + n > len(d):
        raise ValueError("bad frame_id length %d" % n)
    frame_id = bytes(d[12:12 + n - 1]).decode()
    o = (12 + n + 7) & ~7
    if o + 8 + 8 + 4 > len(d):
        raise ValueError("truncated before the point array")
    timebase, = struct.unpack_from("<Q", d, o)
    o += 8
    point_num, lidar_id = struct.unpack_from("<IB", d, o)
    o += 8
    count, = struct.unpack_from("<I", d, o)
    o += 4
    if len(d) - o < max(count * _STRIDE - 1, 0):
        raise ValueError("truncated: %d points need %d bytes, %d left" % (count, count * _STRIDE - 1, len(d) - o))
    return {"sec": sec, "nanosec": nsec, "frame_id": frame_id, "timebase": timebase, "point_num": point_num, "lidar_id": lidar_id}, o, count, d


def decode_custom_msg(data):
    """Pure-stdlib reference decoder. Points are (offset_time, x, y, z, reflectivity, tag, line) tuples."""
    msg, o, count, d = _header(data)
    msg["points"] = [struct.unpack_from("<IfffBBB", d, o + i * _STRIDE) for i in range(count)]
    return msg


def cloud_bytes(points):
    """x y z intensity float32 per point, dropping any point with a non-finite coordinate."""
    out = bytearray()
    for _, x, y, z, refl, _, _ in points:
        if math.isfinite(x) and math.isfinite(y) and math.isfinite(z):
            out += struct.pack("<ffff", x, y, z, float(refl))
    return bytes(out)


def decode_custom_msg_numpy(data):
    """Fast decoder. msg["array"] is a structured array with fields t x y z refl tag line."""
    import numpy as np
    msg, o, count, d = _header(data)
    dtype = np.dtype({"names": ["t", "x", "y", "z", "refl", "tag", "line"],
                      "formats": ["<u4", "<f4", "<f4", "<f4", "u1", "u1", "u1"],
                      "offsets": [0, 4, 8, 12, 16, 17, 18], "itemsize": _STRIDE})
    if count == 0:
        msg["array"] = np.empty(0, dtype)
    else:
        buf = bytes(d[o:o + count * _STRIDE - 1]) + b"\0"  # the last point has no pad byte
        msg["array"] = np.frombuffer(buf, dtype, count=count)
    return msg


def cloud_bytes_numpy(array):
    import numpy as np
    out = np.empty((len(array), 4), "<f4")
    out[:, 0], out[:, 1], out[:, 2], out[:, 3] = array["x"], array["y"], array["z"], array["refl"]
    return out[np.isfinite(out[:, :3]).all(axis=1)].tobytes()


def deskew_rotation(xyz, t, gyro_t, gyro, tol=0.01):
    """Rotate every point into the sensor pose at scan start, from the gyro alone (T3.5h).

    xyz (N,3) in the sensor frame, t (N,) seconds since scan start (any order), gyro_t (M,) seconds on the same clock and
    gyro (M,3) rad/s in the same frame. Returns (N,3), or None when the gyro does not cover the scan (the caller then
    publishes the raw cloud). tol is how far the first or last sample may fall inside the scan, in seconds.
    Translation is ignored: at 0.3 m/s the base moves 3 cm per 0.1 s scan, under one 5 cm map cell.
    """
    import numpy as np
    xyz = np.asarray(xyz, float)
    if len(xyz) == 0:
        return xyz
    t, gyro_t, gyro = np.asarray(t, float), np.asarray(gyro_t, float), np.asarray(gyro, float)
    if len(gyro_t) < 2 or gyro_t[0] > tol or gyro_t[-1] < t.max() - tol:
        return None
    # ponytail: rotation vector = integral of the gyro, exact for a fixed axis and off by O(angle^2) otherwise (~1% at 0.1 rad); compose rotations if that ever shows
    steps = 0.5 * (gyro[1:] + gyro[:-1]) * np.diff(gyro_t)[:, None]
    cum = np.vstack([np.zeros((1, 3)), np.cumsum(steps, axis=0)])
    at = lambda s: np.stack([np.interp(s, gyro_t, cum[:, k]) for k in range(3)], -1)
    phi = at(t) - at(np.zeros(1))  # rotation since scan start, per point
    angle = np.linalg.norm(phi, axis=1, keepdims=True)
    axis = phi / np.where(angle > 1e-12, angle, 1.0)
    cos, sin = np.cos(angle), np.sin(angle)
    return xyz * cos + np.cross(axis, xyz) * sin + axis * (axis * xyz).sum(1, keepdims=True) * (1 - cos)


def relative_gyro(rows, sec, nanosec):
    """IMU rows (sec, nanosec, wx, wy, wz) to (seconds relative to the scan stamp, (M,3) rad/s).

    Whole seconds are subtracted before anything is turned into a float: epoch seconds as one float64 resolve only 2.4e-7 s."""
    import numpy as np
    r = np.array(list(rows), float).reshape(-1, 5)
    return (r[:, 0] - sec) + (r[:, 1] - nanosec) * 1e-9, r[:, 2:]


def deskew_array(array, gyro_t, gyro, tol=0.01):
    """decode_custom_msg_numpy's structured array with x y z deskewed (a copy), or None when the gyro does not cover the scan.

    The per-point time is the array's t field, nanoseconds since the scan stamp. gyro_t is seconds since that same stamp."""
    import numpy as np
    xyz = np.stack([array["x"], array["y"], array["z"]], 1).astype(float)
    out = deskew_rotation(xyz, array["t"] * 1e-9, gyro_t, gyro, tol)
    if out is None:
        return None
    result = array.copy()
    result["x"], result["y"], result["z"] = out[:, 0], out[:, 1], out[:, 2]
    return result


def main():
    """ROS node. Imports stay inside so the L0 tests need no ROS."""
    import rclpy
    from livox_ros_driver2.msg import CustomMsg
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2, PointField

    class Converter(Node):
        def __init__(self):
            super().__init__("livox_custom_to_cloud")
            self.declare_parameter("input_topic", "/livox/lidar")
            self.declare_parameter("output_topic", "/cloud_relay")
            try:
                import numpy  # noqa: F401
                self._fast = True
            except ImportError:
                self._fast = False
                self.get_logger().warning("numpy not found: using the slow decoder, which cannot keep up with 10 Hz")
            qos = lambda rel: QoSProfile(reliability=rel, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=10)
            self._pub = self.create_publisher(PointCloud2, self.get_parameter("output_topic").value, qos(ReliabilityPolicy.BEST_EFFORT))
            self.create_subscription(CustomMsg, self.get_parameter("input_topic").value, self._on_raw, qos(ReliabilityPolicy.RELIABLE), raw=True)
            self._count = 0
            self._fields = [PointField(name=n, offset=off, datatype=PointField.FLOAT32, count=1) for n, off in FIELDS]
            self.get_logger().info("CustomMsg %s -> PointCloud2 %s (%s decoder)" % (
                self.get_parameter("input_topic").value, self.get_parameter("output_topic").value, "numpy" if self._fast else "stdlib"))
            # T3.5h: gyro deskew of the cloud, off by default (sign confirmed on bags, gain under one map cell at up to 0.6 rad/s).
            self.declare_parameter("deskew", False)
            self.declare_parameter("imu_topic", "/livox/imu")
            self.declare_parameter("gyro_tolerance_s", 0.01)
            self.declare_parameter("imu_buffer_size", 400)
            self._deskew = bool(self.get_parameter("deskew").value)
            if self._deskew and not self._fast:
                self.get_logger().error("deskew needs numpy: publishing raw clouds")
                self._deskew = False
            self._deskewed = 0
            self._imu_frame, self._frame_warned = "", False
            if self._deskew:
                from collections import deque
                from sensor_msgs.msg import Imu
                self._imu = deque(maxlen=int(self.get_parameter("imu_buffer_size").value))
                self.create_subscription(Imu, self.get_parameter("imu_topic").value, self._on_imu, qos(ReliabilityPolicy.BEST_EFFORT))
                self.get_logger().info("deskew on: gyro from %s, a scan is published raw when the gyro does not cover it" % self.get_parameter("imu_topic").value)

        def _on_imu(self, msg):
            w = msg.angular_velocity
            self._imu.append((msg.header.stamp.sec, msg.header.stamp.nanosec, w.x, w.y, w.z))
            self._imu_frame = msg.header.frame_id

        def _deskewed_array(self, msg):
            """The scan's array deskewed from the buffered gyro, or the array as it is."""
            if not self._imu:  # nothing heard yet, normal for the first scan
                return msg["array"]
            if self._imu_frame != msg["frame_id"]:  # a gyro in another frame would rotate about the wrong axes
                if not self._frame_warned:
                    self._frame_warned = True
                    self.get_logger().error("IMU frame %r is not the LiDAR frame %r: not deskewing" % (self._imu_frame, msg["frame_id"]))
                return msg["array"]
            gyro_t, gyro = relative_gyro(self._imu, msg["sec"], msg["nanosec"])
            out = deskew_array(msg["array"], gyro_t, gyro, self.get_parameter("gyro_tolerance_s").value)
            if out is None:
                return msg["array"]
            self._deskewed += 1
            return out

        def _on_raw(self, data):
            try:
                if self._fast:
                    msg = decode_custom_msg_numpy(data)
                    payload = cloud_bytes_numpy(self._deskewed_array(msg) if self._deskew else msg["array"])
                else:
                    msg = decode_custom_msg(data)
                    payload = cloud_bytes(msg["points"])
            except ValueError as err:
                self.get_logger().error("dropping an undecodable CustomMsg: %s" % err)
                return
            out = PointCloud2()
            out.header.stamp.sec, out.header.stamp.nanosec, out.header.frame_id = msg["sec"], msg["nanosec"], msg["frame_id"]
            out.height, out.width = 1, len(payload) // POINT_STEP
            out.fields, out.is_bigendian, out.point_step = self._fields, False, POINT_STEP
            out.row_step, out.data, out.is_dense = len(payload), payload, True
            self._pub.publish(out)
            self._count += 1
            if self._count == 1:
                self.get_logger().info("first cloud: %d points, frame %s" % (out.width, out.header.frame_id))
            if self._deskew and self._count % 100 == 0:
                self.get_logger().info("deskewed %d of %d clouds so far (the rest went out raw)" % (self._deskewed, self._count))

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
