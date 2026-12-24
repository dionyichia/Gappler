#!/usr/bin/env python3
"""LiDAR self-filter (T3.12): drops returns that lie on the robot itself and keeps every other point, however close.

Every shape is a box, grown by margin_m on all sides. The frame boxes are fixed to robot_base_link and come from the simulation
model. Each arm link gets the box around its collision shape, carried by TF, so the arm is followed when it moves.
nav/robot_sim/launch/self_filter.launch.py works both out and starts this node. The raw input topic is never touched.

message:=cloud   PointCloud2 to PointCloud2, for the 2D scan
message:=custom  livox_ros_driver2/CustomMsg to CustomMsg, for FAST-LIVO2, kept points byte for byte (per-point times included)
"""
import math
import re
import struct
import xml.etree.ElementTree as ET

import numpy as np

from livox_custom_to_cloud import _STRIDE, _header, decode_custom_msg_numpy


def inside_boxes(xyz, boxes, margin):
    """True for each point inside any (x0, x1, y0, y1, z0, z1) box grown by margin. NaN and inf are never inside."""
    hit = np.zeros(len(xyz), bool)
    for x0, x1, y0, y1, z0, z1 in np.asarray(boxes, float).reshape(-1, 6):
        hit |= ((xyz[:, 0] >= x0 - margin) & (xyz[:, 0] <= x1 + margin) & (xyz[:, 1] >= y0 - margin)
                & (xyz[:, 1] <= y1 + margin) & (xyz[:, 2] >= z0 - margin) & (xyz[:, 2] <= z1 + margin))
    return hit


def on_robot(xyz, shapes, margin):
    """shapes: (4x4 transform from the cloud frame to the shape's frame, boxes in that frame) pairs."""
    finite = np.flatnonzero(np.isfinite(xyz).all(axis=1))
    points = np.asarray(xyz[finite], np.float32)
    hit = np.zeros(len(xyz), bool)
    for pose, boxes in shapes:
        pose = pose.astype(np.float32)
        hit[finite] |= inside_boxes(points @ pose[:3, :3].T + pose[:3, 3], boxes, margin)
    return hit


def keep_custom(data, keep):
    """CustomMsg CDR bytes with only the points where keep is True. Everything else stays as it was."""
    _, start, count, view = _header(data)
    if count == 0:
        return bytes(data)
    points = np.frombuffer(bytes(view[start:start + count * _STRIDE - 1]) + b"\0", np.uint8).reshape(count, _STRIDE)
    head = bytearray(data[:4]) + bytearray(view[:start])
    kept = points[keep]
    # point_num sits 12 bytes before the points (uint32, lidar_id, rsvd[3], element count).
    struct.pack_into("<I", head, len(head) - 12, len(kept))
    struct.pack_into("<I", head, len(head) - 4, len(kept))
    return bytes(head) + kept.tobytes()[:-1]  # the last point carries no pad byte


def _mesh_file(uri):
    if uri.startswith("package://"):
        from ament_index_python.packages import get_package_share_directory
        package, _, path = uri[len("package://"):].partition("/")
        return get_package_share_directory(package) + "/" + path
    return re.sub("^file://", "", uri)


def _stl_points(path):
    """Every vertex of a binary STL."""
    with open(path, "rb") as file:
        data = file.read()
    count = struct.unpack_from("<I", data, 80)[0] if len(data) >= 84 else 0
    if count == 0 or len(data) != 84 + 50 * count:
        raise ValueError(f"{path} is not a binary STL")
    triangles = np.frombuffer(data, np.dtype([("normal", "<f4", 3), ("v", "<f4", (3, 3)), ("attribute", "<u2")]), offset=84)
    return triangles["v"].reshape(-1, 3).astype(float)


def link_boxes(urdf):
    """{link name: (K, 6) boxes in that link's frame} for every link of a robot description with a collision shape."""
    result = {}
    for link in ET.fromstring(urdf).findall("link"):
        boxes = []
        for collision in link.findall("collision"):
            shape = collision.find("geometry")[0]
            if shape.tag == "mesh":
                points = _stl_points(_mesh_file(shape.get("filename"))) * [float(v) for v in shape.get("scale", "1 1 1").split()]
            elif shape.tag == "box":
                half = np.array([float(v) for v in shape.get("size").split()]) / 2
                points = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]) * half
            else:
                raise ValueError(f"link {link.get('name')}: the self-filter knows mesh and box shapes, not {shape.tag}")
            origin = collision.find("origin")
            origin = {} if origin is None else origin.attrib
            xyz, rpy = ([float(v) for v in origin.get(key, "0 0 0").split()] for key in ("xyz", "rpy"))
            (cr, sr), (cp, sp), (cy, sy) = [(math.cos(a), math.sin(a)) for a in rpy]
            turn = np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                             [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])
            points = points @ turn.T + xyz
            boxes.append(np.column_stack([points.min(0), points.max(0)]).ravel())
        if boxes:
            result[link.get("name")] = np.array(boxes)
    return result


def matrix(transform):
    """geometry_msgs Transform to a 4x4 matrix."""
    q, t = transform.rotation, transform.translation
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), t.x],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), t.y],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), t.z], [0, 0, 0, 1]])


def main():
    """ROS node. Imports stay inside so the L0 tests need no ROS."""
    from array import array
    import time

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from tf2_ros import Buffer, TransformException, TransformListener

    class SelfFilter(Node):
        def __init__(self):
            super().__init__("self_filter")
            get = lambda name, default: self.declare_parameter(name, default).value
            self._custom = {"cloud": False, "custom": True}[get("message", "cloud")]
            self._body_frame = get("body_frame", "robot_base_link")
            self._margin = get("margin_m", 0.025)
            self._report_s = get("report_period_s", 10.0)
            self._body = np.array(get("body_boxes", [0.0])).reshape(-1, 6)  # the launch must pass it: [0.0] does not fit
            description = get("arm_description", "")
            self._arm = link_boxes(description) if description else {}
            source, target = get("input_topic", "/cloud_relay"), get("output_topic", "/cloud_self_filtered")
            self._tf = Buffer()
            self._listener = TransformListener(self._tf, self)
            self._body_pose = None  # fixed mount, looked up once
            self._reset()
            qos = lambda rel: QoSProfile(depth=10, reliability=rel)
            if self._custom:
                from livox_ros_driver2.msg import CustomMsg
                self._pub = self.create_publisher(CustomMsg, target, qos(ReliabilityPolicy.RELIABLE))
                self.create_subscription(CustomMsg, source, self._on_custom, qos(ReliabilityPolicy.RELIABLE), raw=True)
            else:
                self._pub = self.create_publisher(PointCloud2, target, qos(ReliabilityPolicy.BEST_EFFORT))
                self.create_subscription(PointCloud2, source, self._on_cloud, qos(ReliabilityPolicy.BEST_EFFORT))
            self.create_timer(self._report_s, self._report)
            self.get_logger().info(f"{source} -> {target}: {len(self._body)} body boxes, {len(self._arm)} arm links, "
                                   f"margin {self._margin} m")

        def _reset(self):
            self._scans = self._points = self._removed = 0
            self._worst = 0.0

        def _report(self):
            if self._scans:
                self.get_logger().info(f"{self._scans} scans, {self._removed / self._scans:.0f} of {self._points / self._scans:.0f} "
                                       f"points on the robot per scan, slowest {self._worst * 1000:.1f} ms")
            self._reset()

        def _pose(self, link, cloud_frame):
            # Newest pose, not the pose at the scan's stamp: waiting for that one would hold the scan back. margin_m covers the gap.
            return matrix(self._tf.lookup_transform(link, cloud_frame, Time()).transform)

        def _hits(self, xyz, cloud_frame):
            """Mask of points on the robot, or None while the LiDAR mount is unknown."""
            if self._body_pose is None:
                try:
                    self._body_pose = self._pose(self._body_frame, cloud_frame)
                except TransformException as error:
                    self.get_logger().warning(f"no scan goes out until the LiDAR mount is known: {error}", throttle_duration_sec=5.0)
                    return None
            shapes, missing = [(self._body_pose, self._body)], []
            for link, boxes in self._arm.items():
                try:
                    shapes.append((self._pose(link, cloud_frame), boxes))
                except TransformException:
                    missing.append(link)
            if missing:  # keep its points: a false obstacle is safer than a hidden one
                self.get_logger().warning(f"no position for arm links {missing}: their points stay in", throttle_duration_sec=30.0)
            return on_robot(xyz, shapes, self._margin)

        def _count(self, start, hits):
            self._scans += 1
            self._points += len(hits)
            self._removed += int(hits.sum())
            self._worst = max(self._worst, time.perf_counter() - start)

        def _on_custom(self, data):
            start = time.perf_counter()
            try:
                msg = decode_custom_msg_numpy(data)
            except ValueError as error:
                self.get_logger().error(f"dropping an undecodable CustomMsg: {error}")
                return
            points = msg["array"]
            hits = self._hits(np.column_stack([points["x"], points["y"], points["z"]]), msg["frame_id"])
            if hits is not None:
                self._pub.publish(keep_custom(data, ~hits))
                self._count(start, hits)

        def _on_cloud(self, msg):
            start = time.perf_counter()
            offsets = {field.name: field.offset for field in msg.fields}
            points = np.frombuffer(msg.data, np.uint8).reshape(-1, msg.point_step)
            xyz = np.column_stack([points[:, offsets[k]:offsets[k] + 4].copy().view("<f4")[:, 0] for k in "xyz"])
            hits = self._hits(xyz, msg.header.frame_id)
            if hits is None:
                return
            kept = points[~hits]
            msg.data = array("B", kept.tobytes())
            msg.height, msg.width, msg.row_step = 1, len(kept), kept.size
            self._pub.publish(msg)
            self._count(start, hits)

    rclpy.init()
    node = SelfFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
