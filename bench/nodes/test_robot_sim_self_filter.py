"""L4 (box only): the LiDAR self-filter on a simulated drive with the arm and wrist camera (T3.12). Simulation only.

One drive in world room: arm to the driving pose, up to the test box until it is about 20 cm from the LiDAR, back, a turn, then the
arm moves in front of the LiDAR. The run asserts that the robot's own points are gone from /cloud_self_filtered, that the box still
shows in /scan, and that SLAM follows the drive.

--odom-source fastlivo checks the FAST-LIVO2 input instead: robot points gone from /livox/lidar_self_filtered, still in /livox/lidar.
The mapper itself does not run.

--measure prints the same numbers without judging them. Use it with the filter off (--no-filter) for a comparison.
"""
import argparse
import json
import math
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time

try:
    import numpy as np
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import OccupancyGrid
    from controller_manager_msgs.srv import ListControllers
    from livox_ros_driver2.msg import CustomMsg
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan, PointCloud2
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_arm import ArmProbe, move_to
from test_robot_sim_drive import stop_process
from test_robot_sim_fastlivo import decode

REPO = Path(__file__).resolve().parents[2]
LOG = REPO / "log/robot_sim_self_filter.log"
DRIVING_POSE = [math.radians(v) for v in (0, -78, 78, 0, 112, 90)]  # T1.18 pose F
REACH_POSE = [math.radians(v) for v in (0, 60, 80, 0, 0, 0)]  # gripper low in front, 40 deg above the LiDAR (it sees up to 52)
CLEAR_M = 0.9  # at the start nothing but the robot is nearer to the LiDAR than this (the test box is at 1.07 m)
BOX_FACE_X = 1.25  # front face of test_box in room.sdf
LIDAR_X = 0.18  # shared/global_config.yaml lidar_mount


def stamp(msg):
    return msg.header.stamp.sec, msg.header.stamp.nanosec


def ranges(cloud):
    """Distance of every return from the LiDAR. No-returns are inf and drop out."""
    offsets = {field.name: field.offset for field in cloud.fields}
    raw = np.frombuffer(cloud.data, np.uint8).reshape(-1, cloud.point_step)
    xyz = np.column_stack([raw[:, offsets[k]:offsets[k] + 4].copy().view("<f4")[:, 0] for k in "xyz"])
    distance = np.linalg.norm(xyz, axis=1)
    return distance[np.isfinite(distance) & (distance > 0)]


def custom_ranges(array):
    distance = np.linalg.norm(np.column_stack([array[k] for k in "xyz"]), axis=1)
    return distance[distance > 0]


class Probe(ArmProbe):
    def __init__(self, fastlivo=False):
        super().__init__()
        self.raw, self.filtered, self.scan, self.map, self.path = {}, {}, None, None, []
        self.watch = False  # keep clouds only while asked: they are large
        if fastlivo:
            for topic, store in (("/livox/lidar", self.raw), ("/livox/lidar_self_filtered", self.filtered)):
                self.node.create_subscription(CustomMsg, topic, lambda data, s=store: self.watch and self._keep(s, data), 10, raw=True)
            return
        for topic, store in (("/cloud_relay", self.raw), ("/cloud_self_filtered", self.filtered)):
            self.node.create_subscription(PointCloud2, topic, lambda m, s=store: self.watch and s.update({stamp(m): ranges(m)}),
                                          qos_profile_sensor_data)
        self.node.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data)
        self.node.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "map", m),
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def _keep(self, store, data):
        message = decode(data)
        store[message["sec"], message["nanosec"]] = custom_ranges(message["array"])

    def _on_truth(self, msg):
        super()._on_truth(msg)
        if self.truth is not None:
            self.path.append((self.truth.translation.x, self.truth.translation.y))

    def drive(self, seconds, x=0.0, turn=0.0):
        command = Twist()
        command.linear.x, command.angular.z = x, turn
        self.spin_sim(seconds, command)
        self.spin_sim(1.0, Twist())  # the sim holds the last command, so send the stop


def own_points(probe, action):
    """Points nearer than CLEAR_M per scan while action runs, before and after the filter, and far points lost to it."""
    probe.raw.clear()
    probe.filtered.clear()
    probe.watch = True
    action()
    probe.watch = False
    near = lambda clouds: [int((r < CLEAR_M).sum()) for r in clouds.values()]
    both = probe.raw.keys() & probe.filtered.keys()
    far_lost = [int((probe.raw[k] >= CLEAR_M).sum() - (probe.filtered[k] >= CLEAR_M).sum()) for k in both]
    before, after = near(probe.raw), near(probe.filtered)
    return {"scans": len(before), "before_mean": round(float(np.mean(before)), 1),
            "after_mean": round(float(np.mean(after)), 1) if after else None, "after_max": max(after, default=None),
            "far_lost_max": max(far_lost, default=None)}


def nearest_ahead(scan):
    """Nearest /scan return within 10 degrees of straight ahead."""
    values = [r for i, r in enumerate(scan.ranges)
              if math.isfinite(r) and abs(scan.angle_min + i * scan.angle_increment) <= math.radians(10)]
    return min(values, default=None)


def phantom_cells(grid, path):
    """Occupied map cells within 0.2 m of where the robot's centre has driven: nothing can really be there."""
    cells = np.array(grid.data, np.int8).reshape(grid.info.height, grid.info.width)
    rows, columns = np.nonzero(cells >= 65)
    size, origin = grid.info.resolution, grid.info.origin.position
    points = np.column_stack([origin.x + (columns + 0.5) * size, origin.y + (rows + 0.5) * size])
    track = np.unique(np.round(np.array(path), 2), axis=0)
    if not len(points):
        return 0
    return int((np.linalg.norm(points[:, None] - track[None], axis=2).min(axis=1) < 0.2).sum())


def run(probe, log_path):
    result = {}
    probe.wait_until(lambda: probe.scan is not None and probe.map is not None and probe.truth is not None, 120, "/scan, /map")
    move_to(probe, DRIVING_POSE)
    result["still_driving_pose"] = own_points(probe, lambda: probe.spin_sim(3.0))
    result["scan_nearest_m"] = round(min(r for r in probe.scan.ranges if math.isfinite(r)), 3)

    probe.drive(4.25, x=0.2)
    probe.spin_sim(1.0)
    result["box_true_m"] = round(BOX_FACE_X - LIDAR_X - probe.truth.translation.x, 3)
    ahead = nearest_ahead(probe.scan)
    result["box_in_scan_m"] = None if ahead is None else round(ahead, 3)

    probe.drive(7.5, x=-0.2)
    probe.drive(math.pi, turn=0.5)
    probe.drive(4.0, x=0.2)
    probe.spin_sim(6.0)  # let SLAM and the map catch up
    true, mapped = probe.truth, probe.tf.lookup_transform("map", "robot_base_link", Time()).transform
    yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    turn = yaw(mapped.rotation) - yaw(true.rotation)
    result["slam_error_m"] = round(math.hypot(mapped.translation.x - true.translation.x, mapped.translation.y - true.translation.y), 3)
    result["slam_error_deg"] = round(math.degrees(math.atan2(math.sin(turn), math.cos(turn))), 2)
    result["phantom_cells"] = phantom_cells(probe.map, probe.path)

    result["arm_moving"] = own_points(probe, lambda: move_to(probe, REACH_POSE))
    result["arm_reaching"] = own_points(probe, lambda: probe.spin_sim(3.0))
    reports = re.findall(r"(\d+) of (\d+) points on the robot per scan, slowest ([\d.]+) ms", log_path.read_text())
    result["filter_slowest_ms"] = max((float(r[2]) for r in reports[1:]), default=None)  # the first report covers startup
    return result


def wait_for_arm(probe):
    """MoveIt takes goals before the arm controller is active, and then fails them with error -4."""
    client = probe.node.create_client(ListControllers, "/controller_manager/list_controllers")
    assert client.wait_for_service(timeout_sec=60), "/controller_manager/list_controllers not available"
    active, end = False, time.monotonic() + 60
    while not active:
        assert time.monotonic() < end, "rm_group_controller not active after 60 s"
        reply = client.call_async(ListControllers.Request())  # a reply can get lost during startup, so ask again
        rclpy.spin_until_future_complete(probe.node, reply, timeout_sec=2)
        active = reply.done() and any(c.name == "rm_group_controller" and c.state == "active" for c in reply.result().controller)


def run_fastlivo(probe):
    probe.wait_until(lambda: probe.truth is not None, 120, "/sim/ground_truth/poses")
    result = {}
    for name, pose in (("still_driving_pose", DRIVING_POSE), ("arm_reaching", REACH_POSE)):
        move_to(probe, pose)
        result[name] = own_points(probe, lambda: probe.spin_sim(3.0))
    return result


def judge(result):
    for name in ("still_driving_pose", "arm_reaching"):
        found = result[name]
        assert found["before_mean"] >= 100, f"{name}: only {found['before_mean']} own points before the filter, nothing to test"
        assert found["after_mean"] is not None and found["far_lost_max"] is not None, f"{name}: no filtered scan arrived"
        assert found["after_max"] == 0, f"{name}: {found['after_max']} points of the robot are left"
        assert found["far_lost_max"] == 0, f"{name}: the filter took {found['far_lost_max']} points that are not the robot"
    arm = result["arm_reaching"]["before_mean"] - result["still_driving_pose"]["before_mean"]
    assert arm >= 50, f"the reaching arm adds only {arm:.0f} points to the raw cloud: the LiDAR does not see it, so nothing is tested"
    if "box_in_scan_m" not in result:
        return  # fastlivo mode has no drive
    assert result["box_in_scan_m"] is not None and abs(result["box_in_scan_m"] - result["box_true_m"]) <= 0.05, \
        f"box at {result['box_true_m']} m reads {result['box_in_scan_m']} in /scan"
    assert result["slam_error_m"] <= 0.15, f"SLAM is {result['slam_error_m']} m off"
    assert result["phantom_cells"] == 0, f"{result['phantom_cells']} occupied map cells where the robot drove"
    assert result["filter_slowest_ms"] is not None and result["filter_slowest_ms"] <= 50, \
        f"slowest scan {result['filter_slowest_ms']} ms, the LiDAR sends one every 100 ms"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--no-filter", action="store_true")
    parser.add_argument("--measure", action="store_true", help="print the numbers, judge nothing")
    parser.add_argument("--odom-source", choices=["wheel", "fastlivo"], default="wheel")
    options = parser.parse_args()
    fastlivo = options.odom_source == "fastlivo"
    if sys.flags.optimize:
        raise RuntimeError("REFUSED: Python optimization disables test assertions")
    if shutil.which("ign") is None:
        print("SKIP: ign (Gazebo Fortress) is not on PATH")
        sys.exit(3)
    if os.environ.get("ROS_DOMAIN_ID") in (None, "", "91") or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs a ROS_DOMAIN_ID other than 91 and ROS_LOCALHOST_ONLY=1")
    rclpy.init()
    probe, process = Probe(fastlivo), None
    LOG.parent.mkdir(exist_ok=True)
    try:
        with LOG.open("w") as log:
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py", "world:=room", "arm:=true",
                                        f"slam:={'false' if fastlivo else 'true'}", f"odom_source:={options.odom_source}",
                                        f"self_filter:={'false' if options.no_filter else 'true'}"],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            probe.wait_until(lambda: probe.sim_time is not None, 60, f"/clock (launch log: {LOG})")
            wait_for_arm(probe)
            result = run_fastlivo(probe) if fastlivo else run(probe, LOG)
        print(json.dumps(result), flush=True)
        if not options.measure:
            judge(result)
            print("PASS test_robot_sim_self_filter", flush=True)
    finally:
        if process is not None:
            stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
