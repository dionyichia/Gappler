"""L4 (manual, box only): the simulated base camera, colour and depth (T0.25i). Domain 131, simulation only.

Launches world hdb5 (wheel odometry, no SLAM) and checks the image, CameraInfo and mount that FAST-LIVO2 reads,
then the depth stream aligned to colour, including its agreement with the LiDAR cloud.
"""
from collections import deque
import math
import os
from pathlib import Path
import shutil
import statistics
import subprocess
import sys

try:
    import numpy as np
    import rclpy
    import yaml
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image, PointCloud2
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_drive import Probe, stop_process

REPO = Path(__file__).resolve().parents[2]
LOG = REPO / "log/robot_sim_camera.log"
SETTINGS = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())
CAMERA = SETTINGS["camera"]
FRAME = "base_d455_color_optical_frame"
OPTICAL_RPY = (-math.pi / 2, 0.0, -math.pi / 2)  # the standard ROS optical frame, as in the xacro
KEEP_IMAGES = 60  # 4 s at 15 Hz; colour and depth keep the same count so both cover the same period
STAMP_MATCH_SHARE = 0.8  # depth stamps with an exactly equal colour stamp; a few may still be dropped under load
Z_MIN_M, Z_MAX_M = 0.3, 15.0  # skip the robot's own frame, stay well inside the camera far clip
MIN_COMPARED = 200  # fewer LiDAR points than this says nothing
MEDIAN_MAX_M = 0.02  # ideal sensors: typical disagreement is pixel rounding and ray spacing
NEAR_M, NEAR_SHARE = 0.05, 0.8  # the camera sits 0.34 m above the LiDAR, so some points are hidden from it
LENS_M = 0.03  # tighter band, to tell the configured lens centre from a shifted one
SHIFT_X_PX, SHIFT_Y_PX = 5, 8.5  # the real D455 offsets, which Gazebo once reported for depth but did not draw


def rotation_matrix(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                              math.cos(yaw), math.sin(yaw))
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def quaternion_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def angle_between_deg(a, b):
    """Angle of the rotation a^T b, from its trace."""
    trace = sum(a[k][i] * b[k][i] for i in range(3) for k in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (trace - 1) / 2))))


def compare_depth(points, depth, fx, fy, cx, cy):
    """|point z - depth| for points (N x 3, optical frame) that land on a finite depth pixel (H x W)."""
    points = points[(points[:, 2] >= Z_MIN_M) & (points[:, 2] <= Z_MAX_M)]
    x, y, z = points.T
    u = np.rint(fx * x / z + cx).astype(int)
    v = np.rint(fy * y / z + cy).astype(int)
    inside = (u >= 0) & (u < depth.shape[1]) & (v >= 0) & (v < depth.shape[0])
    seen, z = depth[v[inside], u[inside]], z[inside]
    finite = np.isfinite(seen)
    return np.abs(z[finite] - seen[finite])


def share_within(difference, limit):
    return float(np.mean(difference <= limit)) if difference.size else 0.0


def cloud_points(cloud):
    """x, y, z of a PointCloud2 with float32 fields, as N x 3."""
    offsets = {f.name: f.offset for f in cloud.fields}
    layout = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                       "offsets": [offsets[n] for n in "xyz"], "itemsize": cloud.point_step})
    rows = np.frombuffer(bytes(cloud.data), np.uint8).reshape(cloud.height, cloud.row_step)
    points = np.frombuffer(rows[:, :cloud.width * cloud.point_step].tobytes(), layout)
    return np.stack([points[n] for n in "xyz"], axis=1).astype(float)


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


class CameraProbe(Probe):
    def __init__(self):
        super().__init__()
        self.images = deque(maxlen=KEEP_IMAGES)
        self.info = None
        self.depths = deque(maxlen=KEEP_IMAGES)
        self.depth_info = None
        self.cloud = None
        # images on the default reliable QoS: best effort dropped about half of them, which looked like a timing fault
        self.node.create_subscription(Image, "/base_camera/base_d455/color/image_raw", self.images.append, KEEP_IMAGES)
        self.node.create_subscription(CameraInfo, "/base_camera/base_d455/color/camera_info",
                                      lambda msg: setattr(self, "info", msg), qos_profile_sensor_data)
        self.node.create_subscription(Image, "/base_camera/base_d455/aligned_depth_to_color/image_raw", self.depths.append, KEEP_IMAGES)
        self.node.create_subscription(CameraInfo, "/base_camera/base_d455/aligned_depth_to_color/camera_info",
                                      lambda msg: setattr(self, "depth_info", msg), qos_profile_sensor_data)
        self.node.create_subscription(PointCloud2, "/livox/lidar",
                                      lambda msg: setattr(self, "cloud", msg), qos_profile_sensor_data)


def test_image_stream(probe: CameraProbe) -> None:
    probe.wait_until(lambda: len(probe.images) >= 20, 90, "20 images on /base_camera/base_d455/color/image_raw")
    msgs = list(probe.images)
    for msg in msgs:
        assert (msg.width, msg.height, msg.encoding) == (640, 480, "rgb8"), (msg.width, msg.height, msg.encoding)
        assert msg.header.frame_id == FRAME, f"frame_id {msg.header.frame_id!r}, expected {FRAME}"
    stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in msgs]
    rate = (len(stamps) - 1) / (stamps[-1] - stamps[0])  # over sim time, so a slow render does not fail it
    want = CAMERA["rate_hz"]
    assert 0.8 * want <= rate <= 1.2 * want, f"image rate {rate:.2f} Hz over sim time, expected {want} +- 20 %"
    print(f"PASS test_image_stream: {len(msgs)} images 640x480 rgb8, frame {FRAME}, {rate:.2f} Hz sim time", flush=True)


def test_camera_info(probe: CameraProbe) -> None:
    probe.wait_until(lambda: probe.info is not None, 20, "/base_camera/base_d455/color/camera_info")
    k = list(probe.info.k)
    want = [CAMERA["fx"], 0, CAMERA["cx"], 0, CAMERA["fy"], CAMERA["cy"], 0, 0, 1]
    assert all(abs(a - b) <= 0.5 for a, b in zip(k, want)), f"K {k} != {want}"
    assert all(d == 0 for d in probe.info.d), f"D {list(probe.info.d)} should be empty or zero"
    print(f"PASS test_camera_info: K fx={k[0]:.3f} fy={k[4]:.3f} cx={k[2]:.3f} cy={k[5]:.3f}, D {list(probe.info.d)}",
          flush=True)


def test_mount_tf(probe: CameraProbe) -> None:
    from gappler_common import config

    mount = config()["geometry"]["lidar_mount"]
    assert all(v == 0 for v in mount["rpy_rad"]), "the check assumes the LiDAR mount has no rotation"
    want_xyz = [a + b for a, b in zip(mount["xyz_m"], CAMERA["position_in_lidar_m"])]
    probe.wait_until(lambda: probe.tf.can_transform("robot_base_link", FRAME, Time()), 20,
                     f"TF robot_base_link -> {FRAME}")
    transform = probe.tf.lookup_transform("robot_base_link", FRAME, Time()).transform
    got = [transform.translation.x, transform.translation.y, transform.translation.z]
    assert all(abs(a - b) <= 0.001 for a, b in zip(got, want_xyz)), f"position {got} != {want_xyz}"
    angle = angle_between_deg(quaternion_matrix(transform.rotation), rotation_matrix(*OPTICAL_RPY))
    assert angle <= 0.5, f"rotation is {angle:.3f} deg off the optical rotation"
    print(f"PASS test_mount_tf: optical frame at {[round(v, 4) for v in got]}, rotation off by {angle:.3f} deg",
          flush=True)


def test_image_not_blank(probe: CameraProbe) -> None:
    data = probe.images[-1].data  # rgb8 bytes
    std = statistics.pstdev(data[::7])  # every 7th byte is plenty
    assert std > 10, f"pixel standard deviation {std:.1f}, the image looks blank"
    print(f"PASS test_image_not_blank: pixel std {std:.1f}", flush=True)


def gradient_coverage(rgb: bytes, width: int, height: int, cell: int = 32) -> float:
    """Share of cell x cell image squares holding at least 30 pixels with a luminance gradient of 4 or more."""
    grey = [(rgb[i] + 2 * rgb[i + 1] + rgb[i + 2]) // 4 for i in range(0, width * height * 3, 3)]
    hits = []
    for top in range(0, height - cell + 1, cell):
        for left in range(0, width - cell + 1, cell):
            strong = 0
            for y in range(top, min(top + cell, height - 1)):
                for i in range(y * width + left, y * width + min(left + cell, width - 1)):
                    strong += abs(grey[i + 1] - grey[i]) + abs(grey[i + width] - grey[i]) >= 4
            hits.append(strong >= 30)
    return sum(hits) / len(hits)


def test_image_has_gradients(probe: CameraProbe) -> None:
    msg = probe.images[-1]
    coverage = gradient_coverage(bytes(msg.data), msg.width, msg.height)
    # Spawn view of hdb5: 0.52 with plain colours (8d1ceb3), 0.80 textured.
    assert coverage >= 0.66, f"only {coverage:.2f} of the image cells have a gradient, need 0.66"
    print(f"PASS test_image_has_gradients: coverage {coverage:.2f} (need 0.66)", flush=True)


def test_depth_stream(probe: CameraProbe) -> None:
    probe.images.clear()  # earlier checks stop spinning for a while, which would leave a gap in the rate
    probe.depths.clear()
    probe.wait_until(lambda: len(probe.depths) >= 20 and len(probe.images) >= 20, 90,
                     "20 images each on the colour and aligned depth topics")
    msgs = list(probe.depths)
    for msg in msgs:
        assert (msg.width, msg.height, msg.encoding) == (640, 480, "32FC1"), (msg.width, msg.height, msg.encoding)
        assert msg.header.frame_id == FRAME, f"frame_id {msg.header.frame_id!r}, expected {FRAME}"
    stamps = [stamp_ns(m) for m in msgs]
    rate = (len(stamps) - 1) / ((stamps[-1] - stamps[0]) * 1e-9)
    want = CAMERA["rate_hz"]
    assert 0.8 * want <= rate <= 1.2 * want, f"depth rate {rate:.2f} Hz over sim time, expected {want} +- 20 %"
    colour = {stamp_ns(m) for m in probe.images}
    window = [s for s in stamps if min(colour) <= s <= max(colour)]
    assert window, "depth and colour stamps do not overlap in time"
    matched = sum(s in colour for s in window) / len(window)
    assert matched >= STAMP_MATCH_SHARE, f"only {matched:.2f} of {len(window)} depth stamps equal a colour stamp"
    print(f"PASS test_depth_stream: {len(msgs)} images 640x480 32FC1, frame {FRAME}, {rate:.2f} Hz sim time, "
          f"{matched:.2f} of {len(window)} stamps equal a colour stamp", flush=True)


def test_depth_info(probe: CameraProbe) -> None:
    probe.wait_until(lambda: probe.depth_info is not None, 20, "/base_camera/base_d455/aligned_depth_to_color/camera_info")
    k = list(probe.depth_info.k)
    want = [CAMERA["fx"], 0, CAMERA["cx"], 0, CAMERA["fy"], CAMERA["cy"], 0, 0, 1]
    assert all(abs(a - b) <= 0.5 for a, b in zip(k, want)), f"depth K {k} != {want}"
    assert all(d == 0 for d in probe.depth_info.d), f"depth D {list(probe.depth_info.d)} should be empty or zero"
    print(f"PASS test_depth_info: K fx={k[0]:.3f} fy={k[4]:.3f} cx={k[2]:.3f} cy={k[5]:.3f}", flush=True)


def test_depth_matches_lidar(probe: CameraProbe) -> None:
    """The robot stands still, so the latest cloud and depth image see the same scene."""
    probe.wait_until(lambda: probe.cloud is not None and len(probe.depths) > 0, 20, "/livox/lidar and depth")
    cloud, msg = probe.cloud, probe.depths[-1]
    source = cloud.header.frame_id
    probe.wait_until(lambda: probe.tf.can_transform(FRAME, source, Time()), 20, f"TF {source} -> {FRAME}")
    transform = probe.tf.lookup_transform(FRAME, source, Time()).transform
    t = transform.translation
    points = cloud_points(cloud)
    points = points[np.isfinite(points).all(axis=1)] @ np.array(quaternion_matrix(transform.rotation)).T + [t.x, t.y, t.z]
    depth = np.frombuffer(bytes(msg.data), "<f4").reshape(msg.height, msg.step // 4)[:, :msg.width]
    fx, fy, cx, cy = (CAMERA[n] for n in ("fx", "fy", "cx", "cy"))
    difference = compare_depth(points, depth, fx, fy, cx, cy)
    assert difference.size >= MIN_COMPARED, f"only {difference.size} LiDAR points compared, need {MIN_COMPARED}"
    median, near = float(np.median(difference)), share_within(difference, NEAR_M)
    lens = share_within(difference, LENS_M)
    shifted = max(share_within(compare_depth(points, depth, fx, fy, cx + dx, cy + dy), LENS_M)
                  for dx, dy in ((SHIFT_X_PX, 0), (-SHIFT_X_PX, 0), (0, SHIFT_Y_PX), (0, -SHIFT_Y_PX)))
    numbers = (f"{difference.size} points, median {median:.4f} m, {near:.3f} within {NEAR_M} m, "
               f"within {LENS_M} m: configured K {lens:.3f}, best shifted centre {shifted:.3f}")
    assert median <= MEDIAN_MAX_M and near >= NEAR_SHARE, f"depth disagrees with the LiDAR: {numbers}"
    assert lens > shifted, f"a shifted lens centre fits as well, does camera_info match the drawn depth? {numbers}"
    print(f"PASS test_depth_matches_lidar: {numbers}", flush=True)


def main() -> None:
    if sys.flags.optimize:
        raise RuntimeError("REFUSED: Python optimization disables test assertions")
    if shutil.which("ign") is None:
        print("SKIP: ign (Gazebo Fortress) is not on PATH")
        sys.exit(3)
    if os.environ.get("ROS_DOMAIN_ID") != "131" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs ROS_DOMAIN_ID=131 ROS_LOCALHOST_ONLY=1")
    rclpy.init()
    probe = CameraProbe()
    process = None
    LOG.parent.mkdir(exist_ok=True)
    try:
        with LOG.open("w") as log:
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py", "world:=hdb5"],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            probe.wait_until(lambda: probe.sim_time is not None, 60, f"/clock (launch log: {LOG})")
            test_image_stream(probe)
            test_camera_info(probe)
            test_mount_tf(probe)
            test_image_not_blank(probe)
            test_image_has_gradients(probe)
            test_depth_stream(probe)
            test_depth_info(probe)
            test_depth_matches_lidar(probe)
    finally:
        if process is not None:
            stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
