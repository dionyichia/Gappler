"""L4 (manual, box only): the simulated base colour camera (T0.25i). Domain 131, simulation only.

Launches world hdb5 (wheel odometry, no SLAM) and checks the image, CameraInfo and mount that FAST-LIVO2 reads.
"""
import math
import os
from pathlib import Path
import shutil
import statistics
import subprocess
import sys

try:
    import rclpy
    import yaml
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_drive import Probe, stop_process

REPO = Path(__file__).resolve().parents[2]
LOG = REPO / "log/robot_sim_camera.log"
SETTINGS = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())
CAMERA = SETTINGS["camera"]
FRAME = "camera_color_optical_frame"
OPTICAL_RPY = (-math.pi / 2, 0.0, -math.pi / 2)  # the standard ROS optical frame, as in the xacro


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


class CameraProbe(Probe):
    def __init__(self):
        super().__init__()
        self.images = []
        self.info = None
        self.node.create_subscription(Image, "/camera/camera/color/image_raw", self.images.append,
                                      qos_profile_sensor_data)
        self.node.create_subscription(CameraInfo, "/camera/camera/color/camera_info",
                                      lambda msg: setattr(self, "info", msg), qos_profile_sensor_data)


def test_image_stream(probe: CameraProbe) -> None:
    probe.wait_until(lambda: len(probe.images) >= 20, 90, "20 images on /camera/camera/color/image_raw")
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
    probe.wait_until(lambda: probe.info is not None, 20, "/camera/camera/color/camera_info")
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
    finally:
        if process is not None:
            stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
