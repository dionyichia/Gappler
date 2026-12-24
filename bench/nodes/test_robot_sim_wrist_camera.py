"""L4 (box only): the simulated wrist D435i, colour and depth (T0.25b). Domain 131, simulation only."""
from collections import deque
import sys

try:
    import numpy as np
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import Image
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_arm import REPO, ArmProbe, move_to, run  # exits 3 if the arm build is missing
import yaml

LOG = REPO / "log/robot_sim_wrist_camera.log"
CAMERA = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())["wrist_camera"]
FRAME = "camera_color_optical_frame"
LOOK_AT_BOX = [0, 0.5, 1.0, 0, 0.75, 0]  # both rays meet the 0.5 m box face 0.17 to 0.36 m up, with the arm at x 0.10
GRIPPER_REACH_MM = 300  # anything nearer than this at the start pose is the gripper
BOX_FACE_X_M = 1.25  # front face of test_box in worlds/room.sdf


class WristProbe(ArmProbe):
    def __init__(self):
        super().__init__()
        self.colour, self.depth = deque(maxlen=30), deque(maxlen=30)
        self.node.create_subscription(Image, "/camera/camera/color/image_raw", self.colour.append,
                                      qos_profile_sensor_data)
        self.node.create_subscription(Image, "/camera/camera/aligned_depth_to_color/image_raw", self.depth.append,
                                      qos_profile_sensor_data)


def fresh_depth(probe):
    """A depth image taken after now, as H x W millimetres."""
    probe.spin_sim(1.0)
    probe.depth.clear()
    probe.wait_until(lambda: len(probe.depth) >= 2, 30, "a fresh depth image")
    msg = probe.depth[-1]
    return np.frombuffer(bytes(msg.data), np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]


def test_streams(probe):
    probe.wait_until(lambda: len(probe.colour) >= 20 and len(probe.depth) >= 20, 90, "wrist images")
    for msgs, encoding in ((probe.colour, "rgb8"), (probe.depth, "16UC1")):
        for m in msgs:
            assert (m.width, m.height, m.encoding, m.header.frame_id) == (640, 480, encoding, FRAME), \
                (m.width, m.height, m.encoding, m.header.frame_id)
        stamps = [m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in msgs]
        rate = (len(stamps) - 1) / (stamps[-1] - stamps[0])
        assert 0.8 * CAMERA["rate_hz"] <= rate <= 1.2 * CAMERA["rate_hz"], f"{encoding} rate {rate:.2f} Hz"
    print("PASS test_streams", flush=True)


def test_nothing_in_view_is_zero(probe):
    depth = fresh_depth(probe)  # start pose: straight up, the room has no ceiling
    far = depth[depth > GRIPPER_REACH_MM]  # the camera does see its own gripper, like the real one
    assert not far.size, f"{far.size} pixels beyond the gripper, max {far.max()} mm"
    assert np.count_nonzero(depth) < 0.05 * depth.size, f"gripper covers {np.count_nonzero(depth)} pixels"
    print("PASS test_nothing_in_view_is_zero", flush=True)


def expected_depth_m(probe, u, v):
    """Depth of pixel (u, v) where its ray meets the box face. The robot stands at the world origin."""
    t = probe.tf.lookup_transform("robot_base_link", FRAME, Time()).transform
    q = t.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    origin = np.array([t.translation.x, t.translation.y, t.translation.z])
    ray = r @ [(u - CAMERA["cx"]) / CAMERA["fx"], (v - CAMERA["cy"]) / CAMERA["fy"], 1.0]
    depth = (BOX_FACE_X_M - origin[0]) / ray[0]  # ray has optical z = 1, so the scale factor is the depth
    hit = origin + depth * ray
    assert abs(hit[1]) < 0.25 and 0 < hit[2] < 0.5, f"pixel {(u, v)} ray misses the box face at {hit}"
    return depth, hit[2]


def test_depth_to_known_box(probe):
    move_to(probe, LOOK_AT_BOX)
    depth = fresh_depth(probe)
    v = round(CAMERA["cy"])
    for u in (round(CAMERA["cx"]), round(CAMERA["cx"]) - 80):
        (want, height), got = expected_depth_m(probe, u, v), depth[v, u] * 0.001
        assert abs(got - want) <= 0.015, f"pixel {(u, v)}: depth {got:.3f} m, expected {want:.3f} m"
        print(f"PASS test_depth_to_known_box {(u, v)}: {got:.3f} m, expected {want:.3f} m, "
              f"{height:.3f} m up the box", flush=True)


def test_view_follows_the_arm(probe):
    u, v = round(CAMERA["cx"]), round(CAMERA["cy"])
    before = int(fresh_depth(probe)[v, u])
    move_to(probe, [LOOK_AT_BOX[0] + 0.5] + LOOK_AT_BOX[1:])
    after = int(fresh_depth(probe)[v, u])
    assert abs(after - before) > 100, f"centre depth {before} mm then {after} mm"
    print(f"PASS test_view_follows_the_arm: {before} mm then {after} mm", flush=True)


if __name__ == "__main__":
    run(WristProbe, LOG, [test_streams, test_nothing_in_view_is_zero, test_depth_to_known_box,
                          test_view_follows_the_arm])
