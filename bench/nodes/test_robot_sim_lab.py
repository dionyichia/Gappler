"""L4: the 3D lab world loads and the simulated LiDAR sees it (T0.25c). Domain 131, simulation only.

Launches world:=lab (wheel mode, no SLAM) and checks three facts: the robot spawns where sim_config.yaml says and rests
level; the visual mesh is loaded (returns above 2 m: only the mesh reaches there, the collision boxes stop at 1.2 m); the
LiDAR returns land on the voxels of the point cloud the world was built from. The robot never drives.
--odom-source is accepted because robot_sim.sh passes it to every test, and ignored: the lab run is wheel mode only.
"""
import argparse
import importlib.util
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

try:
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_drive import Probe as DriveProbe, stop_process

REPO = Path(__file__).resolve().parents[2]
LOG = REPO / "log/robot_sim_lab.log"
SIM = REPO / "nav/robot_sim"
CLOUDS = 10          # clouds used by the two LiDAR checks
CEILING_Z_M = 2.0    # a return above this can only come from the visual mesh
MIN_CEILING_HITS = 200
RANGE_M = (0.4, 20.0)  # drops self-hits on the robot frame and the (0, 0, 0) no-returns
MIN_ON_CLOUD = 0.95


def load_module(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def rotation(q) -> list:
    """3x3 rotation matrix of a geometry_msgs quaternion."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]


def make_transform(transform):
    """Returns a function mapping a point through a geometry_msgs Transform."""
    R, t = rotation(transform.rotation), transform.translation
    origin = (t.x, t.y, t.z)
    return lambda p: tuple(R[i][0] * p[0] + R[i][1] * p[1] + R[i][2] * p[2] + origin[i] for i in range(3))


class Probe(DriveProbe):
    def __init__(self):
        super().__init__()
        self.clouds = []
        self.node.create_subscription(PointCloud2, "/livox/lidar", self._on_cloud, qos_profile_sensor_data)

    def _on_cloud(self, msg):
        self.clouds = self.clouds[-(CLOUDS - 1):] + [msg]


def test_lab_spawn_and_rest(probe: Probe, spawn: dict) -> None:
    probe.spin_sim(3.0)
    probe.wait_until(lambda: probe.truth is not None, 10, "/sim/ground_truth/poses with child gappler")
    p, q = probe.truth.translation, probe.truth.rotation
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
    numbers = (f"true x={p.x:.3f} y={p.y:.3f} z={p.z:.3f} m (want {spawn['x_m']}, {spawn['y_m']}), "
               f"roll={math.degrees(roll):.2f} pitch={math.degrees(pitch):.2f} deg")
    assert abs(p.x - spawn["x_m"]) <= 0.05 and abs(p.y - spawn["y_m"]) <= 0.05, numbers
    assert abs(p.z) <= 0.05 and abs(math.degrees(roll)) <= 2 and abs(math.degrees(pitch)) <= 2, numbers
    print(f"PASS test_lab_spawn_and_rest: {numbers}", flush=True)


def world_points(probe: Probe) -> list:
    """Every point of CLOUDS fresh clouds as (range from the LiDAR, world x, y, z)."""
    probe.clouds.clear()
    probe.wait_until(lambda: len(probe.clouds) >= CLOUDS, 60, f"{CLOUDS} /livox/lidar clouds")
    probe.wait_until(lambda: probe.truth is not None, 10, "/sim/ground_truth/poses with child gappler")
    # The robot stands still, so the latest truth pose serves for every cloud.
    to_world = make_transform(probe.truth)
    to_base = make_transform(probe.tf.lookup_transform("robot_base_link", "livox_frame", Time()).transform)
    return [(math.sqrt(p[0] ** 2 + p[1] ** 2 + p[2] ** 2), *to_world(to_base(p)))
            for cloud in probe.clouds[:CLOUDS]
            for p in point_cloud2.read_points(cloud, field_names=("x", "y", "z"), skip_nans=True)]


def test_lab_mesh_visible(points: list) -> None:
    hits = sum(1 for r, x, y, z in points if r >= RANGE_M[0] and z > CEILING_Z_M)
    assert hits >= MIN_CEILING_HITS, \
        f"only {hits} returns above {CEILING_Z_M} m in {CLOUDS} clouds, expected {MIN_CEILING_HITS}: the lab mesh did not load?"
    print(f"PASS test_lab_mesh_visible: {hits} returns above {CEILING_Z_M} m in {CLOUDS} clouds", flush=True)


def test_lab_returns_on_cloud(points: list, voxels: set, voxel_m: float, z_min: float, z_max: float) -> None:
    checked = on = 0
    for r, x, y, z in points:
        if not (RANGE_M[0] <= r <= RANGE_M[1] and z_min <= z <= z_max):
            continue
        i, j, k = (math.floor(c / voxel_m) for c in (x, y, z))
        checked += 1
        on += any((i + a, j + b, k + c) in voxels for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1))
    assert checked > 0, "no LiDAR return to check"
    share = on / checked
    assert share >= MIN_ON_CLOUD, f"{share:.3f} of {checked} returns are on the source cloud, expected {MIN_ON_CLOUD}"
    print(f"PASS test_lab_returns_on_cloud: {share:.3f} of {checked} returns within one voxel of the cloud", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--odom-source", choices=["wheel", "fastlivo"], default="wheel")
    parser.parse_args()  # accepted and ignored, see the module docstring
    if sys.flags.optimize:
        raise RuntimeError("REFUSED: Python optimization disables test assertions")
    if shutil.which("ign") is None:
        print("SKIP: ign (Gazebo Fortress) is not on PATH")
        sys.exit(3)
    if os.environ.get("ROS_DOMAIN_ID") != "131" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs ROS_DOMAIN_ID=131 ROS_LOCALHOST_ONLY=1")
    import yaml
    spawn = load_module("sim_paths", SIM / "launch/sim_paths.py").spawn_for(
        "lab", yaml.safe_load((SIM / "config/sim_config.yaml").read_text())["spawn"])
    world = load_module("cloud_to_world", SIM / "scripts/cloud_to_world.py")
    source = SIM / "maps_source/lab3d"
    voxels = world.load_voxels(source / "cloud_frame.json", source / "cloud_registered.pcd")
    rclpy.init()
    probe = Probe()
    process = None
    LOG.parent.mkdir(exist_ok=True)
    try:
        with LOG.open("w") as log:
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py", "world:=lab"],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            probe.wait_until(lambda: probe.sim_time is not None and probe.odom is not None, 60,
                             f"/clock and /odom (launch log: {LOG})")
            test_lab_spawn_and_rest(probe, spawn)
            points = world_points(probe)
            test_lab_mesh_visible(points)
            test_lab_returns_on_cloud(points, voxels, world.VOXEL_M, world.Z_MIN_M, world.Z_MAX_M)
    finally:
        if process is not None:
            stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
