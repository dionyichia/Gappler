"""L4, manual: the real FAST-LIVO2 tracks a simulated drive (T0.25g). Domain 131, simulation only.

Not part of the default bench run: the mapper runs in a Docker container that needs sudo, which Sherman starts by hand. This test
launches the sim in fastlivo mode (LiDAR + IMU only), prints the container command, waits for the container's /aft_mapped_to_init,
starts the real fastlivo_odom_bridge, drives a fixed route, and reports the bridge's pose against Gazebo's true pose. It never
starts, stops or touches the container. Run: ./bench/robot_sim.sh real-mapper
"""
import math
import os
import shutil
import subprocess
import sys
import time

try:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.time import Time
    from geometry_msgs.msg import Twist
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_drive import stop_process
from test_robot_sim_fastlivo import Probe, REPO, planar, relative, start_bridge

LOG = REPO / "log/robot_sim_real_mapper.log"
RESULT = REPO / "log/robot_sim_real_mapper_result.txt"
IMAGE = os.environ.get("T025G_MAPPER_IMAGE")
SLICE_S = 0.5  # sample the bridge against truth this often, in sim time

# Sanity bounds for "tracked", not a specification. The recorded numbers are the result.
RATE_HZ = (8.0, 12.0)
MAX_POSITION_ERROR_M = 0.30
MAX_HEADING_ERROR_DEG = 5.0
MIN_REAL_TIME_FACTOR = 0.9  # a warning only: the bridge pairs poses by arrival time

# (what, linear x, angular z, sim seconds): backward 1.5 m, +90 deg, -90 deg, forward 1 m. Clear of test_box 1.07 m ahead.
ROUTE = [("backward", -0.2, 0.0, 7.5), ("stop", 0.0, 0.0, 1.0), ("turn left", 0.0, 0.5, math.pi), ("stop", 0.0, 0.0, 1.0),
         ("turn right", 0.0, -0.5, math.pi), ("stop", 0.0, 0.0, 1.0), ("forward", 0.2, 0.0, 5.0), ("stop", 0.0, 0.0, 2.0)]


def container_command() -> str:
    return ("cd docs/sherman_docs/tools/fastlivo/live && T35_ROS_DOMAIN_ID=131 T35_USE_SIM_TIME=true "
            f"T35_REPLAY_IMAGE={IMAGE or '<image id>'} T35_MAPPER_CONFIG=t35c_stationary02_20261019_lio.yaml "
            "T35_CAMERA_CONFIG=t35c_stationary02_20261019_camera.yaml T35_PROBE_OUT=$HOME/t025g-mapper-out "
            "bash t35e_mapper_container.sh")


def sample(probe: Probe, start) -> tuple:
    """(position error m, heading error deg) of the bridge TF against the truth, both relative to the start pose."""
    truth = relative(start, planar(probe.truth.translation, probe.truth.rotation))
    tf = probe.tf.lookup_transform("odom", "robot_base_link", Time()).transform
    bridge = planar(tf.translation, tf.rotation)  # odom is robot_base_link at startup
    heading = math.degrees(math.atan2(math.sin(bridge[2] - truth[2]), math.cos(bridge[2] - truth[2])))
    return math.hypot(bridge[0] - truth[0], bridge[1] - truth[1]), heading, truth


def run_route(probe: Probe, start) -> dict:
    samples, truths = [], []
    sim_start, wall_start = probe.sim_time, time.monotonic()
    for _, linear, angular, seconds in ROUTE:
        command = Twist()
        command.linear.x, command.angular.z = linear, angular
        remaining = seconds
        while remaining > 1e-6:
            step = min(SLICE_S, remaining)
            probe.spin_sim(step, command)
            remaining -= step
            position, heading, truth = sample(probe, start)
            samples.append((position, heading))
            truths.append(truth)
            probe.lidar.clear()  # each CustomMsg is about 460 kB: do not keep them
            probe.imu.clear()
    sim_end, wall_end = probe.sim_time, time.monotonic()
    path = sum(math.dist(a[:2], b[:2]) for a, b in zip(truths, truths[1:]))
    turned = sum(abs(math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2]))) for a, b in zip(truths, truths[1:]))
    poses = [t for t in probe.aft_arrivals if sim_start <= t <= sim_end]
    return {"position": [p for p, _ in samples], "heading": [h for _, h in samples], "distance_m": path,
            "turned_deg": math.degrees(turned), "mapper_hz": len(poses) / (sim_end - sim_start),
            "real_time_factor": (sim_end - sim_start) / (wall_end - wall_start), "sim_s": sim_end - sim_start}


def main() -> None:
    if sys.flags.optimize:
        raise RuntimeError("REFUSED: Python optimization disables test assertions")
    if shutil.which("ign") is None:
        print("SKIP: ign (Gazebo Fortress) is not on PATH")
        sys.exit(3)
    if os.environ.get("ROS_DOMAIN_ID") != "131" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs ROS_DOMAIN_ID=131 ROS_LOCALHOST_ONLY=1")
    rclpy.init()
    probe = Probe()
    first_frames = []
    probe.node.create_subscription(Odometry, "/aft_mapped_to_init",
                                   lambda msg: first_frames or first_frames.append((msg.header.frame_id, msg.child_frame_id)), 100)
    process, bridge = None, None
    logs = []
    LOG.parent.mkdir(exist_ok=True)
    try:
        with LOG.open("w") as log:
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py", "odom_source:=fastlivo"],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            probe.wait_until(lambda: probe.sim_time is not None, 60, f"/clock (launch log: {LOG})")
            print("\n" + "=" * 78 + "\nSTART THE MAPPER CONTAINER NOW (by hand, in another terminal, from the repo root):\n\n"
                  + container_command() + "\n" + "=" * 78 + "\n", flush=True)
            probe.wait_until(lambda: first_frames, 300, "the first /aft_mapped_to_init from the container")
            assert first_frames[0] == ("camera_init", "aft_mapped"), f"mapper frames {first_frames[0]}"
            print(f"mapper is publishing: frames {first_frames[0]}", flush=True)

            bridge = start_bridge("robot_sim_real_mapper_bridge.log", logs, ("-p", "select_final_pose:=false"))  # one pose per scan
            probe.wait_until(lambda: probe.tf.can_transform("odom", "robot_base_link", Time()), 60, "TF odom -> robot_base_link from the bridge")
            probe.wait_until(lambda: probe.truth is not None, 10, "/sim/ground_truth/poses with child gappler")
            start = planar(probe.truth.translation, probe.truth.rotation)
            probe.wait_until(lambda: probe.cmd.get_subscription_count() >= 1, 20, "a /cmd_vel subscriber")
            probe.spin_sim(5.0)  # the mapper's IMU initialisation wants a still start
            result = run_route(probe, start)
            probe.spin_sim(1.0)  # let the bridge flush its log
            bridge_log = (REPO / "log/robot_sim_real_mapper_bridge.log").read_text()

            position, heading = result["position"], result["heading"]
            rms = math.sqrt(sum(e * e for e in position) / len(position))
            refused = "refusing" in bridge_log or "no mapper pose" in bridge_log
            lines = [f"image: {IMAGE or 'unknown'}", f"date: {time.strftime('%Y-%m-%d %H:%M')}",
                     f"route: {result['distance_m']:.2f} m driven, {result['turned_deg']:.0f} deg turned, {result['sim_s']:.1f} s of sim time",
                     f"position error: max {max(position):.3f} m, final {position[-1]:.3f} m, rms {rms:.3f} m",
                     f"heading error: max {max(abs(h) for h in heading):.2f} deg",
                     f"mapper rate: {result['mapper_hz']:.2f} Hz", f"real-time factor: {result['real_time_factor']:.2f}",
                     f"bridge refused or went stale: {'YES' if refused else 'no'}"]
            RESULT.write_text("\n".join(lines) + "\n")
            print("\n".join(lines), flush=True)
            print(f"written to {RESULT}", flush=True)
            if result["real_time_factor"] < MIN_REAL_TIME_FACTOR:
                print(f"WARNING: real-time factor {result['real_time_factor']:.2f} is under {MIN_REAL_TIME_FACTOR}: "
                      "the bridge pairs poses by arrival time, so read the numbers with care", flush=True)
            assert RATE_HZ[0] <= result["mapper_hz"] <= RATE_HZ[1], f"mapper rate {result['mapper_hz']:.2f} Hz, expected {RATE_HZ}"
            assert not refused, "the bridge refused a pose or went stale: read log/robot_sim_real_mapper_bridge.log"
            assert max(position) <= MAX_POSITION_ERROR_M, f"max position error {max(position):.3f} m over {MAX_POSITION_ERROR_M}"
            assert max(abs(h) for h in heading) <= MAX_HEADING_ERROR_DEG, f"max heading error over {MAX_HEADING_ERROR_DEG} deg"
            print("PASS test_robot_sim_real_mapper: tracked within the sanity bounds (the numbers above are the result)", flush=True)
    finally:
        if bridge is not None:
            stop_process(bridge)
        for log in logs:
            log.close()
        if process is not None:
            stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
