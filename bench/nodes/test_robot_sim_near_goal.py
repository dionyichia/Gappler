"""T3.10: does Nav2 finish a goal that is close and beside or behind the robot? Simulation only, domain 131 or 145.

NOT part of the default robot_sim.sh run: with dev's settings the "side" cases are expected to fail.
Marks and the reason for each number: docs/bench-runs/2026-12-28-t3.10-stands-still.txt.

    python3 bench/nodes/test_robot_sim_near_goal.py [case ...] [Full.Parameter.name=NUMBER ...]

A Name=NUMBER argument sets that controller_server parameter on the running controller (nothing on disk changes), then
reads it back and fails the case if it differs. A case may be repeated.
One fresh simulation per case, goal given relative to the spawn pose (map origin, heading 0).
Every drive also prints speed, hottest temperature, closest gap to a drawn thing, how much the turn command shakes,
the controller's CPU time and its missed-rate warnings.
"""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

try:
    import rclpy
    from rclpy.time import Time
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters
    from nav2_msgs.action import NavigateToPose
    from geometry_msgs.msg import Twist
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

import yaml

import test_robot_sim_drive as drive
from test_robot_sim_nav2 import GOALS, Probe, REPO, send_goal

sys.path.insert(0, str(REPO / "bench"))
from sim_footprint import clearance, world_shapes  # noqa: E402

# case -> (distance m, bearing deg, goal heading deg). The last three watch what a change could spoil.
CASES = {"ahead": (0.30, 0, 0), "left": (0.25, 105, 0), "right": (0.25, -105, 0), "back_far": (1.00, 180, 0),
         "normal": (2.00, 30, 0), "turned": (2.00, -30, 90), "park": (0.60, 20, 30)}
# narrow gaps: the Nav2 test's own worlds and goals, goal heading 0
GAP_WORLDS = ("doorway", "pillars")
for _w in GAP_WORLDS:
    CASES[_w] = (math.hypot(*GOALS[_w]), math.degrees(math.atan2(GOALS[_w][1], GOALS[_w][0])), 0)
LIMIT_S = 60.0  # sim seconds
GAP_LIMIT_S = 120.0  # sim seconds, as test_robot_sim_nav2
DOMAINS = ("131", "145")  # 131 is the bench's; 145 while another program holds 131's DDS port lock


def call(probe: Probe, kind, name: str, request):
    client = probe.node.create_client(kind, f"/controller_server/{name}")
    probe.wait_until(client.service_is_ready, 60, f"controller_server {name}")
    future = client.call_async(request)
    probe.wait_until(future.done, 20, f"the {name} answer")
    return future.result()


def set_and_read_back(probe: Probe, name: str, value: float) -> None:
    request = SetParameters.Request(parameters=[Parameter(name=name, value=ParameterValue(
        type=ParameterType.PARAMETER_DOUBLE, double_value=value))])
    result = call(probe, SetParameters, "set_parameters", request).results[0]
    assert result.successful, result.reason
    got = call(probe, GetParameters, "get_parameters", GetParameters.Request(names=[name])).values[0]
    assert got.type == ParameterType.PARAMETER_DOUBLE and got.double_value == value, f"{name} reads back as {got}"
    print(f"{name} = {got.double_value} (read back)", flush=True)


def temperature() -> float:
    best = 0.0
    for hw in Path("/sys/class/hwmon").glob("hwmon*"):
        if (hw / "name").read_text().strip() in ("coretemp", "k10temp", "zenpower"):
            best = max([best] + [int(f.read_text()) / 1000 for f in hw.glob("temp*_input")])
    return best


def controller_cpu_s(group: int) -> float:
    """CPU seconds used so far by the controller_server of this launch (its process group)."""
    for stat in Path("/proc").glob("[0-9]*/stat"):
        try:
            pid = int(stat.parent.name)
            if os.getpgid(pid) == group and b"controller_server" in (stat.parent / "cmdline").read_bytes().split(b"\0")[0]:
                f = stat.read_text().rsplit(")", 1)[1].split()
                return (int(f[11]) + int(f[12])) / os.sysconf("SC_CLK_TCK")
        except (OSError, ProcessLookupError):
            pass
    return float("nan")


def shaking(commands: list) -> tuple:
    """(RMS change of the commanded turn rate per second, sign reversals per second) from (sim time, wz) samples."""
    if len(commands) < 3:
        return 0.0, 0.0
    span = commands[-1][0] - commands[0][0]
    steps = [(b[1] - a[1]) / 0.05 for a, b in zip(commands, commands[1:])]  # the smoother publishes at 20 Hz
    signs = [w > 0 for _, w in commands if abs(w) > 0.05]
    flips = sum(a != b for a, b in zip(signs, signs[1:]))
    return math.sqrt(sum(d * d for d in steps) / len(steps)), flips / span if span else 0.0


def run(case: str, changes: dict, yaw_tolerance: float) -> bool:
    distance, bearing, goal_yaw = CASES[case]
    target = (distance * math.cos(math.radians(bearing)), distance * math.sin(math.radians(bearing)))
    world = case if case in GAP_WORLDS else "room"
    limit = GAP_LIMIT_S if case in GAP_WORLDS else LIMIT_S
    settings = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())
    half = settings["chassis"]["length_m"] / 2
    robot = (-half - settings["frame"]["rails"]["rear_overhang_m"], half, settings["chassis"]["width_m"] / 2)
    label = "_".join(f"{k.split('.')[-1]}{v}" for k, v in changes.items()) or "dev"
    drive.LOG = log_path = REPO / f"log/near_goal_{case}_{label}_{time.strftime('%H%M%S')}.log"
    hottest = temperature()
    log_path.parent.mkdir(exist_ok=True)
    rclpy.init()
    probe, process = Probe(), None
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py", f"world:={world}",
                                        "slam:=true", "nav2:=true", "arm:=true"], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            probe.wait_until(lambda: probe.sim_time is not None and probe.path, 60, "/clock and the true pose")
            probe.wait_until(probe.nav.server_is_ready, 90, "the navigate_to_pose server")
            for name, value in changes.items():
                set_and_read_back(probe, name, value)
            commands, first = [], len(probe.path) - 1
            probe.node.create_subscription(Twist, "/cmd_vel", lambda m: commands.append((probe.sim_time, m.angular.z)), 50)
            cpu, clock = controller_cpu_s(process.pid), time.monotonic()
            if goal_yaw == 0:
                handle = send_goal(probe, target)
            else:
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = "map"
                goal.pose.pose.position.x, goal.pose.pose.position.y = target
                half = math.radians(goal_yaw) / 2
                goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(half), math.cos(half)
                probe.wait_until(lambda: probe.tf.can_transform("map", "robot_base_link", Time()), 30, "TF map -> robot_base_link")
                for _ in range(30):  # Nav2 rejects goals until it is ready, as in send_goal
                    sent = probe.nav.send_goal_async(goal)
                    probe.wait_until(sent.done, 30, "an answer to the goal")
                    handle = sent.result()
                    if handle.accepted:
                        break
                    probe.spin_sim(2.0)
                assert handle.accepted, "Nav2 rejected the goal 30 times"
            result, started = handle.get_result_async(), probe.sim_time

            def done():
                nonlocal hottest
                hottest = max(hottest, temperature())
                return result.done() or probe.sim_time - started > limit

            probe.wait_until(done, 4 * limit + 120, "Nav2 to finish")
            sim_s, real_s = probe.sim_time - started, time.monotonic() - clock
            cpu = controller_cpu_s(process.pid) - cpu
            ok = result.done() and result.result().status == 4
            x, y, yaw = probe.path[-1]
            yaw_error = abs(math.remainder(yaw - math.radians(goal_yaw), 2 * math.pi))
            ok = ok and yaw_error <= yaw_tolerance + 0.05  # 0.05 rad for the SLAM heading error (ASSUMED)
            shapes = world_shapes(REPO / f"nav/robot_sim/worlds/{world}.sdf")
            gap, name = min((clearance(robot, pose, shape), n) for pose in probe.path[first:] for n, shape in shapes.items())
            ok = ok and gap > 0
            rms, flips = shaking(commands)
            missed = log_path.read_text(errors="replace").count("Control loop missed")
            print(f"{'PASS' if ok else 'FAIL'} {case}: {probe.sim_time - started:.1f} s, true end ({x:.2f}, {y:.2f}), "
                  f"heading {math.degrees(yaw):+.0f} deg, {math.hypot(x - target[0], y - target[1]):.2f} m from the goal, "
                  f"{math.degrees(yaw_error):.0f} deg off the goal heading", flush=True)
            print(f"DATA {case} {label} ok={int(ok)} sim_s={sim_s:.1f} speed={sim_s / real_s:.2f} temp_c={hottest:.0f} "
                  f"gap_m={gap:.3f} gap_to={name} wz_change_rms={rms:.2f} wz_flips_per_s={flips:.2f} "
                  f"controller_cpu_per_sim_s={cpu / sim_s:.2f} missed={missed}", flush=True)
            if not result.done():
                handle.cancel_goal_async()
                probe.spin_sim(1.0)
            return ok
    finally:
        if process is not None:
            drive.stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    if os.environ.get("ROS_DOMAIN_ID") not in DOMAINS or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs ROS_DOMAIN_ID 131 or 145 and ROS_LOCALHOST_ONLY=1")
    changes = {a.split("=")[0]: float(a.split("=")[1]) for a in sys.argv[1:] if "=" in a}
    nav2 = yaml.safe_load((REPO / "nav/robot_slam/config/nav2_params.yaml").read_text())
    yaw_tolerance = nav2["controller_server"]["ros__parameters"]["general_goal_checker"]["yaw_goal_tolerance"]
    cases = [a for a in sys.argv[1:] if "=" not in a] or list(CASES)
    # a script's background job starts with SIGINT ignored: without this, `timeout` ends the test with KILL and the
    # simulation, which has its own process group, stays up
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, signal.default_int_handler)
    failed = []
    for case in cases:
        try:
            ok = run(case, changes, yaw_tolerance)
        except AssertionError as error:  # a drive that never started: say so and go on, it is not a result
            print(f"BROKEN {case}: {error}", flush=True)
            ok = False
        if not ok:
            failed.append(case)
    print(f"failed: {failed}", flush=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
