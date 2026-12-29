"""T3.10: does Nav2 finish a goal that is close and beside or behind the robot? Simulation only, domain 131 or 145.

NOT part of the default robot_sim.sh run: with dev's settings the "side" cases are expected to fail.
Marks and the reason for each number: docs/bench-runs/2026-12-28-t3.10-stands-still.txt.

    python3 bench/nodes/test_robot_sim_near_goal.py [record] [case ...] [Full.Parameter.name=NUMBER ...]

"record" (diagnosis): the values go into a copy of nav2_params.yaml that Nav2 loads at start instead of being set live,
MPPI publishes its sampled paths, and log/near_goal_*_rec.jsonl gets the planned path, both velocity topics, the spread
of the sampled path ends and the last estimated and true pose.
"file" (comparison): the same parameter file, but only the first 3 sampled-path messages are read (width_m in the DATA
line, the proof that the value is in use), so the test keeps up with the simulation.
A drive passes when Nav2 succeeds and nothing is touched. The true heading error is printed, not judged here.

A Name=NUMBER argument sets that controller_server parameter on the running controller (nothing on disk changes), then
reads it back and fails the case if it differs. A case may be repeated.
One fresh simulation per case, goal given relative to the spawn pose (map origin, heading 0).
Every drive also prints speed, hottest temperature, closest gap to a drawn thing, how much the turn command shakes,
the controller's CPU time and its missed-rate warnings.
"""
import json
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
    from nav_msgs.msg import Path as PlanMsg
    from visualization_msgs.msg import MarkerArray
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
# the stalls in homes: goal just behind, goal heading = the robot's (port's cases, docs section 21)
for _n, _b in (("behind105", 105), ("behind120r", -120), ("behind140", 140), ("behind160r", -160)):
    CASES[_n] = (0.25, _b, 0)
# the same with a wall close by (room.sdf with one wall moved in): face at goal offset + 0.364 m, the padded corner radius,
# so turning round at the goal just fits. case -> world
CASES["wall105"], CASES["wall160r"] = CASES["behind105"], CASES["behind160r"]
WALL_WORLDS = {"wall105": "near_goal/room_side", "wall160r": "near_goal/room_back"}
# where the robot stopped moving in five parking-test runs that never reached their start point (T12.2, docs sections
# 28 and 30): distance, bearing, and goal heading minus the robot's at that moment. Open floor here.
for _n, _c in (("stood01", (0.27, -98, 1)), ("stood04", (0.24, 115, -7)), ("stood08", (0.45, -93, 5)),
               ("stood10", (0.35, -95, 174)), ("stood11", (0.19, -71, 64))):
    CASES[_n] = _c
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


def params_file(changes: dict, label: str) -> Path:
    """dev's nav2_params.yaml with the changes and MPPI's path publishing on, written under log/."""
    data = yaml.safe_load((REPO / "nav/robot_slam/config/nav2_params.yaml").read_text())
    node = data["controller_server"]["ros__parameters"]
    for name, value in {**changes, "FollowPath.visualize": True}.items():
        *path, leaf = name.split(".")
        at = node
        for key in path:
            at = at[key]
        at[leaf] = value
    out = REPO / f"log/near_goal_params_{label}.yaml"
    out.write_text(yaml.safe_dump(data))
    return out


def check_loaded(probe: Probe, name: str, value: float) -> None:
    got = call(probe, GetParameters, "get_parameters", GetParameters.Request(names=[name])).values[0]
    assert got.type == ParameterType.PARAMETER_DOUBLE and got.double_value == value, f"{name} loaded as {got}"
    print(f"{name} = {got.double_value} (loaded at start)", flush=True)


def width(points: list) -> float:
    """Standard deviation of 2-D points across their longest axis: how far the sampled paths fan out."""
    if len(points) < 2:
        return 0.0
    mx, my = (sum(c) / len(points) for c in zip(*points))
    xx = sum((x - mx) ** 2 for x, _ in points) / len(points)
    yy = sum((y - my) ** 2 for _, y in points) / len(points)
    xy = sum((x - mx) * (y - my) for x, y in points) / len(points)
    return math.sqrt(max(0.0, (xx + yy) / 2 - math.hypot((xx - yy) / 2, xy)))


def sampled_ends(message) -> list:
    ends = {}
    for m in message.markers:
        if m.ns.startswith("Candidate"):
            ends[m.id // 19] = (m.pose.position.x, m.pose.position.y)  # 19 = 56 steps, every 3rd: last one wins
    return list(ends.values())


def record(probe: Probe, out) -> None:
    def write(topic, **data):
        out.write(json.dumps({"t": probe.sim_time, "topic": topic, **data}) + "\n")

    probe.node.create_subscription(PlanMsg, "/plan", lambda m: write(
        "plan", points=[(round(p.pose.position.x, 3), round(p.pose.position.y, 3)) for p in m.poses]), 10)
    for topic in ("/cmd_vel_nav", "/cmd_vel"):  # controller's wish, then what the base gets after the smoother
        probe.node.create_subscription(Twist, topic, lambda m, t=topic: write(t, v=m.linear.x, w=m.angular.z), 50)

    def sampled(message):
        ends = sampled_ends(message)
        write("sampled", n=len(ends), width_m=round(width(ends), 4))

    probe.node.create_subscription(MarkerArray, "/trajectories", sampled, 1)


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


def run(case: str, changes: dict, recording: bool = False, from_file: bool = False) -> bool:
    distance, bearing, goal_yaw = CASES[case]
    target = (distance * math.cos(math.radians(bearing)), distance * math.sin(math.radians(bearing)))
    world = case if case in GAP_WORLDS else WALL_WORLDS.get(case, "room")
    limit = GAP_LIMIT_S if case in GAP_WORLDS else LIMIT_S
    settings = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())
    half = settings["chassis"]["length_m"] / 2
    robot = (-half - settings["frame"]["rails"]["rear_overhang_m"], half, settings["chassis"]["width_m"] / 2)
    label = "_".join(f"{k.split('.')[-1]}{v}" for k, v in changes.items()) or "dev"
    drive.LOG = log_path = REPO / f"log/near_goal_{case}_{label}_{time.strftime('%H%M%S')}.log"
    hottest = temperature()
    log_path.parent.mkdir(exist_ok=True)
    rclpy.init()
    probe, process, out, extra = Probe(), None, None, []
    from_file, widths, watch = from_file or recording, [], None
    if recording:
        out = log_path.with_name(log_path.stem + "_rec.jsonl").open("w")
    if from_file:
        extra = [f"nav2_params_file:={params_file(changes, label)}"]
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py", f"world:={world}",
                                        "slam:=true", "nav2:=true", "arm:=true", *extra], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            log_path.with_name("sim.pgid").write_text(str(process.pid))  # for a run script's clean-up
            probe.wait_until(lambda: probe.sim_time is not None and probe.path, 60, "/clock and the true pose")
            probe.wait_until(probe.nav.server_is_ready, 90, "the navigate_to_pose server")
            for name, value in changes.items():
                (check_loaded if from_file else set_and_read_back)(probe, name, value)
            if recording:
                record(probe, out)
            elif from_file:
                watch = probe.node.create_subscription(
                    MarkerArray, "/trajectories", lambda m: widths.append(width(sampled_ends(m))), 1)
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
                nonlocal hottest, watch
                if watch is not None and len(widths) >= 3:
                    probe.node.destroy_subscription(watch)
                    watch = None
                hottest = max(hottest, temperature())
                return result.done() or probe.sim_time - started > limit

            probe.wait_until(done, 4 * limit + 120, "Nav2 to finish")
            sim_s, real_s = probe.sim_time - started, time.monotonic() - clock
            cpu = controller_cpu_s(process.pid) - cpu
            ok = result.done() and result.result().status == 4
            x, y, yaw = probe.path[-1]
            yaw_error = abs(math.remainder(yaw - math.radians(goal_yaw), 2 * math.pi))
            shapes = world_shapes(REPO / f"nav/robot_sim/worlds/{world}.sdf")
            gap, name = min((clearance(robot, pose, shape), n) for pose in probe.path[first:] for n, shape in shapes.items())
            ok = ok and gap > 0
            rms, flips = shaking(commands)
            probe.spin_sim(1.0)  # let the last true pose arrive
            x, y, yaw = probe.path[-1]
            yaw_error = abs(math.remainder(yaw - math.radians(goal_yaw), 2 * math.pi))
            status = result.result().status if result.done() else 0
            try:  # where Nav2 thinks the robot ended: the goal checker judges this, not the true pose
                est = probe.tf.lookup_transform("map", "robot_base_link", Time()).transform
                est_yaw = math.atan2(2 * est.rotation.w * est.rotation.z, 1 - 2 * est.rotation.z ** 2)
                est_off = math.degrees(abs(math.remainder(est_yaw - math.radians(goal_yaw), 2 * math.pi)))
            except Exception:  # no estimate: still report the drive
                est_off = float("nan")
            missed = log_path.read_text(errors="replace").count("Control loop missed")
            print(f"{'PASS' if ok else 'FAIL'} {case}: {probe.sim_time - started:.1f} s, true end ({x:.2f}, {y:.2f}), "
                  f"heading {math.degrees(yaw):+.0f} deg, {math.hypot(x - target[0], y - target[1]):.2f} m from the goal, "
                  f"{math.degrees(yaw_error):.0f} deg off the goal heading", flush=True)
            print(f"DATA {case} {label} ok={int(ok)} sim_s={sim_s:.1f} speed={sim_s / real_s:.2f} temp_c={hottest:.0f} "
                  f"gap_m={gap:.3f} gap_to={name} wz_change_rms={rms:.2f} wz_flips_per_s={flips:.2f} "
                  f"controller_cpu_per_sim_s={cpu / sim_s:.2f} missed={missed} status={status} "
                  f"true_yaw_off_deg={math.degrees(yaw_error):.1f} est_yaw_off_deg={est_off:.1f} "
                  f"width_m={sorted(widths[:3])[len(widths[:3]) // 2] if widths else float('nan'):.4f}", flush=True)
            if not result.done():
                handle.cancel_goal_async()
                probe.spin_sim(1.0)
            return ok
    finally:
        if process is not None:
            drive.stop_process(process)
        if out is not None:
            out.close()
        probe.node.destroy_node()
        rclpy.shutdown()


def main() -> None:
    if os.environ.get("ROS_DOMAIN_ID") not in DOMAINS or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs ROS_DOMAIN_ID 131 or 145 and ROS_LOCALHOST_ONLY=1")
    changes = {a.split("=")[0]: float(a.split("=")[1]) for a in sys.argv[1:] if "=" in a}
    recording = "record" in sys.argv[1:]
    cases = [a for a in sys.argv[1:] if "=" not in a and a not in ("record", "file")] or list(CASES)
    # a script's background job starts with SIGINT ignored: without this, `timeout` ends the test with KILL and the
    # simulation, which has its own process group, stays up
    for number in (signal.SIGINT, signal.SIGTERM):
        signal.signal(number, signal.default_int_handler)
    failed = []
    for case in cases:
        try:
            ok = run(case, changes, recording, "file" in sys.argv[1:])
        except AssertionError as error:  # a drive that never started: say so and go on, it is not a result
            print(f"BROKEN {case}: {error}", flush=True)
            ok = False
        if not ok:
            failed.append(case)
    print(f"failed: {failed}", flush=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
