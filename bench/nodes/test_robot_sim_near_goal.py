"""T3.10: does Nav2 finish a goal that is close and beside or behind the robot? Simulation only, domain 131 or 145.

NOT part of the default robot_sim.sh run: with dev's settings the "side" cases are expected to fail.
Marks and the reason for each number: docs/bench-runs/2026-12-28-t3.10-stands-still.txt.

    python3 bench/nodes/test_robot_sim_near_goal.py [case ...] [Full.Parameter.name=NUMBER ...]

A Name=NUMBER argument sets that controller_server parameter on the running controller (nothing on disk changes), then
reads it back and fails the case if it differs. A case may be repeated.
One fresh simulation per case, `room` world, goal given relative to the spawn pose (map origin, heading 0).
"""
import math
import os
import subprocess
import sys

try:
    import rclpy
    from rclpy.time import Time
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters
    from nav2_msgs.action import NavigateToPose
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

import yaml

import test_robot_sim_drive as drive
from test_robot_sim_nav2 import Probe, REPO, send_goal

# case -> (distance m, bearing deg, goal heading deg). The last three watch what a change could spoil.
CASES = {"ahead": (0.30, 0, 0), "left": (0.25, 105, 0), "right": (0.25, -105, 0), "back_far": (1.00, 180, 0),
         "normal": (2.00, 30, 0), "turned": (2.00, -30, 90), "park": (0.60, 20, 30)}
LIMIT_S = 60.0  # sim seconds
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


def run(case: str, changes: dict, yaw_tolerance: float) -> bool:
    distance, bearing, goal_yaw = CASES[case]
    target = (distance * math.cos(math.radians(bearing)), distance * math.sin(math.radians(bearing)))
    drive.LOG = log_path = REPO / f"log/robot_sim_near_goal_{case}.log"
    log_path.parent.mkdir(exist_ok=True)
    rclpy.init()
    probe, process = Probe(), None
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py", "world:=room",
                                        "slam:=true", "nav2:=true", "arm:=true"], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            probe.wait_until(lambda: probe.sim_time is not None and probe.path, 60, "/clock and the true pose")
            probe.wait_until(probe.nav.server_is_ready, 90, "the navigate_to_pose server")
            for name, value in changes.items():
                set_and_read_back(probe, name, value)
            if goal_yaw == 0:
                handle = send_goal(probe, target)
            else:
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = "map"
                goal.pose.pose.position.x, goal.pose.pose.position.y = target
                half = math.radians(goal_yaw) / 2
                goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(half), math.cos(half)
                probe.wait_until(lambda: probe.tf.can_transform("map", "robot_base_link", Time()), 30, "TF map -> robot_base_link")
                sent = probe.nav.send_goal_async(goal)
                probe.wait_until(sent.done, 30, "an answer to the goal")
                handle = sent.result()
                assert handle.accepted, "Nav2 rejected the goal"
            result, started = handle.get_result_async(), probe.sim_time
            probe.wait_until(lambda: result.done() or probe.sim_time - started > LIMIT_S, 300, "Nav2 to finish")
            ok = result.done() and result.result().status == 4
            x, y, yaw = probe.path[-1]
            yaw_error = abs(math.remainder(yaw - math.radians(goal_yaw), 2 * math.pi))
            ok = ok and yaw_error <= yaw_tolerance + 0.05  # 0.05 rad for the SLAM heading error (ASSUMED)
            print(f"{'PASS' if ok else 'FAIL'} {case}: {probe.sim_time - started:.1f} s, true end ({x:.2f}, {y:.2f}), "
                  f"heading {math.degrees(yaw):+.0f} deg, {math.hypot(x - target[0], y - target[1]):.2f} m from the goal, "
                  f"{math.degrees(yaw_error):.0f} deg off the goal heading", flush=True)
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
    failed = [case for case in cases if not run(case, changes, yaw_tolerance)]
    print(f"failed: {failed}", flush=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
