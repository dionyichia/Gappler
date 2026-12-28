"""T3.10: does Nav2 finish a goal that is close and beside or behind the robot? Simulation only, domain 131 or 145.

NOT part of the default robot_sim.sh run: with dev's settings the "side" cases are expected to fail.
Marks and the reason for each number: docs/bench-runs/2026-12-28-t3.10-stands-still.txt.

    python3 bench/nodes/test_robot_sim_near_goal.py [case ...] [path_angle=0.15]

path_angle=X sets FollowPath.PathAngleCritic.threshold_to_consider on the running controller (nothing on disk changes).
One fresh simulation per case, `room` world, goal given relative to the spawn pose (map origin, heading 0).
"""
import math
import os
import subprocess
import sys

try:
    import rclpy
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

import test_robot_sim_drive as drive
from test_robot_sim_nav2 import Probe, REPO, send_goal

# case -> (distance m, bearing deg). The goal heading is the start heading.
CASES = {"ahead": (0.30, 0), "left": (0.25, 105), "right": (0.25, -105), "back_far": (1.00, 180)}
LIMIT_S = 60.0  # sim seconds
DOMAINS = ("131", "145")  # 131 is the bench's; 145 while another program holds 131's DDS port lock
PARAM = "FollowPath.PathAngleCritic.threshold_to_consider"


def set_path_angle(probe: Probe, value: float) -> None:
    client = probe.node.create_client(SetParameters, "/controller_server/set_parameters")
    probe.wait_until(client.service_is_ready, 60, "controller_server set_parameters")
    request = SetParameters.Request(parameters=[Parameter(name=PARAM, value=ParameterValue(
        type=ParameterType.PARAMETER_DOUBLE, double_value=value))])
    future = client.call_async(request)
    probe.wait_until(future.done, 20, "the parameter answer")
    assert future.result().results[0].successful, future.result().results[0].reason


def run(case: str, path_angle) -> bool:
    distance, bearing = CASES[case]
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
            if path_angle is not None:
                set_path_angle(probe, path_angle)
            handle = send_goal(probe, target)
            result, started = handle.get_result_async(), probe.sim_time
            probe.wait_until(lambda: result.done() or probe.sim_time - started > LIMIT_S, 300, "Nav2 to finish")
            ok = result.done() and result.result().status == 4
            x, y, yaw = probe.path[-1]
            print(f"{'PASS' if ok else 'FAIL'} {case}: {probe.sim_time - started:.1f} s, true end ({x:.2f}, {y:.2f}), "
                  f"heading {math.degrees(yaw):+.0f} deg, {math.hypot(x - target[0], y - target[1]):.2f} m from the goal", flush=True)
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
    path_angle = next((float(a.split("=")[1]) for a in sys.argv[1:] if a.startswith("path_angle=")), None)
    cases = [a for a in sys.argv[1:] if "=" not in a] or list(CASES)
    failed = [case for case in cases if not run(case, path_angle)]
    print(f"failed: {failed}", flush=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
