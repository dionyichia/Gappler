"""L4: Nav2 drives the simulated base to a goal past obstacles without hitting any, in four worlds (T0.25a). Domain 131.

Name worlds as arguments to run only those. Nav2 saying SUCCEEDED only means it believes it arrived. Arrival and collisions are judged from Gazebo's true pose.
"""
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

try:
    import rclpy
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.time import Time
    import yaml
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

import test_robot_sim_drive as drive

REPO = drive.REPO
sys.path.insert(0, str(REPO / "bench"))
from sim_footprint import clearance, judge_world, world_shapes  # noqa: E402

# Goals in map, which starts at the robot's spawn point. Each lies behind that world's obstacles.
GOALS = {"room": (2.5, 0.0), "pillars": (2.4, 0.0), "doorway": (2.4, -0.6), "hdb5": (0.2, 5.2)}
# Worlds allowed to fail by collision, each with the reason. Empty since T3.10 (2026-12-16): the committed settings (MPPI,
# nav2_params.yaml) pass all three worlds. Before that, the old Regulated Pure Pursuit settings (radius 0.2, inflation 0.25)
# let the robot touch pillar_middle and the end of divider_right in 3 of 3 runs each (evidence log 09). An entry that
# passes makes the test fail with XPASS until it is removed, so a fix cannot hide in this list.
KNOWN_FAILURES = {}


class Probe(drive.Probe):
    def __init__(self):
        self.path = []  # every true pose (x, y, yaw) since the probe started
        super().__init__()
        self.nav = ActionClient(self.node, NavigateToPose, "navigate_to_pose")

    def _on_truth(self, msg):
        super()._on_truth(msg)
        if self.truth is not None:
            t, q = self.truth.translation, self.truth.rotation
            self.path.append((t.x, t.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))


def send_goal(probe: Probe, target: tuple):
    """Nav2 offers the action before it is ready and rejects goals until then, so ask again."""
    probe.wait_until(probe.nav.server_is_ready, 90, "the navigate_to_pose server")
    probe.wait_until(lambda: probe.tf.can_transform("map", "robot_base_link", Time()), 30, "TF map -> robot_base_link")
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x, goal.pose.pose.position.y = target
    goal.pose.pose.orientation.w = 1.0
    for _ in range(30):
        sent = probe.nav.send_goal_async(goal)
        probe.wait_until(sent.done, 30, "an answer to the goal")
        if sent.result().accepted:
            return sent.result()
        probe.spin_sim(2.0)
    raise AssertionError("Nav2 rejected the goal 30 times")


def test_reaches_goal(probe: Probe, world: str, settings: dict, tolerance: float) -> None:
    target = GOALS[world]
    result = send_goal(probe, target).get_result_async()
    started = probe.sim_time
    probe.wait_until(lambda: result.done() or probe.sim_time - started > 120, 400, "Nav2 to finish")
    assert result.done(), "no result after 120 s of simulation time"
    status = result.result().status  # 4 = SUCCEEDED (action_msgs/GoalStatus)
    probe.spin_sim(2.0)
    x, y, _ = probe.path[-1]
    error = math.hypot(x - target[0], y - target[1])

    chassis = settings["chassis"]
    half_length = chassis["length_m"] / 2
    robot = (-half_length - settings["frame"]["rails"]["rear_overhang_m"], half_length, chassis["width_m"] / 2)
    shapes = world_shapes(REPO / f"nav/robot_sim/worlds/{world}.sdf")
    gap, name = min((clearance(robot, pose, shape), name) for pose in probe.path for name, shape in shapes.items())
    print(f"status {world}: {status}, true end ({x:.2f}, {y:.2f}), {error:.2f} m from the goal, "
          f"closest approach {gap:.3f} m to {name}, {len(probe.path)} poses checked", flush=True)

    assert gap > 0, f"the robot hit {name}"
    assert status == 4, f"Nav2 finished with status {status}, not SUCCEEDED"
    # Nav2's own tolerance plus 0.05 m for the SLAM position error.
    assert error <= tolerance + 0.05, f"true end position is {error:.2f} m from the goal"
    print(f"PASS test_reaches_goal {world}: {error:.2f} m from the goal, "
          f"closest approach {gap:.3f} m to {name}", flush=True)


def main() -> None:
    if sys.flags.optimize:
        raise RuntimeError("REFUSED: Python optimization disables test assertions")
    if shutil.which("ign") is None:
        print("SKIP: ign (Gazebo Fortress) is not on PATH")
        sys.exit(3)
    if os.environ.get("ROS_DOMAIN_ID") != "131" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs ROS_DOMAIN_ID=131 ROS_LOCALHOST_ONLY=1")
    settings = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())
    nav2 = yaml.safe_load((REPO / "nav/robot_slam/config/nav2_params.yaml").read_text())
    tolerance = nav2["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"]
    failed = []
    for world in sys.argv[1:] or GOALS:
        drive.LOG = LOG = REPO / f"log/robot_sim_nav2_{world}.log"  # named in the probe's failure messages
        LOG.parent.mkdir(exist_ok=True)
        rclpy.init()
        probe = Probe()
        process = None
        message = None  # why this world failed, None if its checks passed
        try:
            with LOG.open("w") as log:
                process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py",
                                            f"world:={world}", "slam:=true", "nav2:=true"],
                                           stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                probe.launch = process
                probe.wait_until(lambda: probe.sim_time is not None and probe.path, 60,
                                 f"/clock and the true pose (launch log: {LOG})")
                test_reaches_goal(probe, world, settings, tolerance)
        except AssertionError as error:
            message = str(error)
        finally:
            if process is not None:
                drive.stop_process(process)
            probe.node.destroy_node()
            rclpy.shutdown()
        verdict, ok = judge_world(world, message, KNOWN_FAILURES)
        note = {"XFAIL": f"expected, {KNOWN_FAILURES.get(world)}: {message}",
                "XPASS": "passed but is listed in KNOWN_FAILURES: remove it",
                "FAIL": message}.get(verdict, "")
        print(f"{verdict} {world} {note}".rstrip(), flush=True)
        if not ok:
            failed.append(world)
    assert not failed, f"failed worlds: {failed}"

if __name__ == "__main__":
    main()
