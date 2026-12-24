"""L4: Nav2 drives the simulated base to a goal past obstacles without hitting any, in four worlds (T0.25a). Domain 131.

Name worlds as arguments to run only those. --params <file in nav/robot_slam/config> drives with other Nav2 settings, for example
nav2_params_slow.yaml (T3.6). Every /cmd_vel must stay within that file's velocity_smoother limits. Nav2 saying SUCCEEDED only means it believes it arrived. Arrival and collisions are judged from Gazebo's true pose.
room, pillars and doorway use wheel odometry. hdb5 uses odom_source:=fastlivo, see STANDIN_PROFILES.
"""
import argparse
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys

try:
    import rclpy
    from geometry_msgs.msg import Twist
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
# Worlds driven with odom_source:=fastlivo, each with the profile of the FAST-LIVO2 stand-in (fastlivo_standin.yaml). The real
# robot gets its position from FAST-LIVO2, and "corrected" has the 6.7 cm wander measured on it (T3.5f).
# KNOWN ISSUE, not covered here: on wheel odometry the committed MPPI settings can stall at the bedroom 3 door of hdb5
# (2 of 4 drives passed on pluto, 2026-12-23). In this mode 30 of 30 runs of this test passed, 16 on pluto and 14 on the lab box,
# but seven of them stalled for 30 s once or twice and came close to the 120 s allowed, so a rare failure is still possible
# (docs/bench-runs/2026-12-23-pluto-t3.10-hdb5-... and 2026-12-24-lab-t3.10-hdb5-...). T3.10 owns the fix for the stall.
STANDIN_PROFILES = {"hdb5": "corrected"}


class Probe(drive.Probe):
    def __init__(self):
        self.path = []  # every true pose (x, y, yaw) since the probe started
        super().__init__()
        self.commands = []  # every speed command that reached the wheels (forward m/s, turn rad/s)
        self.node.create_subscription(Twist, "/cmd_vel", lambda m: self.commands.append((m.linear.x, m.angular.z)), 50)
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


def test_reaches_goal(probe: Probe, world: str, settings: dict, tolerance: float, limits: list) -> None:
    target = GOALS[world]
    allowed = max(120, 24 / limits[0])  # simulation seconds: 120 at 0.3 m/s, 480 at 0.05 m/s
    result = send_goal(probe, target).get_result_async()
    started = probe.sim_time
    probe.wait_until(lambda: result.done() or probe.sim_time - started > allowed, 280 + allowed, "Nav2 to finish")
    x, y, yaw = probe.path[-1]
    assert result.done(), (f"no result after {allowed:.0f} s of simulation time, robot truly at ({x:.2f}, {y:.2f}), heading {yaw:.2f} rad, "
                           f"{math.hypot(x - target[0], y - target[1]):.2f} m from the goal")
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
    fastest, turn = (max((abs(c[i]) for c in probe.commands), default=0.0) for i in (0, 1))
    print(f"took {probe.sim_time - started - 2:.0f} s, fastest command {fastest:.3f} m/s and {turn:.3f} rad/s", flush=True)

    assert probe.commands, "no speed command was seen"
    assert fastest <= limits[0] + 1e-4 and turn <= limits[2] + 1e-4, f"a command broke the limits {limits}"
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
    parser = argparse.ArgumentParser()
    parser.add_argument("worlds", nargs="*", help=" ".join(GOALS))
    parser.add_argument("--params", default="nav2_params.yaml")
    args = parser.parse_args()
    if not set(args.worlds) <= set(GOALS):
        parser.error(f"worlds are {list(GOALS)}")
    params = REPO / "nav/robot_slam/config" / args.params
    settings = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())
    nav2 = yaml.safe_load(params.read_text())
    tolerance = nav2["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"]
    limits = nav2["velocity_smoother"]["ros__parameters"]["max_velocity"]
    worlds = args.worlds or list(GOALS)
    if any(world in STANDIN_PROFILES for world in worlds):
        from test_robot_sim_fastlivo import start_standin  # imported here: it needs numpy and the Livox messages
    failed = []
    for world in worlds:
        drive.LOG = LOG = REPO / f"log/robot_sim_nav2_{world}.log"  # named in the probe's failure messages
        LOG.parent.mkdir(exist_ok=True)
        rclpy.init()
        probe = Probe()
        process = None
        profile = STANDIN_PROFILES.get(world)
        standin, logs = None, []
        message = None  # why this world failed, None if its checks passed
        try:
            with LOG.open("w") as log:
                process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py",
                                            f"world:={world}", "slam:=true", "nav2:=true", f"nav2_params_file:={params}",
                                            f"odom_source:={'fastlivo' if profile else 'wheel'}"],
                                           stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                probe.launch = process
                probe.wait_until(lambda: probe.sim_time is not None and probe.path, 60,
                                 f"/clock and the true pose (launch log: {LOG})")
                if profile:
                    # The stand-in plays FAST-LIVO2. The launch starts the real bridge, so none is started here.
                    standin = start_standin(profile, f"robot_sim_nav2_{world}_standin.log", logs)
                print(f"{world}: position from {f'the FAST-LIVO2 stand-in, profile {profile}' if profile else 'wheel odometry'}", flush=True)
                test_reaches_goal(probe, world, settings, tolerance, limits)
        except AssertionError as error:
            message = str(error)
        finally:
            if standin is not None:
                drive.stop_process(standin)
            for file in logs:
                file.close()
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
