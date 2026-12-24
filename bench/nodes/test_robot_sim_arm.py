"""L4 (box only): the simulated RM65 on the base (T0.25b). Domain 131, simulation only."""
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

try:
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from controller_manager_msgs.srv import ListControllers
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, JointConstraint
    from rclpy.action import ActionClient
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    for package in ("rm_description", "rm_65_w_gripper_config"):
        get_package_share_directory(package)
except (ImportError, LookupError) as error:  # PackageNotFoundError is a LookupError
    print(f"SKIP: {error} -- ./build.sh arm and source install/setup.bash")
    sys.exit(3)

from test_robot_sim_drive import Probe, stop_process, test_cmd_vel_moves_odom

REPO = Path(__file__).resolve().parents[2]
LOG = REPO / "log/robot_sim_arm.log"
JOINTS = [f"joint{i}" for i in range(1, 7)]


class ArmProbe(Probe):
    def __init__(self):
        super().__init__()
        self.joints = {}
        self.node.create_subscription(JointState, "/joint_states",
                                      lambda m: self.joints.update(zip(m.name, m.position)), 10)
        self.moveit = ActionClient(self.node, MoveGroup, "/move_action")

    def positions(self):
        return [self.joints[j] for j in JOINTS]


def wait_for_controller(probe):
    """MoveIt accepts goals before the arm controller is running; executing then ends in error -4."""
    client = probe.node.create_client(ListControllers, "/controller_manager/list_controllers")
    end = time.monotonic() + 90
    while time.monotonic() < end:
        if client.wait_for_service(timeout_sec=1):
            future = client.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(probe.node, future, timeout_sec=5)  # a lost reply is asked again
            if future.done() and any(c.name == "rm_group_controller" and c.state == "active"
                                     for c in future.result().controller):
                probe.spin_sim(1.0)  # MoveIt's own client connects
                return
        rclpy.spin_once(probe.node, timeout_sec=0.5)
    raise AssertionError("rm_group_controller never became active")


def move_to(probe, target):
    """Plan and execute with MoveIt. Returns when MoveIt reports the result."""
    wait_for_controller(probe)
    assert probe.moveit.wait_for_server(timeout_sec=60), "/move_action not available"
    goal = MoveGroup.Goal()
    goal.request.group_name = "rm_group"
    goal.request.num_planning_attempts = 5
    goal.request.allowed_planning_time = 5.0
    goal.request.max_velocity_scaling_factor = 0.3
    goal.request.max_acceleration_scaling_factor = 0.3
    goal.request.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=j, position=float(p), tolerance_above=0.005,
                        tolerance_below=0.005, weight=1.0) for j, p in zip(JOINTS, target)])]
    sent = probe.moveit.send_goal_async(goal)
    probe.wait_until(sent.done, 30, "MoveIt to accept the goal")
    assert sent.result().accepted, "goal rejected"
    result = sent.result().get_result_async()
    probe.wait_until(result.done, 120, "MoveIt result")
    code = result.result().result.error_code.val
    assert code == 1, f"MoveIt error code {code}"
    probe.spin_sim(1.0)  # let the last joint states arrive


def test_arm_mount_tf(probe):
    probe.wait_until(lambda: probe.tf.can_transform("robot_base_link", "base_link", Time()), 30,
                     "TF robot_base_link -> base_link")
    t = probe.tf.lookup_transform("robot_base_link", "base_link", Time()).transform
    got, q = [t.translation.x, t.translation.y, t.translation.z], t.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    assert all(abs(a - b) <= 0.001 for a, b in zip(got, (0.10, 0.0, 0.558))), f"arm base at {got}"  # x: sim_config arm.mount_x_m
    assert abs(abs(yaw) - math.pi) <= math.radians(0.5), f"arm base yaw {math.degrees(yaw):.2f} deg"
    print(f"PASS test_arm_mount_tf: {[round(v, 4) for v in got]}, yaw {math.degrees(yaw):.1f}", flush=True)


def test_arm_holds_still(probe):
    probe.wait_until(lambda: all(j in probe.joints for j in JOINTS), 60, "joint states of the arm")
    worst = 0.0
    for _ in range(10):  # 10 s of sim time, in steps so a slow sim does not hit the wall limit
        probe.spin_sim(1.0)
        worst = max(worst, max(abs(v) for v in probe.positions()))  # the start pose is all zeros
    assert worst <= 0.01, f"arm drifted {worst:.4f} rad"
    print(f"PASS test_arm_holds_still: worst drift {worst:.4f} rad", flush=True)


def test_moveit_moves_joint1(probe):
    target = [0.5, 0, 0, 0, 0, 0]
    move_to(probe, target)
    error = max(abs(a - b) for a, b in zip(probe.positions(), target))
    assert error <= 0.02, f"joints {probe.positions()} != {target}"
    print(f"PASS test_moveit_moves_joint1: worst error {error:.4f} rad", flush=True)


def run(probe_class, log_path, tests, world="room", extra=()):
    """Launch a world with the arm, run the tests, stop only our own launch."""
    if shutil.which("ign") is None:
        print("SKIP: ign (Gazebo Fortress) is not on PATH")
        sys.exit(3)
    if os.environ.get("ROS_DOMAIN_ID") != "131" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs ROS_DOMAIN_ID=131 ROS_LOCALHOST_ONLY=1")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl-C reaches the cleanup below as KeyboardInterrupt
    probe = probe_class()
    process = None
    log_path.parent.mkdir(exist_ok=True)
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py", f"world:={world}", "arm:=true",
                                        *extra],
                                       stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            probe.launch = process
            probe.wait_until(lambda: probe.sim_time is not None, 60, f"/clock (launch log: {log_path})")
            for test in tests:
                test(probe)
    finally:
        if process is not None:
            stop_process(process)
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    run(ArmProbe, LOG, [test_arm_mount_tf, test_arm_holds_still, test_cmd_vel_moves_odom, test_moveit_moves_joint1])
