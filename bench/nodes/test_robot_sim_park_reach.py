"""L4 (box only): choose a parking pose, park, look with the wrist camera, reach the box (T12.5). Domain 131, simulation only.

  python3 bench/nodes/test_robot_sim_park_reach.py                 the smoke test: scene plain, rule picker
  python3 bench/nodes/test_robot_sim_park_reach.py all             every scene with both rules (bench/park_reach_scene.py)
  python3 bench/nodes/test_robot_sim_park_reach.py corner:nearest  named runs
  PARK_REACH_ODOM=exact or wander   drive in odom_source:=fastlivo, the mode the real robot runs, instead of wheel. The poses come
                     from the bench stand-in, not from FAST-LIVO2: exact is the true pose, wander adds its 6.7 cm wander
  PARK_REACH_WANDER_S=18   seconds per cycle of that wander, if not the stand-in's own 20. The wander always starts at zero and every
                     drive takes about as long, so with one value all stops get nearly the same error. Vary it between runs
  --on-start "CMD"   also start CMD with each simulation, for watching it, and stop it afterwards

One row per run goes to log/park_reach/results.csv. A named run already there is done again and added.
What is real: the SLAM map, Nav2, the parking mode, the wrist camera images and MoveIt.
What is given to it: where the box is before parking, the table (furniture mask), the table and floor boxes as MoveIt
obstacles, and the box's angle.
The gripper does not close: the test ends with the open fingers around the box. The box is fixed in place and MoveIt does not
know it, so a bad reach pushes the robot back. A run fails if the base moves more than MAX_PUSH during the reach.
"""
import csv
import json
import math
import os
from pathlib import Path
import random
import shlex
import shutil
import subprocess
import sys
import time

try:
    import numpy as np
    import rclpy
    from ament_index_python.packages import get_package_share_directory
    from geometry_msgs.msg import Pose, PoseStamped, Twist
    from moveit_msgs.action import ExecuteTrajectory
    from moveit_msgs.msg import CollisionObject
    from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from shape_msgs.msg import SolidPrimitive
    import yaml
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

import test_robot_sim_fastlivo as fastlivo
import test_robot_sim_nav2 as nav
from test_robot_sim_arm import JOINTS, move_to
from test_robot_sim_wrist_camera import CAMERA, FRAME, WristProbe, fresh_depth

REPO = nav.REPO
sys.path[:0] = [str(REPO / "bench"), str(REPO / "shared"), str(REPO / "nav/robot_sim/launch")]
from frame_parts import frame_boxes  # noqa: E402
import park_reach_scene as ps  # noqa: E402
import parking_pose as pp  # noqa: E402
from sim_footprint import clearance, world_shapes  # noqa: E402

OUT = REPO / "log/park_reach"
HOME = yaml.safe_load((REPO / "grasp/grasp_config.yaml").read_text())["grasp_state_machine"]["ros__parameters"]["home_joints_rad"]
SIM = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())
ARM_XYZ = (SIM["arm"]["mount_x_m"], 0.0, 0.558)  # turned by pi. x is the sim's own (T0.25k), not the shared arm_mount
ODOM = os.environ.get("PARK_REACH_ODOM", "wheel")
STANDIN = {"wheel": None, "exact": "none", "wander": "corrected"}[ODOM]  # the stand-in's profile in fastlivo_standin.yaml
WANDER_S = float(os.environ.get("PARK_REACH_WANDER_S", "20")) if ODOM == "wander" else None
FIELDS = ["scene", "rule", "odom", "wander_s", "attempt", "arm_x_m", "driving_pose", "look_pose", "ok", "stopped_at", "note", "goal_x", "goal_y", "goal_yaw_deg", "gap_m", "off_square_deg",
          "drive_m", "short_cm", "left_cm", "turn_deg", "map_short_cm", "map_left_cm", "map_age_s", "closest_m", "closest_to", "seen_px", "seen_error_cm",
          "tilt_deg", "arm_turn_deg", "push_cm", "tip_error_cm", "touched", "sim_s"]


REFUSED = 6  # exit code of a child whose launch was refused by a guard. The whole test stops
MAX_PUSH = 0.01  # metres. On 2026-12-23 closed fingers pushed the base 4 cm and the test did not notice
NEVER_DROVE = 5  # exit code of a child whose simulation never got as far as a goal


class Stopped(Exception):
    """The robot failed at a stage. Not an error of the test."""


class Probe(nav.Probe, WristProbe):
    def __init__(self):
        super().__init__()
        self.map = None
        self.parked = None  # how much of path was driven before the arm moved
        self.stages = []  # (simulation time, what the arm does from then on)
        self.track = []  # where the robot is, where the map says it is, and the map's correction of the odometry
        self.scan_ahead = math.inf  # nearest return within 10 degrees of straight ahead, metres from the LiDAR
        self.node.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)
        self.node.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "map", m),
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.ik = self.node.create_client(GetPositionIK, "/compute_ik")
        self.line = self.node.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.scene = self.node.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.execute = ActionClient(self.node, ExecuteTrajectory, "/execute_trajectory")

    def _on_scan(self, msg):
        middle, side = round(-msg.angle_min / msg.angle_increment), round(math.radians(10) / msg.angle_increment)
        self.scan_ahead = min(r for r in msg.ranges[middle - side:middle + side + 1])

    def _on_truth(self, msg):
        super()._on_truth(msg)
        if len(self.path) % 10 or not self.path:
            return
        row = [self.sim_time, *self.path[-1]]
        for parent, child in (("map", "robot_base_link"), ("map", "odom")):
            try:
                t = self.tf.lookup_transform(parent, child, Time()).transform
            except Exception:  # no map yet
                return
            row += [t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)]
        self.track.append(row + [self.scan_ahead])

    def stage(self, name):
        self.stages.append((self.sim_time, name))

    def call(self, client, request, what):
        self.wait_until(client.service_is_ready, 60, what)
        future = client.call_async(request)
        self.wait_until(future.done, 60, what)
        return future.result()


def drive_to(probe, pose, tree=""):
    """Send one Nav2 goal and wait. Returns the status, 4 = SUCCEEDED."""
    goal = NavigateToPose.Goal(behavior_tree=tree)
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x, goal.pose.pose.position.y = float(pose.x), float(pose.y)
    goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(pose.yaw / 2), math.cos(pose.yaw / 2)
    for _ in range(30):
        sent = probe.nav.send_goal_async(goal)
        probe.wait_until(sent.done, 30, "an answer to the goal")
        if sent.result().accepted:
            break
        probe.spin_sim(2.0)
    else:
        raise AssertionError("Nav2 rejected the goal 30 times")
    result, start = sent.result().get_result_async(), probe.sim_time
    probe.wait_until(lambda: result.done() or probe.sim_time - start > 120, 300, "Nav2 to finish")
    if not result.done():
        cancel = sent.result().cancel_goal_async()
        probe.wait_until(cancel.done, 30, "Nav2 to cancel")
        return "no result in 120 s"
    probe.spin_sim(2.0)
    return result.result().status


def approach_pose(pose, scene, grid, cfg):
    """The ordinary goal before parking: up to 1 m straight behind the pose, as far back as is free."""
    mask = ps.table_mask(scene, grid)
    for back in (1.0, 0.8, 0.6, 0.4):
        p = pose._replace(x=pose.x - back * math.cos(pose.yaw), y=pose.y - back * math.sin(pose.yaw))
        if all(pp.outline_clearance(p.x, p.y, p.yaw, cfg.outline, g, 0.01) > 0 for g in (grid, mask)):
            return p
    return p


def to_arm(robot, point):
    """A world point seen from the arm's base_link, which is turned by pi on the robot."""
    x, y, yaw = robot
    dx, dy = point[0] - x, point[1] - y
    ahead, left = dx * math.cos(yaw) + dy * math.sin(yaw), dy * math.cos(yaw) - dx * math.sin(yaw)
    return ARM_XYZ[0] - ahead, ARM_XYZ[1] - left, point[2] - ARM_XYZ[2]


def obstacle(name, centre, size, yaw=0.0):
    item = CollisionObject(id=name, operation=CollisionObject.ADD)
    item.header.frame_id = "base_link"
    item.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[float(v) for v in size])]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, centre)
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    item.primitive_poses = [pose]
    return item


def add_furniture(probe, scene, robot):
    """Tell MoveIt about the table and the floor boxes, where they stand from the parked robot."""
    x, y, yaw, length, width = scene.table
    items = [obstacle(f"clutter_{i}", to_arm(robot, centre), size, -robot[2] - math.pi)
             for i, (centre, size) in enumerate(ps.clutter_boxes(scene))]
    add_obstacles(probe, items + [obstacle("table", to_arm(robot, (x, y, ps.TABLE_TOP_Z - ps.TABLE_THICK / 2)),
                                   (length, width, ps.TABLE_THICK), yaw - robot[2] - math.pi)])


def add_body(probe):
    """Tell MoveIt about the robot's own body. It only knows the arm."""
    items = []
    chassis = SIM["chassis"]
    boxes = frame_boxes(SIM["frame"], SIM["posts"], chassis, ARM_XYZ[2])
    half_l, half_w = chassis["length_m"] / 2, chassis["width_m"] / 2
    boxes["chassis"] = (-half_l, half_l, -half_w, half_w, chassis["collision_bottom_z_m"], chassis["collision_top_z_m"])
    for name, (x0, x1, y0, y1, z0, z1, *_) in boxes.items():
        if z0 < ARM_XYZ[2] - 0.005 and not name.startswith("post_"):
            z1 = min(z1, ARM_XYZ[2] - 0.005)  # the arm's foot touches the top plate
        centre = (ARM_XYZ[0] - (x0 + x1) / 2, -(y0 + y1) / 2, (z0 + z1) / 2 - ARM_XYZ[2])
        items.append(obstacle(name, centre, (x1 - x0, y1 - y0, z1 - z0)))
    add_obstacles(probe, items)


def set_box(probe, centre, yaw, there):
    """Put the red box into MoveIt's world, or take it out for the straight way in, where the fingers go round it.
    The real AnyGrasp path does the same with addTarget and allowCollisions in mtc_planner.cpp."""
    # ponytail: taking it out also stops MoveIt from checking the palm against the box. ps.lift() keeps the palm clear.
    item = obstacle("red_box", centre, (ps.BOX_SIDE, ps.BOX_SIDE, ps.BOX_HEIGHT), yaw)
    if not there:
        item.operation = CollisionObject.REMOVE
    add_obstacles(probe, [item])


def add_obstacles(probe, items):
    request = ApplyPlanningScene.Request()
    request.scene.is_diff = True
    request.scene.world.collision_objects = items
    assert probe.call(probe.scene, request, "/apply_planning_scene").success, "MoveIt refused the obstacles"


def look(probe, name):
    """Find the red box in the wrist camera. Returns (pixels, its centre in robot_base_link or None)."""
    depth = fresh_depth(probe) * 0.001
    msg = probe.colour[-1]
    image = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    (OUT / f"{name}_wrist.ppm").write_bytes(b"P6 %d %d 255\n" % (msg.width, msg.height) + image.tobytes())
    r, g, b = (image[..., i].astype(int) for i in range(3))
    v, u = np.nonzero((r > 60) & (r > 3 * g) & (r > 3 * b) & (depth > 0.1))
    if len(u) < 200:
        return len(u), None
    z = depth[v, u]
    points = np.stack([(u - CAMERA["cx"]) / CAMERA["fx"] * z, (v - CAMERA["cy"]) / CAMERA["fy"] * z, z])
    t = probe.tf.lookup_transform("robot_base_link", FRAME, Time()).transform
    x, y, zq, w = t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w
    turn = np.array([[1 - 2 * (y * y + zq * zq), 2 * (x * y - zq * w), 2 * (x * zq + y * w)],
                     [2 * (x * y + zq * w), 1 - 2 * (x * x + zq * zq), 2 * (y * zq - x * w)],
                     [2 * (x * zq - y * w), 2 * (y * zq + x * w), 1 - 2 * (x * x + y * y)]])
    points = turn @ points + np.array([[t.translation.x], [t.translation.y], [t.translation.z]])
    top = np.percentile(points[2], 98)
    lid = points[:, points[2] > top - 0.01]  # the camera looks down, so the top face is whole and its middle is the centre
    middle = [(np.percentile(axis, 2) + np.percentile(axis, 98)) / 2 for axis in lid[:2]]
    return len(u), (*middle, top - ps.BOX_HEIGHT / 2)


def pose_of(position, rows):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = map(float, position)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = ps.quaternion(rows)
    return pose


def solve_ik(probe, pose, seeds):
    for seed in seeds:
        request = GetPositionIK.Request()
        ask = request.ik_request
        ask.group_name, ask.ik_link_name, ask.avoid_collisions = "rm_group", "Link6", True
        ask.robot_state.joint_state.name, ask.robot_state.joint_state.position = JOINTS, [float(v) for v in seed]
        ask.robot_state.is_diff = True
        ask.pose_stamped = PoseStamped(pose=pose)
        ask.pose_stamped.header.frame_id = "base_link"
        ask.timeout.nanosec = 50_000_000
        answer = probe.call(probe.ik, request, "/compute_ik")
        if answer.error_code.val == 1:
            found = dict(zip(answer.solution.joint_state.name, answer.solution.joint_state.position))
            return [found[j] for j in JOINTS]
    return None


def straight_in(probe, joints, pose):
    """MoveIt's straight line from these joints to the grasp, or None if it cannot do all of it without a hit."""
    request = GetCartesianPath.Request()
    request.header.frame_id = "base_link"
    request.start_state.is_diff = True
    request.start_state.joint_state.name, request.start_state.joint_state.position = JOINTS, [float(v) for v in joints]
    request.group_name, request.link_name = "rm_group", "Link6"
    request.waypoints, request.max_step, request.jump_threshold, request.avoid_collisions = [pose], 0.005, 5.0, True
    answer = probe.call(probe.line, request, "/compute_cartesian_path")
    return answer.solution if answer.error_code.val == 1 and answer.fraction > 0.99 else None


def reach(probe, centre, box_yaw, row):
    """Move the open gripper around the box: a free path to 10 cm away, then straight in. centre and box_yaw are in base_link."""
    dice = random.Random(0)
    seeds = [HOME] + [[dice.uniform(-2.0, 2.0) for _ in JOINTS] for _ in range(7)]
    blocked = 0
    for tilt, turn, position, rows, z in ps.grasps(centre, box_yaw, math.pi):  # the robot looks along -x of base_link
        before = pose_of([p - ps.PREGRASP * d for p, d in zip(position, z)], rows)
        joints = solve_ik(probe, before, seeds)
        if joints is None or straight_in(probe, joints, pose_of(position, rows)) is None:
            continue
        probe.stage("path to 10 cm away")
        set_box(probe, centre, box_yaw, True)
        try:
            move_to(probe, joints)
        except AssertionError as error:
            if "MoveIt error code" not in str(error):
                raise
            blocked += 1  # reachable, but no path round the obstacles
            continue
        finally:
            set_box(probe, centre, box_yaw, False)
        path = straight_in(probe, probe.positions(), pose_of(position, rows))
        if path is None:
            continue
        probe.stage(f"straight in, tilt {tilt}")
        probe.wait_until(probe.execute.server_is_ready, 30, "/execute_trajectory")
        sent = probe.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=path))
        probe.wait_until(sent.done, 30, "MoveIt to accept the straight move")
        result = sent.result().get_result_async()
        probe.wait_until(result.done, 90, "the straight move")
        probe.spin_sim(1.0)
        row.update(tilt_deg=tilt, arm_turn_deg=f"{turn:.0f}")
        return
    raise Stopped(f"reach: no arm path ({blocked} reachable but blocked)")


def run_steps(probe, scene, rule, name, row):
    cfg = pp.settings_from_config()._replace(arm_axis_x=ARM_XYZ[0])
    probe.wait_until(probe.nav.server_is_ready, 90, "the navigate_to_pose server")
    probe.wait_until(lambda: probe.tf.can_transform("map", "robot_base_link", Time()) and probe.map, 60, "the map")
    probe.wait_until(lambda: all(j in probe.joints for j in JOINTS), 60, "the arm's joints")
    probe.spin_sim(5.0)
    # The arm stays inside the footprint while driving, so the outline check covers it too.
    add_body(probe)
    move_to(probe, list(ps.DRIVING_POSE))
    # Back up, which also fills the map. From a standstill it has unknown specks between the LiDAR beams, and the picker counts
    # unknown as blocked: on 2026-12-23 it refused all 108 poses of scene plain. Turning on the spot added nothing to the map.
    back = Twist()
    back.linear.x = -0.2
    probe.spin_sim(ps.BACK_UP / 0.2, back)
    probe.spin_sim(3.0, Twist())
    began, info = probe.sim_time, probe.map.info
    grid = pp.Grid(info.resolution, info.width, info.height, info.origin.position.x, info.origin.position.y, list(probe.map.data))
    (OUT / f"{name}_map.json").write_text(json.dumps(grid._asdict()))  # what the picker saw, to replay a refusal
    pose, row["note"] = ps.choose(rule, scene, probe.path[-1][:2], grid, cfg)
    if pose is None:
        raise Stopped("choose: no pose")
    row.update(goal_x=f"{pose.x:.3f}", goal_y=f"{pose.y:.3f}", goal_yaw_deg=f"{math.degrees(pose.yaw):.0f}", gap_m=pose.gap,
               off_square_deg=f"{ps.turned_from_square(pose.yaw, scene.box[2]):.0f}",
               drive_m=f"{math.dist(probe.path[-1][:2], pose[:2]):.2f}")
    print(f"{name}: goal ({pose.x:.2f}, {pose.y:.2f}) {math.degrees(pose.yaw):.0f} deg, {row['note']}", flush=True)

    status = drive_to(probe, approach_pose(pose, scene, grid, cfg))
    if status != 4:
        raise Stopped(f"drive: Nav2 status {status}")
    tree = get_package_share_directory("robot_slam") + "/config/nav_to_pose_parking.xml"
    status = drive_to(probe, pose, tree)
    x, y, yaw = robot = probe.path[-1]
    probe.parked = len(probe.path)  # the base alone caused everything up to here
    dx, dy = x - pose.x, y - pose.y
    row.update(short_cm=f"{-100 * (dx * math.cos(pose.yaw) + dy * math.sin(pose.yaw)):.1f}",
               left_cm=f"{100 * (dy * math.cos(pose.yaw) - dx * math.sin(pose.yaw)):.1f}",
               turn_deg=f"{math.degrees(math.remainder(yaw - pose.yaw, 2 * math.pi)):.1f}", sim_s=f"{probe.sim_time - began:.0f}")
    believed = probe.tf.lookup_transform("map", "robot_base_link", Time())  # Nav2's own idea of the stop
    row["map_age_s"] = f"{probe.sim_time - Time.from_msg(believed.header.stamp).nanoseconds * 1e-9:.2f}"
    believed = believed.transform.translation
    bx, by = believed.x - pose.x, believed.y - pose.y
    row.update(map_short_cm=f"{-100 * (bx * math.cos(pose.yaw) + by * math.sin(pose.yaw)):.1f}",
               map_left_cm=f"{100 * (by * math.cos(pose.yaw) - bx * math.sin(pose.yaw)):.1f}")
    if status != 4:
        raise Stopped(f"park: Nav2 status {status}")

    moved = max(abs(a - b) for a, b in zip(probe.positions(), ps.DRIVING_POSE))
    assert moved < 0.05, f"the arm left the driving pose while driving, by {moved:.2f} rad"
    arm_steps(probe, scene, robot, name, row, began)


def arm_steps(probe, scene, robot, name, row, began):
    """From a parked robot: look for the box, then reach round it."""
    x, y, yaw = robot
    probe.stage("look")
    add_furniture(probe, scene, robot)
    try:
        move_to(probe, list(ps.LOOK_POSE))
    except AssertionError as error:
        if "MoveIt error code" not in str(error):
            raise
        raise Stopped(f"look: cannot raise the camera, {error}")
    row["seen_px"], seen = look(probe, name)
    if seen is None:
        raise Stopped("look: box not seen")
    world = (x + seen[0] * math.cos(yaw) - seen[1] * math.sin(yaw), y + seen[0] * math.sin(yaw) + seen[1] * math.cos(yaw))
    row["seen_error_cm"] = f"{100 * math.dist(world, scene.box[:2]):.1f}"
    centre = (ARM_XYZ[0] - seen[0], -seen[1], seen[2] - ARM_XYZ[2])
    reach(probe, centre, scene.box[2] - yaw - math.pi, row)
    before, (x, y, yaw) = robot, probe.path[-1]  # read again: the reach can push the robot
    push = math.dist(before[:2], (x, y))
    row["push_cm"] = f"{100 * push:.1f}"
    tip = probe.tf.lookup_transform("robot_base_link", "grasp_frame", Time()).transform.translation
    world = (x + tip.x * math.cos(yaw) - tip.y * math.sin(yaw), y + tip.x * math.sin(yaw) + tip.y * math.cos(yaw))
    row.update(tip_error_cm=f"{100 * math.dist(world, scene.box[:2]):.1f}", sim_s=f"{probe.sim_time - began:.0f}")
    if push > MAX_PUSH:
        raise Stopped(f"reach: pushed the base {100 * push:.1f} cm")
    if float(row["tip_error_cm"]) > 2.0:
        raise Stopped("reach: the fingers missed the box")


def replay_steps(probe, scene, name, row):
    """Only the arm's part, from where a recorded run stopped. No driving, no map."""
    probe.wait_until(lambda: all(j in probe.joints for j in JOINTS), 60, "the arm's joints")
    probe.spin_sim(3.0)
    add_body(probe)
    move_to(probe, list(ps.DRIVING_POSE))
    probe.parked = len(probe.path)
    arm_steps(probe, scene, probe.path[-1], name, row, probe.sim_time)


def one_run(name, attempt, on_start):
    """One simulation, one row. Returns the child's exit code: 0 reached, 1 not, NEVER_DROVE to try again."""
    scene_name, rule = name.split(":")
    (scene, ps.TABLE_TOP_Z), name = ps.room(scene_name), f"{scene_name}_{rule}"  # this process runs one room only
    if rule == "arm":
        scene = ps.seen_from(scene, [float(v) for v in os.environ["PARK_REACH_STOP"].split(",")])  # x, y, yaw in rad
    OUT.mkdir(parents=True, exist_ok=True)
    world = OUT / f"{scene_name}.sdf"
    world.write_text(ps.world_sdf(scene, (REPO / "nav/robot_sim/worlds/room.sdf").read_text()))
    chassis = SIM["chassis"]
    half = chassis["length_m"] / 2
    outline = (-half - SIM["frame"]["rails"]["rear_overhang_m"], half, chassis["width_m"] / 2)
    row = dict.fromkeys(FIELDS, "") | dict(scene=scene_name, rule=rule, odom=ODOM, wander_s=WANDER_S or "", attempt=attempt, ok="no", arm_x_m=ARM_XYZ[0],
                                              driving_pose=ps.DRIVING_POSE_NAME, look_pose=ps.LOOK_POSE_NAME)
    nav.drive.LOG = log_path = OUT / f"{name}.log"
    rclpy.init()
    probe, process, watch, touch = Probe(), None, None, None
    helpers, helper_logs = [], []
    touch_path = OUT / f"{name}_touch.txt"
    try:
        with log_path.open("w") as log:
            process = subprocess.Popen(["ros2", "launch", "robot_sim", "robot_sim.launch.py", f"world:={world.with_suffix('')}",
                                        "arm:=true", f"odom_source:={'wheel' if STANDIN is None else 'fastlivo'}"] + ([] if rule == "arm" else ["slam:=true", "nav2:=true"]), stdout=log, stderr=subprocess.STDOUT,
                                       start_new_session=True)
        probe.launch = process
        probe.wait_until(lambda: probe.sim_time is not None and probe.path, 60, "/clock and the true pose")
        if STANDIN is not None:  # plays FAST-LIVO2. The launch starts the real bridge, which makes odom -> robot_base_link of it
            standin = REPO / "bench/nodes/fastlivo_standin"
            helpers.append(fastlivo.start_helper(
                [sys.executable, f"{standin}.py", "--ros-args", "--params-file", f"{standin}.yaml", "-p", "use_sim_time:=true",
                 "-p", f"profile:={STANDIN}", "-p", f"drift_period_s:={WANDER_S or 20.0}"], "park_reach_standin.log", helper_logs))
        with touch_path.open("w") as out:
            touch = subprocess.Popen(["ign", "topic", "-e", "--json-output", "-t", ps.TOUCH_TOPIC], stdout=out,
                                     stderr=subprocess.DEVNULL, start_new_session=True)
        if on_start:
            watch = subprocess.Popen(shlex.split(on_start), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                     start_new_session=True)
        if rule == "arm":
            replay_steps(probe, scene, name, row)
        else:
            run_steps(probe, scene, rule, name, row)
        row["ok"] = "yes"
    except Stopped as stop:
        row["stopped_at"] = str(stop)
    except AssertionError as error:
        row["stopped_at"] = f"ERROR {error}"
    finally:
        for started in (watch, touch, *helpers, process):
            if started is not None:
                nav.drive.stop_process(started)
    for log in helper_logs:
        log.close()
    refused = [line for line in log_path.read_text(errors="replace").splitlines() if "REFUSED" in line]
    if refused:  # a launch guard, not a result: no row
        print(refused[0][:300], flush=True)
        return REFUSED
    if probe.path:
        driven = probe.path[:probe.parked]  # a later contact is the arm's push, which push_cm catches
        gap, row["closest_to"] = min((clearance(outline, p, shape), thing) for p in driven[::5] + driven[-1:]
                                     for thing, shape in world_shapes(world).items())
        row["closest_m"] = f"{gap:.3f}"
        if gap <= 0:
            row.update(ok="no", stopped_at=f"HIT {row['closest_to']}. {row['stopped_at']}")
    if probe.track:
        with (OUT / f"{name}_track.csv").open("w", newline="") as f:
            out = csv.writer(f)
            out.writerow("sim_s true_x true_y true_yaw map_x map_y map_yaw fix_x fix_y fix_yaw scan_ahead".split())
            out.writerows([f"{v:.4f}" for v in row_] for row_ in probe.track)
    found = ps.touches(touch_path.read_text().splitlines(), probe.stages) if touch_path.exists() else []
    row["touched"] = "; ".join(f"{t.thing} by {t.part} during {t.stage}, {t.depth_mm:.1f} mm" for t in found)
    for t in found:
        print("TOUCH", *t, flush=True)
    bad = ps.unwanted(found)
    if bad and row["ok"] == "yes":
        row.update(ok="no", stopped_at=f"reach: touched {bad[0].thing} during {bad[0].stage}")
    results = OUT / "results.csv"
    new = not results.exists()
    with results.open("a", newline="") as f:
        writer = csv.DictWriter(f, FIELDS)
        if new:
            writer.writeheader()
        writer.writerow(row)
    print(("PASS " if row["ok"] == "yes" else "FAIL ") + ", ".join(f"{k} {v}" for k, v in row.items() if v != ""), flush=True)
    if row["ok"] == "yes":
        return 0
    return NEVER_DROVE if row["stopped_at"].startswith("ERROR") and not row["goal_x"] else 1


def main():
    if sys.flags.optimize:
        raise RuntimeError("REFUSED: Python optimization disables test assertions")
    if shutil.which("ign") is None:
        print("SKIP: ign (Gazebo Fortress) is not on PATH")
        sys.exit(3)
    if os.environ.get("ROS_DOMAIN_ID") != "131" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("REFUSED: needs ROS_DOMAIN_ID=131 ROS_LOCALHOST_ONLY=1")
    args, on_start = sys.argv[1:], ""
    if "--on-start" in args:
        i = args.index("--on-start")
        on_start = args[i + 1]
        del args[i:i + 2]
    if args[:1] == ["--child"]:
        code = one_run(args[1], int(args[2]), on_start)
        sys.stdout.flush()
        os._exit(code)  # no rclpy.shutdown(): it locked up on 2026-12-23 after a finished run
    names = [f"{s}:{r}" for s in ps.SCENES for r in ("picker", "nearest")] if args == ["all"] else args or ["plain:picker"]
    for name in names:
        scene, _, rule = name.partition(":")
        try:
            ps.room(scene)
        except KeyError:
            rule = None
        if rule not in ("picker", "picker_both", "nearest", "time", "arm"):
            raise SystemExit(f"unknown run {name!r}: scenes {', '.join(ps.SCENES)}, or KIND-SEED of bench/parking_compare.py, rules picker, picker_both, nearest, time and arm (a replay from PARK_REACH_STOP)")
    failed = []
    for name in names:
        for attempt in ("1", "2"):  # Nav2 sometimes never starts (T3.6). Only a run that never drove is tried again.
            # One process each: ROS connections pile up in a long-lived one and it froze once (T12.6).
            child = subprocess.Popen([sys.executable, __file__, "--child", name, attempt] + (["--on-start", on_start] if on_start else []))
            try:
                code = child.wait(600)
            except subprocess.TimeoutExpired:
                raise SystemExit(f"STOPPED: {name} froze, left as it is for a look (pid {child.pid})")
            time.sleep(2)
            if code == REFUSED:
                raise SystemExit(f"STOPPED at {name}: the simulation refused to start, see the line above")
            if code != NEVER_DROVE:
                break
        if code:
            failed.append(name)
    print(f"{len(names) - len(failed)} of {len(names)} runs reached the box", flush=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
