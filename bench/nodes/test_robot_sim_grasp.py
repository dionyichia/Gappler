"""L4 (box only): the grasp world (T0.25j). Domain 131, simulation only. No state machine.

  a  the box rests on the table and the wrist camera at home sees it at the expected depth
  b  MoveIt moves the arm to home and onto the box, and the MTC execute action exists
  c  gripper stand-in: a close away from the box attaches nothing, a close at the box attaches it,
     it rises with the arm, and open releases it. Driven from here with MoveIt.
  d  the dummy mask gives a centroid that is fresh on the sim clock
"""
import math
import os
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

try:
    import numpy as np
    from scipy.spatial.transform import Rotation
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from geometry_msgs.msg import Pose, PointStamped
    from moveit_msgs.action import ExecuteTrajectory
    from moveit_msgs.msg import CollisionObject, PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
    from moveit_task_constructor_msgs.action import ExecuteTaskSolution
    from rm_ros_interfaces.msg import Gripperpick, Gripperset
    from sensor_msgs.msg import CameraInfo, Image
    from shape_msgs.msg import SolidPrimitive
    from tf2_msgs.msg import TFMessage
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_arm import REPO, JOINTS, ArmProbe, move_to, run  # exits 3 if the arm build is missing
from test_robot_sim_drive import stop_process
import yaml

sys.path.insert(0, str(REPO / "shared"))
from gappler_common import config  # noqa: E402

LOG = REPO / "log/robot_sim_grasp.log"
FRAME = "camera_color_optical_frame"
TOPICS = config()["topics"]
GRASP = config("grasp", "grasp_state_machine")
HOME = GRASP["home_joints_rad"]
TABLE_TOP = config()["geometry"]["arm_mount"]["xyz_m"][2] + GRASP["table_top_z_m"]  # above the floor
STANDIN = yaml.safe_load((REPO / "nav/robot_sim/config/sim_config.yaml").read_text())["gripper_standin"]
SIZE = np.array(STANDIN["size_m_box"])
_TABLE = ET.parse(REPO / "nav/robot_sim/worlds/grasp.sdf").getroot().find("world/model[@name='table']")
_TOP = _TABLE.find("link/collision[@name='top']")
# the table top's centre (world) and size, from the world file so the two cannot drift
TABLE_CENTRE = np.array([float(v) for v in _TABLE.findtext("pose").split()][:3]) \
    + [float(v) for v in _TOP.findtext("pose").split()][:3]
TABLE_SIZE = [float(v) for v in _TOP.findtext("geometry/box/size").split()]

# How this test reaches for the box. The state machine does not use these.
APPROACH = np.array([-1.0, 0.0, -1.0]) / math.sqrt(2)  # in base_link: from the camera side, 45 deg down
SHORT_M = 0.03        # grasp_frame stops this far before the box centre, so the gripper base clears the box
PREGRASP_M = 0.10     # straight-in distance
LIFT_M = 0.10
GRASP_FRAME_M = 0.1475  # Link6 -> grasp_frame along the tool axis (rm_65_w_gripper.urdf.xacro)


def matrix(transform):
    t, q = transform.translation, transform.rotation
    m = np.eye(4)
    m[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    m[:3, 3] = t.x, t.y, t.z
    return m


class GraspProbe(ArmProbe):
    def __init__(self):
        super().__init__()
        self.models = {}
        self.colour = self.depth = self.info = None
        n = self.node
        n.create_subscription(TFMessage, "/sim/ground_truth/poses", self.on_models, 10)
        n.create_subscription(Image, TOPICS["wrist_camera_color"], lambda m: setattr(self, "colour", m),
                              qos_profile_sensor_data)
        n.create_subscription(Image, TOPICS["wrist_camera_aligned_depth"], lambda m: setattr(self, "depth", m),
                              qos_profile_sensor_data)
        n.create_subscription(CameraInfo, TOPICS["wrist_camera_info"], lambda m: setattr(self, "info", m),
                              qos_profile_sensor_data)
        self.pick = n.create_publisher(Gripperpick, TOPICS["rm_driver_set_gripper_pick_on_cmd"], 10)
        self.position = n.create_publisher(Gripperset, TOPICS["rm_driver_set_gripper_position_cmd"], 10)
        self.scene = n.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.ik = n.create_client(GetPositionIK, "/compute_ik")
        self.cartesian = n.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.execute = ActionClient(n, ExecuteTrajectory, "/execute_trajectory")

    def on_models(self, msg):
        for t in msg.transforms:
            if t.child_frame_id in ("grasp_box", "second_box", "gappler"):
                self.models[t.child_frame_id] = t.transform

    # ---- true poses, as 4x4 matrices in the world ----
    def tf_matrix(self, parent, child):
        self.wait_until(lambda: self.tf.can_transform(parent, child, Time()), 30, f"TF {parent} -> {child}")
        return matrix(self.tf.lookup_transform(parent, child, Time()).transform)

    def world_from(self, frame):
        self.wait_until(lambda: "gappler" in self.models, 30, "the true robot pose")
        return matrix(self.models["gappler"]) @ self.tf_matrix("robot_base_link", frame)

    def box(self):
        self.wait_until(lambda: "grasp_box" in self.models, 30, "the true box pose")
        return matrix(self.models["grasp_box"])

    def box_in_base_link(self):
        return np.linalg.inv(self.world_from("base_link")) @ self.box()

    # ---- arm ----
    def call(self, client, request, what):
        assert client.wait_for_service(timeout_sec=60), f"{what} not available"
        future = client.call_async(request)
        self.wait_until(future.done, 60, what)
        return future.result()

    def add_table(self):
        """The table in MoveIt's scene, in base_link, so plans go over it."""
        inverse = np.linalg.inv(self.world_from("base_link"))
        x, y, z, _ = inverse @ [*TABLE_CENTRE, 1.0]
        table = CollisionObject(id="sim_table", operation=CollisionObject.ADD)
        table.header.frame_id = "base_link"
        table.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=TABLE_SIZE)]
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
        pose.orientation.w = 1.0
        table.primitive_poses = [pose]
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [table]
        assert self.call(self.scene, ApplyPlanningScene.Request(scene=scene), "/apply_planning_scene").success

    def link6_pose(self, grasp_point, closing_sign):
        """Link6 for a grasp at grasp_point (base_link), tool along APPROACH, jaws horizontal."""
        x = np.array([0.0, closing_sign, 0.0])
        rotation = Rotation.from_matrix(np.column_stack([x, np.cross(APPROACH, x), APPROACH]))
        pose = Pose()
        p = grasp_point - GRASP_FRAME_M * APPROACH
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in p)
        q = rotation.as_quat()
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = (float(v) for v in q)
        return pose

    def joints_for(self, pose):
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name, ik.ik_link_name, ik.avoid_collisions = "rm_group", "Link6", True
        ik.robot_state.joint_state.name = JOINTS
        ik.robot_state.joint_state.position = [float(v) for v in HOME]
        ik.pose_stamped.header.frame_id = "base_link"
        ik.pose_stamped.pose = pose
        ik.timeout.sec = 2
        response = self.call(self.ik, request, "/compute_ik")
        if response.error_code.val != 1:
            return None
        found = dict(zip(response.solution.joint_state.name, response.solution.joint_state.position))
        return [found[j] for j in JOINTS]

    def straight_to(self, pose):
        """A straight line for Link6 to pose, executed."""
        request = GetCartesianPath.Request(group_name="rm_group", link_name="Link6", waypoints=[pose],
                                           max_step=0.005, avoid_collisions=True)
        request.header.frame_id = "base_link"
        path = self.call(self.cartesian, request, "/compute_cartesian_path")
        assert path.fraction > 0.99, f"straight line only {path.fraction:.2f} planned"
        assert self.execute.wait_for_server(timeout_sec=60), "/execute_trajectory not available"
        sent = self.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=path.solution))
        self.wait_until(sent.done, 30, "the trajectory to be accepted")
        result = sent.result().get_result_async()
        self.wait_until(result.done, 120, "the trajectory to finish")
        code = result.result().result.error_code.val
        assert code == 1, f"execute error code {code}"
        self.spin_sim(1.0)

    def gripper(self, publisher, message):
        self.wait_until(lambda: publisher.get_subscription_count() > 0, 30, "the gripper stand-in")
        publisher.publish(message)
        self.spin_sim(2.0)

    def fresh(self, attr):
        setattr(self, attr, None)
        self.wait_until(lambda: getattr(self, attr) is not None, 30, f"a new {attr} image")
        return getattr(self, attr)


def ray_box_depth(probe, u, v):
    """Depth of pixel (u, v) where its ray first meets the true box, or None."""
    camera = probe.world_from(FRAME)
    k = probe.info.k
    ray = camera[:3, :3] @ [(u - k[2]) / k[0], (v - k[5]) / k[4], 1.0]  # optical z = 1, so t is the depth
    box = probe.box()
    origin = box[:3, :3].T @ (camera[:3, 3] - box[:3, 3])
    direction = box[:3, :3].T @ ray
    with np.errstate(divide="ignore"):
        t1, t2 = (-SIZE / 2 - origin) / direction, (SIZE / 2 - origin) / direction
    near, far = np.minimum(t1, t2).max(), np.maximum(t1, t2).min()
    return float(near) if near <= far else None


def box_pixel(probe):
    """The pixel the box's centre projects to."""
    p = np.linalg.inv(probe.world_from(FRAME)) @ probe.box()[:, 3]
    k = probe.info.k
    return round(k[0] * p[0] / p[2] + k[2]), round(k[4] * p[1] / p[2] + k[5]), float(np.linalg.norm(p[:3]))


def test_box_rests_on_table(probe):
    probe.spin_sim(5.0)
    first = probe.box()[:3, 3].copy()
    probe.spin_sim(2.0)
    at = probe.box()[:3, 3]
    robot = probe.models["gappler"].translation
    assert abs(at[2] - (TABLE_TOP + SIZE[2] / 2)) <= 0.005, f"box centre at z {at[2]:.3f}"
    assert np.linalg.norm(at - first) <= 0.002, f"box still moving: {first} then {at}"
    assert math.hypot(robot.x, robot.y) <= 0.02, f"the robot was pushed to ({robot.x:.3f}, {robot.y:.3f})"
    print(f"PASS a1 box rests on the table: centre {np.round(at, 3).tolist()} m (table top {TABLE_TOP:.3f}), "
          f"robot at ({robot.x:.3f}, {robot.y:.3f})", flush=True)


def test_camera_sees_box_from_home(probe):
    move_to(probe, HOME)
    probe.spin_sim(2.0)
    probe.wait_until(lambda: probe.info is not None, 30, "camera_info")
    depth_msg, colour = probe.fresh("depth"), probe.fresh("colour")
    depth = np.frombuffer(bytes(depth_msg.data), np.uint16).reshape(depth_msg.height, depth_msg.width) * 0.001
    rgb = np.frombuffer(bytes(colour.data), np.uint8).reshape(colour.height, colour.width, 3)
    np.savez_compressed(REPO / "log/robot_sim_grasp_home.npz", rgb=rgb, depth=depth)
    u, v, distance = box_pixel(probe)
    assert 0 <= u < 640 and 0 <= v < 480, f"box centre projects outside the image: {(u, v)}"
    want, got = ray_box_depth(probe, u, v), float(depth[v, u])
    assert want and abs(got - want) <= 0.015, f"pixel {(u, v)}: depth {got:.3f} m, expected {want}"
    r, g, b = (int(x) for x in rgb[v, u])
    assert r > b, f"pixel {(u, v)} is not cardboard coloured: {(r, g, b)}"
    print(f"PASS a2 wrist camera at home: box centre at pixel {(u, v)}, {distance:.3f} m away, "
          f"surface depth {got:.3f} m (expected {want:.3f}), colour {(r, g, b)}", flush=True)


def test_moveit_reaches_the_box(probe):
    mtc = ActionClient(probe.node, ExecuteTaskSolution, "/execute_task_solution")
    assert mtc.wait_for_server(timeout_sec=30), "no /execute_task_solution action server"
    print("PASS b1 /execute_task_solution action server is up", flush=True)
    probe.add_table()
    centre = probe.box_in_base_link()[:3, 3]
    for sign in (1.0, -1.0):
        probe.grasp_at = centre - SHORT_M * APPROACH
        probe.grasp_pose = probe.link6_pose(probe.grasp_at, sign)
        pre = probe.link6_pose(probe.grasp_at - PREGRASP_M * APPROACH, sign)
        joints = probe.joints_for(pre)
        if joints:
            probe.pre_joints, probe.sign = joints, sign
            break
    else:
        raise AssertionError(f"no IK for the pre-grasp at the box, centre {np.round(centre, 3).tolist()}")


def test_gripper_standin(probe):
    probe.spin_sim(5.0)  # the stand-in releases for its first 3 s
    start = probe.box()[:3, 3].copy()
    move_to(probe, HOME)
    probe.gripper(probe.pick, Gripperpick(speed=200, force=150, block=False))  # close far from the box
    move_to(probe, probe.pre_joints)
    assert np.linalg.norm(probe.box()[:3, 3] - start) <= 0.005, \
        f"the box moved after a close away from it: {start} -> {probe.box()[:3, 3]}"
    print("PASS c1 close away from the box attaches nothing, box stayed put", flush=True)

    probe.gripper(probe.position, Gripperset(position=1000, block=False))
    probe.straight_to(probe.grasp_pose)
    moved = np.linalg.norm(probe.box()[:3, 3] - start)
    assert moved <= 0.01, f"the open gripper pushed the box {moved:.3f} m on the way in"
    reached = np.linalg.norm(probe.tf_matrix("base_link", "grasp_frame")[:3, 3] - probe.grasp_at)
    assert reached <= 0.01, f"grasp_frame {reached:.3f} m from the target"
    print(f"PASS b2 MoveIt reached home, pre-grasp and the box: grasp_frame {reached * 1000:.1f} mm from target",
          flush=True)

    probe.gripper(probe.pick, Gripperpick(speed=200, force=150, block=False))
    up = probe.link6_pose(probe.grasp_at + [0.0, 0.0, LIFT_M], probe.sign)
    probe.straight_to(up)
    lifted = probe.box()[:3, 3].copy()
    assert lifted[2] - start[2] >= 0.07, f"box rose only {lifted[2] - start[2]:.3f} m with a {LIFT_M} m lift"
    print(f"PASS c2 close at the box attaches it: box rose {lifted[2] - start[2]:.3f} m with the arm", flush=True)

    probe.gripper(probe.position, Gripperset(position=1000, block=False))
    probe.spin_sim(2.0)
    dropped = probe.box()[:3, 3]
    assert lifted[2] - dropped[2] >= 0.05, f"box did not fall on open: z {lifted[2]:.3f} -> {dropped[2]:.3f}"
    print(f"PASS c3 open releases it: box fell {lifted[2] - dropped[2]:.3f} m", flush=True)


def test_dummy_mask_under_sim_time(probe):
    move_to(probe, HOME)
    got = []
    probe.node.create_subscription(PointStamped, TOPICS["object_centroid_2d"], got.append, 10)
    with (REPO / "log/robot_sim_grasp_dummy.log").open("w") as log:
        process = subprocess.Popen([sys.executable, str(REPO / "grasp/tools/dummy_mask_publisher.py"),
                                    "--ros-args", "-p", "use_sim_time:=true"],
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            probe.wait_until(lambda: len(got) >= 5, 60, "centroids from the dummy mask")
        finally:
            stop_process(process)
    stamp = got[-1].header.stamp
    age = probe.sim_time - (stamp.sec + stamp.nanosec * 1e-9)
    limit = GRASP["centroid_max_age_s"]
    assert -0.5 <= age < limit, f"centroid age {age:.2f} s on the sim clock (limit {limit})"
    print(f"PASS d dummy mask centroid is fresh on sim time: age {age:.3f} s (limit {limit} s), "
          f"depth {got[-1].point.z:.3f} m", flush=True)


if __name__ == "__main__":
    run(GraspProbe, LOG, [test_box_rests_on_table, test_camera_sees_box_from_home, test_moveit_reaches_the_box,
                          test_gripper_standin, test_dummy_mask_under_sim_time], world="grasp")
