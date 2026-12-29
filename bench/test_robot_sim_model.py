"""L0: the simulated base's robot description (T0.25a). Parses the xacro as plain XML, runs nothing."""
import importlib.util
import math
from pathlib import Path
import re
import sys
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[1]
XACRO = REPO / "nav/robot_sim/urdf/gappler_robot.urdf.xacro"
SIM_CONFIG = REPO / "nav/robot_sim/config/sim_config.yaml"
NS = "{http://www.ros.org/wiki/xacro}"
HAS_YAML = importlib.util.find_spec("yaml") is not None
CASTERS = ("frc_Link", "flc_Link", "brc_Link", "blc_Link")
FRAME = ("cage_post_front_left", "cage_post_front_right", "cage_post_rear_left", "cage_post_rear_right",
         "middle_plate", "top_plate", "battery_box", "computer_box", "post_left", "post_right",
         "rail_bottom_left", "rail_bottom_right", "rail_top_left", "rail_top_right",
         "arm_post", "rear_post_left", "rear_post_right", "cross_beam", "middle_beam_left", "middle_beam_right",
         "deck_beam_front", "deck_beam_rear", "deck_beam_centre")
LINKS = ("robot_base_link", "lw_Link", "rw_link", "livox_frame") + CASTERS + FRAME
LIVE_CONFIG = REPO / "docs/sherman_docs/tools/fastlivo/live/config"
VISUAL_YAML = LIVE_CONFIG / "t35c_stationary02_20261019_visual.yaml"
REAL_CAMERA_YAML = LIVE_CONFIG / "t35c_stationary02_20261019_camera.yaml"
SIM_CAMERA_YAML = LIVE_CONFIG / "t025i_sim_camera.yaml"
SIM_VISUAL_YAML = LIVE_CONFIG / "t025i_sim_visual.yaml"
GLOBAL_CONFIG = REPO / "shared/global_config.yaml"
# Colour lens from the D455's bottom screw, metres: realsense2_description _d455.urdf.xacro
# (mount_from_center 0.0158, depth_py 0.0475 plus depth_to_color -0.059, half of the 0.029 height).
D455_SCREW_TO_COLOUR_M = (0.0158, -0.0115, 0.0145)
MOUNT_TOLERANCE_M = 0.01  # the calibration and the measured mount are separate measurements, 5 mm apart in x
VENDOR_MESHES = ("base_link", "up_link", "frontback_Link", "print_Link", "plus_Link", "logo_link", "parts_Link")


def load_frame_parts():
    spec = importlib.util.spec_from_file_location("frame_parts", REPO / "nav/robot_sim/launch/frame_parts.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


ARM_XACRO = REPO / "nav/robot_sim/urdf/sim_arm.urdf.xacro"


def bridge_entry(ros_topic):
    entries = (REPO / "nav/robot_sim/config/bridge.yaml").read_text().split("- ros_topic_name:")
    return next((e for e in entries if e.split()[:1] == [ros_topic]), "")


class RobotModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = ET.parse(XACRO).getroot()
        cls.links = {link.get("name"): link for link in cls.robot.findall("link")}
        cls.joints = {joint.get("name"): joint for joint in cls.robot.findall("joint")}

    def test_mounts_come_from_args(self):
        joint = next(j for j in self.joints.values() if j.find("child").get("link") == "livox_frame")
        origin = joint.find("origin")
        self.assertEqual((origin.get("xyz"), origin.get("rpy")), ("$(arg lidar_xyz)", "$(arg lidar_rpy)"))

    def test_vendor_model_not_included(self):
        for include in self.robot.iter(NS + "include"):
            self.assertNotIn("model.urdf", include.get("filename"))
        meshes = [mesh.get("filename") for mesh in self.robot.iter("mesh")]
        self.assertEqual(sorted(meshes),
                         sorted(f"package://xpkg_urdf_echo_plus/meshes/{name}.STL" for name in VENDOR_MESHES))

    def test_expected_links(self):
        self.assertLessEqual(set(LINKS) - set(FRAME), set(self.links))  # frame links come from macro calls
        for name, joint in self.joints.items():
            if name in ("lw_Joint", "rw_Joint"):
                self.assertEqual(joint.get("type"), "continuous", name)
                self.assertEqual(joint.find("axis").get("xyz"), "0 1 0", name)
            else:
                self.assertEqual(joint.get("type"), "fixed", name)
        self.assertLessEqual({"lw_Joint", "rw_Joint"}, set(self.joints))

    def test_every_physical_link_has_inertia(self):
        for name, link in self.links.items():
            if name in {"livox_frame", "livox_imu", "base_d455_link", "base_d455_color_optical_frame"}:  # sensor frames, no mass
                continue
            with self.subTest(link=name):
                mass = link.find("inertial/mass")
                self.assertIsNotNone(mass)
                value = mass.get("value")
                if value.startswith("${"):
                    self.assertTrue(value[2:-1].strip())
                else:
                    self.assertGreater(float(value), 0)

    def test_wheel_tf_topic_is_switchable_and_not_bridged_by_name(self):
        # fastlivo mode renames DiffDrive's gz tf topic; bridge.yaml keeps bridging gz /tf only.
        self.assertIn("odom_tf_topic", [a.get("name") for a in self.robot.iter(NS + "arg")])
        self.assertEqual([t.text for t in self.robot.iter("tf_topic")], ["$(arg odom_tf_topic)"])
        bridge = (REPO / "nav/robot_sim/config/bridge.yaml").read_text()
        self.assertIn("gz_topic_name: /tf\n", bridge)
        self.assertNotIn("wheel_tf_unused", bridge)

    def test_imu_frame_sits_on_the_lidar_frame(self):
        self.assertIn("livox_imu", self.links)
        joint = next(j for j in self.joints.values() if j.find("child").get("link") == "livox_imu")
        self.assertEqual(joint.get("type"), "fixed")
        self.assertEqual(joint.find("parent").get("link"), "livox_frame")
        origin = joint.find("origin")
        self.assertEqual((origin.get("xyz"), origin.get("rpy")), ("$(arg imu_xyz)", "0 0 0"))
        args = [a.get("name") for a in self.robot.iter(NS + "arg")]
        self.assertIn("imu_xyz", args)
        self.assertIn("imu_hz", args)

    def test_imu_sensor_reads_its_settings_from_args(self):
        block = next(g for g in self.robot.findall("gazebo") if g.get("reference") == "livox_imu")
        sensor = block.find("sensor")
        self.assertEqual(sensor.get("type"), "imu")
        self.assertEqual(sensor.findtext("topic"), "imu")
        self.assertEqual(sensor.findtext("update_rate"), "$(arg imu_hz)")
        self.assertEqual(sensor.findtext("ignition_frame_id"), "livox_frame")  # the real driver stamps livox_frame

    def test_imu_is_bridged_and_every_world_runs_the_imu_system(self):
        entries = (REPO / "nav/robot_sim/config/bridge.yaml").read_text().split("- ros_topic_name:")
        imu = next((e for e in entries if e.split()[:1] == ["/livox/imu"]), "")
        self.assertIn("gz_topic_name: imu\n", imu)
        self.assertIn("ros_type_name: sensor_msgs/msg/Imu", imu)
        self.assertIn("gz_type_name: ignition.msgs.IMU", imu)
        self.assertIn("direction: GZ_TO_ROS", imu)
        worlds = sorted((REPO / "nav/robot_sim/worlds").glob("*.sdf"))
        self.assertEqual(len(worlds), 5)
        worlds += sorted((REPO / "nav/robot_sim/worlds/homes").glob("*.sdf"))  # the unseen homes, T0.25n
        for world in worlds:
            with self.subTest(world=world.name):
                self.assertIn("ignition-gazebo-imu-system", world.read_text())

    def test_every_world_is_named_room(self):
        # bridge.yaml reads /world/room/...: under another name the true pose and the joint states never arrive.
        for world in sorted((REPO / "nav/robot_sim/worlds").rglob("*.sdf")):
            with self.subTest(world=world.name):
                self.assertIn('<world name="room"', world.read_text())

    def test_sensor_bodies_are_drawn_without_collision(self):
        # Inside the sensors' 0.1 m near clip, so they never block their own sensor.
        for name in ("livox_frame", "base_d455_link"):
            with self.subTest(link=name):
                self.assertIsNotNone(self.links[name].find("visual/geometry/box"))
                self.assertIsNone(self.links[name].find("collision"))

    def test_frame_parts_come_from_args(self):
        calls = {call.get("name"): call.get("spec") for call in self.robot.iter(NS + "frame_box")}
        self.assertEqual(calls, {name: f"$(arg {name})" for name in FRAME})

def numbers_after(text, key):
    """The list of floats after `key: [..]` in a yaml text (stdlib, no PyYAML on the Mac)."""
    found = re.search(rf"^\s*{re.escape(key)}:\s*\[([^\]]*)\]", text, re.M)
    return [float(v) for v in found.group(1).split(",")]


def scalar(text, key):
    return float(re.search(rf"^\s*{re.escape(key)}:\s*([-0-9.eE+]+)", text, re.M).group(1))


def camera_section():
    """The sim_config.yaml camera: section as {key: float or list of floats}, read with re."""
    body = re.search(r"^camera:.*?\n((?:  .*\n|\s*\n)+)", SIM_CONFIG.read_text(), re.M).group(1)
    out = {}
    for key, value in re.findall(r"^  (\w+):\s*([^#\n]*)", body, re.M):
        value = value.strip()
        out[key] = [float(v) for v in value[1:-1].split(",")] if value.startswith("[") else float(value)
    return out


def rcl_pcl():
    text = VISUAL_YAML.read_text()
    rcl = numbers_after(text, "extrin_calib.Rcl")
    return [rcl[0:3], rcl[3:6], rcl[6:9]], numbers_after(text, "extrin_calib.Pcl")


def optical_rotation():
    """Matrix of rpy (-pi/2, 0, -pi/2) = Rz(yaw) Ry(pitch) Rx(roll): optical coordinates to base_d455_link coordinates."""
    roll, pitch, yaw = -math.pi / 2, 0.0, -math.pi / 2
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


class CameraTests(unittest.TestCase):
    """The simulated base colour camera sits where FAST-LIVO2's visual config says the real one does."""

    @classmethod
    def setUpClass(cls):
        cls.robot = ET.parse(XACRO).getroot()
        cls.joints = {joint.get("name"): joint for joint in cls.robot.findall("joint")}
        cls.camera = camera_section()

    def test_frames_and_joints(self):
        links = {link.get("name") for link in self.robot.findall("link")}
        self.assertLessEqual({"base_d455_link", "base_d455_color_optical_frame"}, links)
        mount, optical = self.joints["base_d455_joint"], self.joints["base_d455_optical_joint"]
        for joint, parent, child, xyz, rpy in (
                (mount, "livox_frame", "base_d455_link", "$(arg camera_xyz)", "0 0 0"),
                (optical, "base_d455_link", "base_d455_color_optical_frame", "0 0 0", "${-pi/2} 0 ${-pi/2}")):
            self.assertEqual(joint.get("type"), "fixed")
            self.assertEqual((joint.find("parent").get("link"), joint.find("child").get("link")), (parent, child))
            self.assertEqual((joint.find("origin").get("xyz"), joint.find("origin").get("rpy")), (xyz, rpy))

    def test_sensor_block(self):
        block = next(g for g in self.robot.findall("gazebo") if g.get("reference") == "base_d455_link")
        sensor = block.find("sensor")
        self.assertEqual((sensor.get("type"), sensor.findtext("topic")), ("camera", "camera"))
        self.assertEqual(sensor.findtext("ignition_frame_id"), "base_d455_color_optical_frame")
        self.assertEqual(sensor.findtext("update_rate"), "$(arg camera_hz)")
        cam = sensor.find("camera")
        self.assertEqual(cam.findtext("horizontal_fov"), "$(arg camera_hfov)")
        self.assertEqual(cam.findtext("image/format"), "R8G8B8")
        for tag, arg in (("image/width", "width"), ("image/height", "height"), ("clip/near", "near"),
                         ("clip/far", "far"), ("lens/intrinsics/fx", "fx"), ("lens/intrinsics/fy", "fy"),
                         ("lens/intrinsics/cx", "cx"), ("lens/intrinsics/cy", "cy")):
            self.assertEqual(cam.findtext(tag), f"$(arg camera_{arg})", tag)
        self.assertEqual(cam.findtext("lens/intrinsics/s"), "0")
        args = [a.get("name") for a in self.robot.iter(NS + "arg")]
        for name in ("xyz", "hz", "width", "height", "fx", "fy", "cx", "cy", "near", "far", "hfov"):
            self.assertIn(f"camera_{name}", args)

    def test_position_is_minus_rcl_transpose_pcl(self):
        rcl, pcl = rcl_pcl()
        expected = [-sum(rcl[row][col] * pcl[row] for row in range(3)) for col in range(3)]
        for got, want in zip(self.camera["position_in_lidar_m"], expected):
            self.assertAlmostEqual(got, want, delta=1e-6)

    def test_position_agrees_with_the_measured_mount(self):
        """The calibrated lens position, seen from robot_base_link, is where global_config.yaml puts the D455."""
        text = GLOBAL_CONFIG.read_text()

        def mount_xyz(name):
            values = re.search(rf'^\s*{name}: \{{.*?"xyz_m": \[([^\]]*)\], "rpy_rad": \[([^\]]*)\]', text, re.M).groups()
            xyz, rpy = ([float(v) for v in value.split(",")] for value in values)
            self.assertEqual(rpy, [0.0, 0.0, 0.0], f"{name} is rotated, this check only adds offsets")
            return xyz

        measured = [a + b for a, b in zip(mount_xyz("d455_bottom_screw"), D455_SCREW_TO_COLOUR_M)]
        simulated = [a + b for a, b in zip(mount_xyz("lidar_mount"), self.camera["position_in_lidar_m"])]
        for axis, got, want in zip("xyz", simulated, measured):
            self.assertAlmostEqual(got, want, delta=MOUNT_TOLERANCE_M, msg=axis)

    def test_optical_rotation_equals_rcl(self):
        rcl, _ = rcl_pcl()
        optical = optical_rotation()  # optical -> base_d455_link; livox_frame has no rotation to base_d455_link
        for row in range(3):
            for col in range(3):
                self.assertAlmostEqual(optical[col][row], rcl[row][col], delta=1e-9)  # transpose = LiDAR -> optical

    def test_intrinsics_equal_both_camera_yamls(self):
        for path in (REAL_CAMERA_YAML, SIM_CAMERA_YAML):
            text = path.read_text()
            keys = ["width", "height", "fx", "fy"] + (["cx", "cy"] if path is SIM_CAMERA_YAML else [])
            for name in keys:  # the lens centre differs from the real camera on purpose, see the next test
                self.assertEqual(scalar(text, f"cam_{name}"), self.camera[name], f"{path.name} {name}")

    def test_lens_centre_is_the_image_centre(self):
        """Gazebo's depth camera ignores cx and cy, so any other centre puts depth beside its colour pixel."""
        self.assertEqual((self.camera["cx"], self.camera["cy"]), (self.camera["width"] / 2, self.camera["height"] / 2))

    def test_bridge_carries_the_fastlivo_topics(self):
        img_topic = re.search(r'^\s*common\.img_topic:\s*"([^"]+)"', SIM_VISUAL_YAML.read_text(), re.M).group(1)
        entries = (REPO / "nav/robot_sim/config/bridge.yaml").read_text().split("- ros_topic_name:")
        image = next((e for e in entries if e.split()[:1] == [img_topic]), "")
        self.assertEqual(img_topic, "/base_camera/base_d455/color/image_raw")
        for text, gz, ros, gz_type in ((image, "camera", "sensor_msgs/msg/Image", "ignition.msgs.Image"),
                                       (next((e for e in entries if e.split()[:1] == [img_topic.rsplit("/", 1)[0] + "/camera_info"]), ""),
                                        "camera_info", "sensor_msgs/msg/CameraInfo", "ignition.msgs.CameraInfo")):
            self.assertIn(f"gz_topic_name: {gz}\n", text)
            self.assertIn(f"ros_type_name: {ros}", text)
            self.assertIn(f"gz_type_name: {gz_type}", text)
            self.assertIn("direction: GZ_TO_ROS", text)

    def test_sim_visual_config_differs_only_in_the_image_topic(self):
        real, sim = VISUAL_YAML.read_text(), SIM_VISUAL_YAML.read_text()
        self.assertEqual(real.replace('"/camera/camera/color/image_raw"',
                                      '"/base_camera/base_d455/color/image_raw"'), sim)

    def test_base_names_match_the_real_launch(self):
        child = re.search(r'd455_bottom_screw:.*?"child": "(\w+)_bottom_screw_frame"',
                          (REPO / "shared/global_config.yaml").read_text(), re.S).group(1)
        links = {link.get("name") for link in self.robot.findall("link")}
        self.assertLessEqual({f"{child}_link", f"{child}_color_optical_frame"}, links)
        self.assertIn(f"/base_camera/{child}/color/image_raw",
                      (REPO / "nav/robot_sim/config/bridge.yaml").read_text())

    def depth_and_colour(self):
        block = next(g for g in self.robot.findall("gazebo") if g.get("reference") == "base_d455_link")
        sensors = {s.get("name"): s for s in block.findall("sensor")}
        self.assertIn("base_depth_camera", sensors)
        return sensors["base_depth_camera"], sensors["base_camera"]

    def test_depth_sensor_matches_colour(self):
        depth, colour = self.depth_and_colour()
        self.assertEqual((depth.get("type"), depth.findtext("topic")), ("depth_camera", "depth_camera/image"))
        self.assertEqual(depth.findtext("ignition_frame_id"), "base_d455_color_optical_frame")
        self.assertEqual(depth.findtext("update_rate"), "$(arg camera_hz)")
        self.assertEqual(depth.findtext("always_on"), "true")
        self.assertEqual(depth.findtext("camera/image/format"), "R_FLOAT32")

        def shape(element):
            return (element.tag, (element.text or "").strip(), element.attrib,
                    [shape(child) for child in element if child.tag != "format"])

        self.assertEqual(shape(depth.find("camera")), shape(colour.find("camera")))

    def test_depth_info_topic_is_its_own(self):
        def info_topic(sensor):  # Gazebo replaces the last part of the image topic
            head, slash, _ = sensor.findtext("topic").rpartition("/")
            return head + slash + "camera_info"

        depth, colour = self.depth_and_colour()
        self.assertNotEqual(info_topic(depth), info_topic(colour))
        entry = bridge_entry("/base_camera/base_d455/aligned_depth_to_color/camera_info")
        self.assertIn(f"gz_topic_name: {info_topic(depth)}\n", entry)

    def test_bridge_carries_the_depth_topics(self):
        for name, gz, ros, gz_type in (
                ("image_raw", "depth_camera/image", "sensor_msgs/msg/Image", "ignition.msgs.Image"),
                ("camera_info", "depth_camera/camera_info", "sensor_msgs/msg/CameraInfo", "ignition.msgs.CameraInfo")):
            text = bridge_entry(f"/base_camera/base_d455/aligned_depth_to_color/{name}")
            self.assertIn(f"gz_topic_name: {gz}\n", text)
            self.assertIn(f"ros_type_name: {ros}\n", text)
            self.assertIn(f"gz_type_name: {gz_type}\n", text)
            self.assertIn("direction: GZ_TO_ROS", text)
            self.assertIn("lazy: true", text)


class ArmTests(unittest.TestCase):
    def test_wrist_camera_frames_and_sensor(self):
        robot = ET.parse(ARM_XACRO).getroot()
        links = {link.get("name") for link in robot.findall("link")}
        self.assertLessEqual({"camera_color_frame", "camera_color_optical_frame"}, links)
        types = [s.get("type") for s in robot.iter("sensor")]
        self.assertEqual(types, ["rgbd_camera"])

    def test_wrist_bridge_uses_the_real_topic_names(self):
        text = (REPO / "shared/global_config.yaml").read_text()
        topic = {k: re.search(rf'{k}: "([^"]+)"', text).group(1) for k in
                 ("wrist_camera_color", "wrist_camera_info", "wrist_camera_aligned_depth")}
        bridge = (REPO / "nav/robot_sim/config/bridge_wrist_camera.yaml").read_text()
        for name in (topic["wrist_camera_color"], topic["wrist_camera_info"], "/sim/wrist_camera/depth_m"):
            self.assertIn(f"- ros_topic_name: {name}\n", bridge)
        self.assertNotIn(topic["wrist_camera_aligned_depth"] + "\n", bridge)  # the converter publishes it
        self.assertIn(topic["wrist_camera_aligned_depth"],
                      (REPO / "nav/robot_sim/launch/robot_sim.launch.py").read_text())


    def test_arm_uses_gazebo_control_not_the_mock(self):
        text = ARM_XACRO.read_text()
        self.assertIn("gz_ros2_control/GazeboSimSystem", text)
        self.assertNotIn("mock_components", text)

    def test_sim_arm_x_is_sim_only(self):
        # The photo reading (0.10 m) is not taped yet, so it must not reach the real robot's TF.
        launch = (REPO / "nav/robot_sim/launch/robot_sim.launch.py").read_text()
        self.assertIn('settings["arm"]["mount_x_m"]', launch)
        self.assertNotIn("mount_x_m", GLOBAL_CONFIG.read_text())

    def test_arm_mount_comes_from_args(self):
        joint = next(j for j in ET.parse(ARM_XACRO).getroot().findall("joint")
                     if j.find("child").get("link") == "base_link")
        origin = joint.find("origin")
        self.assertEqual((origin.get("xyz"), origin.get("rpy")), ("$(arg arm_xyz)", "$(arg arm_rpy)"))


@unittest.skipUnless(HAS_YAML, "needs PyYAML (present on the lab box)")
class FrameTests(unittest.TestCase):
    """The frame boxes robot_sim.launch.py builds from sim_config.yaml and shared/global_config.yaml."""

    @classmethod
    def setUpClass(cls):
        import yaml

        sys.path.insert(0, str(REPO / "shared"))
        import gappler_common

        settings = yaml.safe_load(SIM_CONFIG.read_text())
        cls.geometry = gappler_common.config()["geometry"]
        cls.frame_parts = load_frame_parts()
        cls.chassis = settings["chassis"]
        cls.arm_x = settings["arm"]["mount_x_m"]
        cls.settings = settings
        cls.boxes = cls.frame_parts.frame_boxes(settings["frame"], settings["posts"], settings["chassis"],
                                                cls.geometry["arm_mount"]["xyz_m"][2])

    def test_every_part_is_a_real_box(self):
        self.assertEqual(set(self.boxes), set(FRAME))
        for name, box in self.boxes.items():
            with self.subTest(part=name):
                self.assertTrue(box[0] < box[1] and box[2] < box[3] and box[4] < box[5], box)
                self.assertGreater(box[6], 0)

    def test_arm_sits_on_top_plate(self):
        self.assertAlmostEqual(self.boxes["top_plate"][5], self.geometry["arm_mount"]["xyz_m"][2], delta=0.001)

    def test_arm_foot_is_on_the_plate(self):
        # Vendor mesh, arm turned by pi: the foot reaches 55 mm forward, 42 mm back and 55 mm to each side.
        plate = self.boxes["top_plate"]
        self.assertLessEqual(self.arm_x + 0.055, plate[1], "foot hangs over the plate's front edge")
        self.assertGreaterEqual(self.arm_x - 0.042, plate[0], "foot hangs over the plate's rear edge")
        self.assertGreaterEqual(plate[3], 0.055)

    def test_arm_post_stands_under_the_arm(self):
        post = self.boxes["arm_post"]
        self.assertTrue(post[0] < self.arm_x < post[1] and post[2] < 0 < post[3], post)
        self.assertAlmostEqual(post[5], self.boxes["top_plate"][4])

    def test_plates_rest_on_their_supports(self):
        for side in ("left", "right"):
            with self.subTest(side=side):
                self.assertAlmostEqual(self.boxes[f"middle_beam_{side}"][5], self.boxes["middle_plate"][4])
        for name in FRAME:
            if name.startswith("cage_post"):
                with self.subTest(post=name):
                    self.assertAlmostEqual(self.boxes[name][5], self.boxes["top_plate"][4])

    def test_cross_beam_joins_the_tall_posts(self):
        beam, left, right = (self.boxes[n] for n in ("cross_beam", "post_left", "post_right"))
        self.assertAlmostEqual(beam[2], right[3])
        self.assertAlmostEqual(beam[3], left[2])
        self.assertAlmostEqual(beam[4], self.boxes["rail_top_left"][5])

    def test_lidar_not_enclosed(self):
        # The Mid-360 body has a 0.033 m radius around livox_frame.
        lidar = tuple(self.geometry["lidar_mount"]["xyz_m"])
        for name, box in self.boxes.items():
            with self.subTest(part=name):
                if name.startswith("deck_beam"):  # they pass under the LiDAR, below its lowest ring (-7 deg)
                    self.assertLessEqual(box[5], lidar[2] - 0.033)
                else:
                    self.assertGreaterEqual(self.frame_parts.distance_to_box(lidar, box), 0.05)

    def test_scan_leaves_out_the_robots_own_frame(self):
        # T0.25k: parts of the robot in /scan move with it and pull SLAM off. With 26 deg of them (the cross beam) a
        # 1.5 m drive was 0.15 m off in 5 of 5 runs, with 10 deg of them it was 0.02 m off or better.
        lidar, cut = self.settings["lidar"], self.settings["scan_range_min_m"]
        origin = self.geometry["lidar_mount"]["xyz_m"]
        low, high, rings = lidar["vertical_min_deg"], lidar["vertical_max_deg"], lidar["vertical_samples"]

        def hit(direction):
            nearest, part = math.inf, None
            for name, box in self.boxes.items():
                enter, leave = lidar["range_min_m"], math.inf
                for axis in range(3):
                    near, far = box[2 * axis] - origin[axis], box[2 * axis + 1] - origin[axis]
                    if abs(direction[axis]) < 1e-9:
                        if not near <= 0 <= far:
                            leave = -math.inf
                        continue
                    ends = sorted((near / direction[axis], far / direction[axis]))
                    enter, leave = max(enter, ends[0]), min(leave, ends[1])
                if enter <= leave and enter < nearest:
                    nearest, part = enter, name
            return nearest, part

        seen, step = {}, 360 / lidar["horizontal_samples"]
        for bearing in range(lidar["horizontal_samples"]):
            turn = math.radians(bearing * step)
            for ring in range(rings):
                tilt = math.radians(low + (high - low) * ring / (rings - 1))
                reach, part = hit((math.cos(turn) * math.cos(tilt), math.sin(turn) * math.cos(tilt), math.sin(tilt)))
                # slam_mapping.launch.py builds /scan from heights -0.1 to 0.5 m around the LiDAR
                if part and -0.1 <= reach * math.sin(tilt) <= 0.5 and reach * math.cos(tilt) >= cut:
                    seen[bearing] = part
        self.assertLessEqual(len(seen) * step, 2, f"degrees of /scan showing the robot itself: {sorted(set(seen.values()))}")

    def test_rails_stick_out_behind_by_measured_overhang(self):
        # T1.4 B1/B2: the extrusion bar ends cross the chassis back edge by 0.03 m.
        back = -self.chassis["length_m"] / 2
        for name in ("rail_bottom_left", "rail_bottom_right", "rail_top_left", "rail_top_right"):
            with self.subTest(rail=name):
                self.assertAlmostEqual(self.boxes[name][0], back - 0.03, places=6)
        rearmost = min(box[0] for box in self.boxes.values())
        self.assertAlmostEqual(rearmost, back - 0.03, places=6, msg="nothing sticks out further than the rails")

    def test_rails_at_deck_and_top_plate(self):
        deck, arm_z = self.chassis["collision_top_z_m"], self.geometry["arm_mount"]["xyz_m"][2]
        for side in ("left", "right"):
            self.assertAlmostEqual(self.boxes[f"rail_bottom_{side}"][4], deck)
            self.assertAlmostEqual(self.boxes[f"rail_top_{side}"][5], arm_z)

    def test_tall_posts_stand_on_bottom_rails(self):
        for side in ("left", "right"):
            post, rail = self.boxes[f"post_{side}"], self.boxes[f"rail_bottom_{side}"]
            with self.subTest(side=side):
                self.assertAlmostEqual(post[4], rail[5])
                self.assertTrue(rail[0] <= post[0] and post[1] <= rail[1], (post, rail))
                self.assertTrue(rail[2] <= post[2] and post[3] <= rail[3], (post, rail))

    def test_battery_and_computer_side_by_side(self):
        battery, computer = self.boxes["battery_box"], self.boxes["computer_box"]
        self.assertLessEqual(battery[3], computer[2], "battery on the right (-y) of the computer")
        self.assertAlmostEqual(computer[4], self.chassis["collision_top_z_m"], msg="computer stands on the deck")

    def test_frame_mass_matches_old_stack(self):
        deck_parts = [box[6] for name, box in self.boxes.items() if name not in ("post_left", "post_right")]
        self.assertAlmostEqual(sum(deck_parts), 10.0, delta=0.2)


if __name__ == "__main__":
    unittest.main()