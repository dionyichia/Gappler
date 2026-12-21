"""L0: the simulated base's robot description (T0.25a). Parses the xacro as plain XML, runs nothing."""
import importlib.util
from pathlib import Path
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
         "rail_bottom_left", "rail_bottom_right", "rail_top_left", "rail_top_right")
LINKS = ("robot_base_link", "lw_Link", "rw_link", "livox_frame") + CASTERS + FRAME
VENDOR_MESHES = ("base_link", "up_link", "frontback_Link", "print_Link", "plus_Link", "logo_link", "parts_Link")


def load_frame_parts():
    spec = importlib.util.spec_from_file_location("frame_parts", REPO / "nav/robot_sim/launch/frame_parts.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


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
            if name in {"livox_frame", "livox_imu"}:  # sensor frames, no mass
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
        self.assertEqual(len(worlds), 4)
        for world in worlds:
            with self.subTest(world=world.name):
                self.assertIn("ignition-gazebo-imu-system", world.read_text())

    def test_frame_parts_come_from_args(self):
        calls = {call.get("name"): call.get("spec") for call in self.robot.iter(NS + "frame_box")}
        self.assertEqual(calls, {name: f"$(arg {name})" for name in FRAME})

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

    def test_lidar_not_enclosed(self):
        # The Mid-360 body has a 0.033 m radius around livox_frame.
        lidar = tuple(self.geometry["lidar_mount"]["xyz_m"])
        for name, box in self.boxes.items():
            with self.subTest(part=name):
                self.assertGreaterEqual(self.frame_parts.distance_to_box(lidar, box), 0.05)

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
        self.assertAlmostEqual(sum(deck_parts), 10.0, places=6)


if __name__ == "__main__":
    unittest.main()