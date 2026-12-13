"""L0: the simulated base's robot description (T0.25a). Parses the xacro as plain XML, runs nothing."""
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[1]
XACRO = REPO / "nav/robot_sim/urdf/gappler_robot.urdf.xacro"
NS = "{http://www.ros.org/wiki/xacro}"
CASTERS = ("frc_Link", "flc_Link", "brc_Link", "blc_Link")
LINKS = ("robot_base_link", "lw_Link", "rw_link", "livox_frame") + CASTERS
VENDOR_MESHES = ("base_link", "up_link", "frontback_Link", "print_Link", "plus_Link", "logo_link", "parts_Link")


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
        self.assertLessEqual(set(LINKS), set(self.links))
        for name, joint in self.joints.items():
            if name in ("lw_Joint", "rw_Joint"):
                self.assertEqual(joint.get("type"), "continuous", name)
                self.assertEqual(joint.find("axis").get("xyz"), "0 1 0", name)
            else:
                self.assertEqual(joint.get("type"), "fixed", name)
        self.assertLessEqual({"lw_Joint", "rw_Joint"}, set(self.joints))

    def test_every_physical_link_has_inertia(self):
        for name, link in self.links.items():
            if name == "livox_frame":
                continue
            with self.subTest(link=name):
                mass = link.find("inertial/mass")
                self.assertIsNotNone(mass)
                value = mass.get("value")
                if value.startswith("${"):
                    self.assertTrue(value[2:-1].strip())
                else:
                    self.assertGreater(float(value), 0)


if __name__ == "__main__":
    unittest.main()