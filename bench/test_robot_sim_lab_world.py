"""L0: lab replica world generator (T0.25c). Stdlib only, runs no simulator."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[1]
SCRIPT = REPO / "nav/robot_sim/scripts/map_to_world.py"
LAB_MAP = REPO / "nav/robot_sim/maps_source/lab"
LAB_WORLD = REPO / "nav/robot_sim/worlds/lab.sdf"
ORIGINAL = REPO / "docs/sherman_docs/tools/fastlivo/acceptance/results_run1/A_recorded/map"

YAML = """image: map.pgm
mode: trinary
resolution: 0.5
origin: [{ox}, {oy}, {yaw}]
negate: {negate}
occupied_thresh: 0.65
free_thresh: 0.25
"""


def load_script():
    spec = importlib.util.spec_from_file_location("map_to_world", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def write_map(folder, rows, ox=10.0, oy=20.0, yaw=0, negate=0, magic=b"P5"):
    """rows: list of strings, '#' occupied (0), '.' free (254), '?' unknown (205); first row is the top."""
    value = {"#": 0, ".": 254, "?": 205}
    width, height = len(rows[0]), len(rows)
    body = bytes(value[ch] for row in rows for ch in row)
    (folder / "map.pgm").write_bytes(magic + b"\n# a comment\n%d %d\n255\n" % (width, height) + body)
    (folder / "map.yaml").write_text(YAML.format(ox=ox, oy=oy, yaw=yaw, negate=negate))
    return folder / "map.yaml"


def rects_for(module, rows):
    with tempfile.TemporaryDirectory() as tmp:
        grid = module.read_map(write_map(Path(tmp), rows))
    return grid, module.merge_boxes(module.occupied_cells(grid))


class SyntheticMapTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_script()

    def test_top_left_pixel_position(self):
        # 3 wide x 2 high, res 0.5, origin (10, 20): top-left cell centre x=10.25, y=20+(2-1-0+0.5)*0.5=20.75
        grid, rects = rects_for(self.mod, ["#..", "..."])
        self.assertEqual(len(rects), 1)
        sdf = self.mod.world_sdf(grid, rects, "x")
        pose = ET.fromstring(sdf).find(".//collision/pose")
        x, y, z = (float(v) for v in pose.text.split()[:3])
        self.assertEqual((x, y), (10.25, 20.75))
        self.assertEqual(z, self.mod.WALL_HEIGHT / 2)

    def test_unknown_and_free_get_no_wall(self):
        _, rects = rects_for(self.mod, ["?.?", ".?."])
        self.assertEqual(rects, [])

    def test_l_shape_is_two_rectangles(self):
        _, rects = rects_for(self.mod, ["#.", "##"])
        self.assertEqual(len(rects), 2)

    def test_solid_block_is_one_rectangle(self):
        _, rects = rects_for(self.mod, ["###", "###"])
        self.assertEqual(len(rects), 1)

    def test_negate_one_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                self.mod.read_map(write_map(Path(tmp), ["#"], negate=1))

    def test_nonzero_yaw_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                self.mod.read_map(write_map(Path(tmp), ["#"], yaw=0.3))

    def test_p2_file_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                self.mod.read_map(write_map(Path(tmp), ["#"], magic=b"P2"))


class RealLabMapTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mod = load_script()
        cls.grid = cls.mod.read_map(LAB_MAP / "map.yaml")
        cls.cells = cls.mod.occupied_cells(cls.grid)
        cls.rects = cls.mod.merge_boxes(cls.cells)

    def test_rectangles_cover_exactly_the_occupied_cells(self):
        covered = []
        for r0, r1, c0, c1 in self.rects:
            covered += [(r, c) for r in range(r0, r1 + 1) for c in range(c0, c1 + 1)]
        self.assertEqual(len(covered), len(set(covered)), "a cell is covered twice")
        self.assertEqual(set(covered), self.cells)

    def test_rectangle_count_is_sane(self):
        self.assertGreater(len(self.rects), 0)
        self.assertLess(len(self.rects), 3000)

    def test_committed_world_is_the_regenerated_one(self):
        self.assertEqual(LAB_WORLD.read_text(), self.mod.world_sdf(self.grid, self.rects))

    def test_world_parses_and_has_one_collision_per_rectangle(self):
        text = LAB_WORLD.read_text()
        self.assertIn("ignition-gazebo-imu-system", text)
        world = ET.fromstring(text).find("world")
        self.assertEqual(world.get("name"), "lab")
        walls = next(m for m in world.iter("model") if m.get("name") == "lab_walls")
        self.assertEqual(len(list(walls.iter("collision"))), len(self.rects))


class CopyTests(unittest.TestCase):
    def test_copied_map_is_byte_identical_to_original(self):
        for name in ("map.pgm", "map.yaml"):
            with self.subTest(file=name):
                self.assertEqual((LAB_MAP / name).read_bytes(), (ORIGINAL / name).read_bytes())


if __name__ == "__main__":
    unittest.main()
