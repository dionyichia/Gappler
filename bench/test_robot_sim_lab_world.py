"""L0: lab 3D world generator (T0.25c). Stdlib only, runs no simulator."""
import importlib.util
import json
import math
from pathlib import Path
import struct
import tempfile
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[1]
SCRIPT = REPO / "nav/robot_sim/scripts/cloud_to_world.py"
SOURCE_DIR = REPO / "nav/robot_sim/maps_source/lab3d"
STAGING_PCD = REPO / "docs/sherman_docs/local/t025c-lab3d-source/cloud_registered.pcd"  # gitignored
WORLDS = REPO / "nav/robot_sim/worlds"
SIM_CONFIG = REPO / "nav/robot_sim/config/sim_config.yaml"
SIM_PATHS = REPO / "nav/robot_sim/launch/sim_paths.py"
HAS_YAML = importlib.util.find_spec("yaml") is not None
# The chassis is 0.46 x 0.38 m, so its half-diagonal is about 0.30 m. Doubled for margin.
MIN_SPAWN_CLEARANCE_M = 0.6
MAX_TRIANGLES = 200_000  # sanity for the renderer

IDENTITY = {"xyz": [0.0, 0.0, 0.0], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]}


def load_script():
    spec = importlib.util.spec_from_file_location("cloud_to_world", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def write_pcd(path, points, fields="x y z", size="4 4 4", kind="F F F", data="binary"):
    header = (f"# .PCD v0.7\nVERSION 0.7\nFIELDS {fields}\nSIZE {size}\nTYPE {kind}\nCOUNT 1 1 1\n"
              f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(points)}\nDATA {data}\n")
    body = b"".join(struct.pack("<3f", *p) for p in points)
    Path(path).write_bytes(header.encode() + body)


def write_frame(path, xyz=(0.0, 0.0, 0.0), quat=(0.0, 0.0, 0.0, 1.0)):
    Path(path).write_text(json.dumps({"camera_init_to_odom": {"xyz": list(xyz), "quat_xyzw": list(quat)}}))


def blob(x, y, z, n=3):
    """n points inside the voxel that holds (x, y, z)."""
    return [(x, y, z)] * n


def voxels_for(mod, points, **frame):
    with tempfile.TemporaryDirectory() as tmp:
        write_pcd(Path(tmp) / "c.pcd", points)
        write_frame(Path(tmp) / "f.json", **frame)
        return mod.load_voxels(Path(tmp) / "f.json", Path(tmp) / "c.pcd")


def generate(mod, points, out):
    write_pcd(Path(out) / "c.pcd", points)
    write_frame(Path(out) / "f.json")
    return mod.generate(Path(out) / "f.json", Path(out) / "c.pcd", Path(out) / "world")


def stl_triangle_fields(path):
    data = Path(path).read_bytes()
    return struct.unpack("<I", data[80:84])[0], len(data)


class SyntheticCloudTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_script()

    def test_single_voxel_gives_12_triangles(self):
        with tempfile.TemporaryDirectory() as tmp:
            stats = generate(self.mod, blob(0.05, 0.05, 0.5), tmp)
            self.assertEqual(stats["voxels"], 1)
            self.assertEqual(stats["triangles"], 12)

    def test_two_adjacent_voxels_give_20_triangles(self):
        with tempfile.TemporaryDirectory() as tmp:
            stats = generate(self.mod, blob(0.05, 0.05, 0.5) + blob(0.15, 0.05, 0.5), tmp)
            self.assertEqual(stats["voxels"], 2)
            self.assertEqual(stats["triangles"], 20)

    def test_stl_count_field_and_size_match(self):
        with tempfile.TemporaryDirectory() as tmp:
            stats = generate(self.mod, blob(0.05, 0.05, 0.5) + blob(0.15, 0.05, 0.5), tmp)
            count, size = stl_triangle_fields(Path(tmp) / "world/lab.stl")
            self.assertEqual(count, stats["triangles"])
            self.assertEqual(size, 84 + 50 * count)

    def test_stl_normals_point_outward(self):
        with tempfile.TemporaryDirectory() as tmp:
            generate(self.mod, blob(0.05, 0.05, 0.5), tmp)
            data = (Path(tmp) / "world/lab.stl").read_bytes()
            centre = (0.05, 0.05, 0.55)  # voxel (0, 0, 5) centre
            for i in range(12):
                v = struct.unpack("<12f", data[84 + 50 * i:84 + 50 * i + 48])
                n, a, b, c = v[0:3], v[3:6], v[6:9], v[9:12]
                cross = (( b[1] - a[1]) * (c[2] - a[2]) - (b[2] - a[2]) * (c[1] - a[1]),
                         (b[2] - a[2]) * (c[0] - a[0]) - (b[0] - a[0]) * (c[2] - a[2]),
                         (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]))
                self.assertGreater(sum(x * y for x, y in zip(n, cross)), 0, "winding disagrees with the normal")
                mid = [(a[k] + b[k] + c[k]) / 3 - centre[k] for k in range(3)]
                self.assertGreater(sum(x * y for x, y in zip(n, mid)), 0, "normal points inward")

    def test_sparse_voxel_dropped(self):
        self.assertEqual(voxels_for(self.mod, blob(0.05, 0.05, 0.5, n=self.mod.MIN_POINTS - 1)), set())
        self.assertEqual(voxels_for(self.mod, blob(0.05, 0.05, 0.5, n=self.mod.MIN_POINTS)), {(0, 0, 5)})

    def test_floor_and_high_points_dropped(self):
        pts = blob(0.05, 0.05, 0.05) + blob(0.05, 0.05, 3.25) + blob(0.05, 0.05, 0.5)
        self.assertEqual(voxels_for(self.mod, pts), {(0, 0, 5)})

    def test_translation_shifts_voxel(self):
        # odom = point - t, so a point at x = 1.05 with t = (1, 0, 0) lands in x voxel 0
        got = voxels_for(self.mod, blob(1.05, 0.05, 0.5), xyz=(1.0, 0.0, 0.0))
        self.assertEqual(got, {(0, 0, 5)})

    def test_yaw_90_rotates_voxel(self):
        # odom = Rz(-90) p: (0.05, 0.95) -> (0.95, -0.05), voxel (9, -1)
        s = math.sqrt(0.5)
        got = voxels_for(self.mod, blob(0.05, 0.95, 0.5), quat=(0.0, 0.0, s, s))
        self.assertEqual(got, {(9, -1, 5)})

    def test_non_binary_pcd_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            write_pcd(Path(tmp) / "c.pcd", [(0, 0, 0)], data="ascii")
            with self.assertRaises(ValueError):
                self.mod.read_pcd(Path(tmp) / "c.pcd")

    def test_other_fields_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            write_pcd(Path(tmp) / "c.pcd", [(0, 0, 0)], fields="x y z intensity")
            with self.assertRaises(ValueError):
                self.mod.read_pcd(Path(tmp) / "c.pcd")

    def test_collision_band_cells_become_boxes(self):
        with tempfile.TemporaryDirectory() as tmp:
            # a 1.5 m high post (above the band is ignored) next to a 0.5 m one: both give a cell in the band
            pts = blob(0.05, 0.05, 0.5) + blob(0.05, 0.05, 1.5) + blob(0.15, 0.05, 1.25)
            stats = generate(self.mod, pts, tmp)
            self.assertEqual(stats["boxes"], 1)  # cells (0,0) only: the 1.25 m voxel centre is above 1.20
            root = ET.parse(Path(tmp) / "world/lab.sdf").getroot()
            box = root.find(".//collision/geometry/box/size")
            self.assertEqual(box.text, "0.100 0.100 1.200")

    def test_deterministic(self):
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            pts = blob(0.05, 0.05, 0.5) + blob(0.15, 0.25, 0.7) + blob(0.05, 0.35, 1.6)
            generate(self.mod, pts, a)
            generate(self.mod, pts, b)
            for name in ("lab.sdf", "lab.stl"):
                self.assertEqual((Path(a) / "world" / name).read_bytes(), (Path(b) / "world" / name).read_bytes())


class MergeBoxesTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_script()

    def test_l_shape_is_two_rectangles(self):
        self.assertEqual(len(self.mod.merge_boxes({(0, 0), (1, 0), (1, 1)})), 2)

    def test_solid_block_is_one_rectangle(self):
        self.assertEqual(self.mod.merge_boxes({(r, c) for r in range(2) for c in range(3)}), [(0, 1, 0, 2)])


class SpawnTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_script()

    def test_synthetic_recommended_spawn(self):
        # a wall of cells along x = 0 (ix = 0), iy from -40 to 40: the best point is on the side away from it, as far as the radius allows
        cells = {(0, iy) for iy in range(-40, 41)}
        x, y, clearance = self.mod.recommended_spawn(cells, radius_m=1.0, step_m=0.05)
        self.assertEqual((x, y), (-1.0, 0.0))  # the wall's cell centre is at x = +0.05, so the far side wins
        self.assertAlmostEqual(clearance, math.hypot(1.05, 0.05))  # nearest cell centre is (0.05, 0.05)

    def test_empty_world_spawns_at_origin(self):
        self.assertEqual(self.mod.recommended_spawn(set())[:2], (0.0, 0.0))

    def test_clearance_is_distance_to_nearest_cell_centre(self):
        self.assertAlmostEqual(self.mod.clearance({(0, 0)}, 0.05 + 0.3, 0.05 + 0.4), 0.5)


class RealLabCloudTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mod = load_script()
        cls.frame, cls.pcd = SOURCE_DIR / "cloud_frame.json", SOURCE_DIR / "cloud_registered.pcd"
        cls.tmp = tempfile.TemporaryDirectory()
        cls.stats = cls.mod.generate(cls.frame, cls.pcd, cls.tmp.name)
        cls.voxels = cls.mod.load_voxels(cls.frame, cls.pcd)
        cls.cells = cls.mod.band_cells(cls.voxels)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_committed_world_is_the_regenerated_one(self):
        for name in ("lab.sdf", "lab.stl"):
            with self.subTest(file=name):
                self.assertEqual((WORLDS / name).read_bytes(), (Path(self.tmp.name) / name).read_bytes())

    def test_triangle_count_is_sane_for_the_renderer(self):
        print(f"{self.stats['voxels']} voxels, {self.stats['triangles']} triangles, {self.stats['boxes']} boxes")
        self.assertGreater(self.stats["triangles"], 0)
        self.assertLess(self.stats["triangles"], MAX_TRIANGLES)

    def test_world_parses_and_mesh_file_exists(self):
        text = (WORLDS / "lab.sdf").read_text()
        self.assertIn("ignition-gazebo-imu-system", text)
        world = ET.fromstring(text).find("world")
        self.assertEqual(world.get("name"), "room")  # config/bridge.yaml bridges /world/room/... only
        walls = next(m for m in world.iter("model") if m.get("name") == "lab_walls")
        uri = walls.find(".//visual/geometry/mesh/uri").text
        self.assertEqual(uri, "lab.stl")
        self.assertTrue((WORLDS / uri).is_file())
        self.assertEqual(len(list(walls.iter("collision"))), self.stats["boxes"])
        self.assertEqual(len(list(walls.iter("visual"))), 1, "collision boxes must have no visual")

    def test_rectangles_cover_exactly_the_collision_band_cells(self):
        covered = []
        for r0, r1, c0, c1 in self.mod.collision_rects(self.cells):
            covered += [(c, r) for r in range(r0, r1 + 1) for c in range(c0, c1 + 1)]  # back to (ix, iy)
        self.assertEqual(len(covered), len(set(covered)), "a cell is covered twice")
        self.assertEqual(set(covered), self.cells)

    @unittest.skipUnless(STAGING_PCD.is_file(), "gitignored staging copy absent")
    def test_copied_pcd_is_byte_identical_to_staging(self):
        self.assertEqual(self.pcd.read_bytes(), STAGING_PCD.read_bytes())

    def test_recommended_spawn_has_room_for_the_robot(self):
        x, y, c = self.mod.recommended_spawn(self.cells)
        print(f"clearance at (0, 0): {self.mod.clearance(self.cells, 0.0, 0.0):.3f} m; "
              f"recommended spawn ({x:.2f}, {y:.2f}): {c:.3f} m")
        self.assertGreaterEqual(c, MIN_SPAWN_CLEARANCE_M)

    @unittest.skipUnless(HAS_YAML, "needs PyYAML (present on the lab box)")
    def test_configured_lab_spawn_has_clearance(self):
        import yaml
        spec = importlib.util.spec_from_file_location("sim_paths", SIM_PATHS)
        paths = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(paths)
        spawn = paths.spawn_for("lab", yaml.safe_load(SIM_CONFIG.read_text())["spawn"])
        self.assertGreaterEqual(self.mod.clearance(self.cells, spawn["x_m"], spawn["y_m"]), MIN_SPAWN_CLEARANCE_M)


if __name__ == "__main__":
    unittest.main()
