"""L0: the generated HDB 5-room flat world (T0.25c). Stdlib only, runs nothing."""
import ast
import hashlib
import importlib.util
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import zlib

REPO = Path(__file__).resolve().parents[1]
WORLD = REPO / "nav/robot_sim/worlds/hdb5.sdf"
ROOM = REPO / "nav/robot_sim/worlds/room.sdf"
NAV2_TEST = REPO / "bench/nodes/test_robot_sim_nav2.py"
sys.path.insert(0, str(REPO / "bench"))
from sim_footprint import world_shapes  # noqa: E402


def load(name: str, path: Path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


flat = load("flat_world", REPO / "nav/robot_sim/scripts/flat_world.py")
OX, OY = flat.ORIGIN
ROBOT_RADIUS = 0.25
CELL = 0.05
TOL = 1e-9
# every <collision> of hdb5.sdf as of commit 8d1ceb3 (before textures): collision geometry must not move
COLLISION_SHA256 = "21acddae34a673f011ce720c770e5d38de1a7f27db58ab5778b49d6f4cb9ded0"


def decode_png(path: Path) -> tuple:
    """(width, height, RGB bytes) of an 8-bit RGB PNG with filter types 0 or 1, which is all flat_world writes."""
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n", f"{path} is not a PNG"
    at, idat = 8, b""
    while at < len(data):
        length, kind = struct.unpack(">I4s", data[at:at + 8])
        body = data[at + 8:at + 8 + length]
        if kind == b"IHDR":
            width, height, depth, colour = struct.unpack(">IIBB", body[:10])
            assert (depth, colour) == (8, 2), f"{path} is not 8-bit RGB"
        elif kind == b"IDAT":
            idat += body
        at += 12 + length
    raw, stride, out = zlib.decompress(idat), width * 3, bytearray()
    for y in range(height):
        kind, row = raw[y * (stride + 1)], bytearray(raw[y * (stride + 1) + 1:(y + 1) * (stride + 1)])
        assert kind in (0, 1), f"{path}: PNG filter {kind}"
        if kind == 1:
            for i in range(3, stride):
                row[i] = (row[i] + row[i - 3]) & 255
        out += row
    return width, height, bytes(out)


def boxes_of(link, tag: str) -> list:
    """Axis-aligned (lo xyz, hi xyz) of every box <collision> or <visual> in a link."""
    out = []
    for element in link.findall(tag):
        centre = [float(v) for v in element.findtext("pose").split()[:3]]
        size = [float(v) for v in element.findtext("geometry/box/size").split()]
        out.append(([c - d / 2 for c, d in zip(centre, size)], [c + d / 2 for c, d in zip(centre, size)]))
    return out


def bounds(corners: list) -> tuple:
    xs, ys = [p[0] for p in corners], [p[1] for p in corners]
    return min(xs), min(ys), max(xs), max(ys)


def footprint(kind: str, sx: float, sy: float) -> tuple:
    """Listed footprint (width, depth) of a furniture entry."""
    return (2 * sx, 2 * sx) if kind == "cylinder" else (sx, sy)


class HdbWorldTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.shapes = world_shapes(WORLD)
        cls.walls = {n: bounds(c) for n, c in cls.shapes.items() if n.startswith("wall_")}
        cls.furniture = {n: bounds(cls.shapes[n]) for n, *_ in flat.FURNITURE}

    def test_1_committed_world_is_the_generator_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "hdb5.sdf"
            out.write_text(flat.build())
            self.assertEqual(out.read_bytes(), WORLD.read_bytes())

    def test_2_world_is_named_room_with_the_same_plugins(self):
        root = ET.parse(WORLD).getroot()
        self.assertEqual(root.find("world").get("name"), "room")
        plugins = lambda r: [p.get("filename") for p in r.iter("plugin")]
        self.assertEqual(len(plugins(root)), 5)
        self.assertEqual(plugins(root), plugins(ET.parse(ROOM).getroot()))

    def test_3_every_model_has_a_shape_and_furniture_footprints_match(self):
        names = [m.get("name") for m in ET.parse(WORLD).getroot().iter("model") if m.get("name") != "ground_plane"]
        self.assertEqual(len(names), len(set(names)))
        self.assertEqual(sorted(names), sorted(self.shapes))
        self.assertEqual(len(self.walls), len(flat.wall_segments()))
        self.assertEqual(len(self.furniture), 31)
        for name, kind, cx, cy, sx, sy, _ in flat.FURNITURE:
            w, d = footprint(kind, sx, sy)
            x0, y0, x1, y1 = self.furniture[name]
            with self.subTest(name=name):
                self.assertAlmostEqual(x1 - x0, w, delta=0.02)  # cylinders are 48-sided, a hair larger
                self.assertAlmostEqual(y1 - y0, d, delta=0.02)
                self.assertAlmostEqual((x0 + x1) / 2, cx - OX, delta=TOL)
                self.assertAlmostEqual((y0 + y1) / 2, cy - OY, delta=TOL)

    def test_4_no_overlaps(self):
        def overlap(a, b):
            return min(a[2], b[2]) - max(a[0], b[0]) > 1e-6 and min(a[3], b[3]) - max(a[1], b[1]) > 1e-6
        items = {**{n: self.furniture[n] for n in self.furniture}}
        names = list(items)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                self.assertFalse(overlap(items[a], items[b]), f"{a} overlaps {b}")
            for w, wb in self.walls.items():
                self.assertFalse(overlap(items[a], wb), f"{a} overlaps {w}")

    def test_5_door_gaps_are_free_and_the_right_width(self):
        for axis, pos, start, end, gaps in flat.WALL_LINES:
            # wall pieces on this line: thin, running the same way, centred on the line
            pieces = []
            for box in self.walls.values():
                x0, y0, x1, y1 = box
                if axis == "y" and abs((y0 + y1) / 2 - (pos - OY)) < TOL and abs(y1 - y0 - flat.INTERIOR) < TOL and x1 - x0 > flat.INTERIOR:
                    pieces.append((x0 + OX, x1 + OX))
                if axis == "x" and abs((x0 + x1) / 2 - (pos - OX)) < TOL and abs(x1 - x0 - flat.INTERIOR) < TOL and y1 - y0 > flat.INTERIOR:
                    pieces.append((y0 + OY, y1 + OY))
            for a, b in gaps:
                with self.subTest(line=(axis, pos), gap=(a, b)):
                    want = 2.5 if (axis, pos, a) == ("y", 4.5, 0.5) else flat.DOOR
                    self.assertAlmostEqual(b - a, want, delta=TOL)
                    self.assertFalse([p for p in pieces if p[0] < b - TOL and p[1] > a + TOL], "a wall covers the gap")
                    self.assertTrue(any(abs(p[1] - a) < TOL for p in pieces), "no wall ends at the gap start")
                    self.assertTrue(any(abs(p[0] - b) < TOL for p in pieces), "no wall starts at the gap end")

    def _grid(self):
        """Blocked cells on a CELL grid in layout coordinates, outlines grown by the robot radius."""
        nx, ny = round(flat.WIDTH / CELL), round(flat.DEPTH / CELL)
        blocked = [[False] * nx for _ in range(ny)]
        for x0, y0, x1, y1 in list(self.walls.values()) + list(self.furniture.values()):
            for j in range(max(0, int((y0 + OY - ROBOT_RADIUS) / CELL) - 1), min(ny, int((y1 + OY + ROBOT_RADIUS) / CELL) + 2)):
                for i in range(max(0, int((x0 + OX - ROBOT_RADIUS) / CELL) - 1), min(nx, int((x1 + OX + ROBOT_RADIUS) / CELL) + 2)):
                    cx, cy = (i + 0.5) * CELL, (j + 0.5) * CELL
                    if x0 + OX - ROBOT_RADIUS < cx < x1 + OX + ROBOT_RADIUS and y0 + OY - ROBOT_RADIUS < cy < y1 + OY + ROBOT_RADIUS:
                        blocked[j][i] = True
        return blocked, nx, ny

    def test_6_every_probe_is_reachable_from_the_spawn(self):
        blocked, nx, ny = self._grid()
        cell = lambda p: (int(p[0] / CELL), int(p[1] / CELL))
        seen = {cell(flat.PROBES["living"])}
        stack = list(seen)
        self.assertFalse(blocked[stack[0][1]][stack[0][0]], "the spawn is blocked")
        while stack:
            i, j = stack.pop()
            for n in ((i + 1, j), (i - 1, j), (i, j + 1), (i, j - 1)):
                if 0 <= n[0] < nx and 0 <= n[1] < ny and n not in seen and not blocked[n[1]][n[0]]:
                    seen.add(n)
                    stack.append(n)
        for name, point in flat.PROBES.items():
            with self.subTest(room=name):
                self.assertIn(cell(point), seen)

    def test_7_spawn_and_goal_have_clearance(self):
        for label, point in (("spawn", flat.PROBES["living"]), ("goal", flat.NAV2_GOAL_LAYOUT)):
            px, py = point[0] - OX, point[1] - OY
            for name, (x0, y0, x1, y1) in {**self.walls, **self.furniture}.items():
                gap = max(x0 - px, 0, px - x1) ** 2 + max(y0 - py, 0, py - y1) ** 2
                self.assertGreaterEqual(gap ** 0.5, 0.6, f"{label} is {gap ** 0.5:.2f} m from {name}")

    def test_8_nav2_test_has_the_matching_goal(self):
        gx, gy = flat.NAV2_GOAL_LAYOUT[0] - OX, flat.NAV2_GOAL_LAYOUT[1] - OY
        self.assertEqual((round(gx, 6), round(gy, 6)), (0.2, 5.2))
        self.assertIn('"hdb5": (0.2, 5.2)', NAV2_TEST.read_text())

    def test_8b_only_the_flat_is_driven_with_the_wandering_fastlivo_position(self):
        """On wheel odometry dev's Nav2 settings stall at the bedroom door. The other worlds keep covering wheel mode."""
        values = {t.id: node.value for node in ast.parse(NAV2_TEST.read_text()).body if isinstance(node, ast.Assign)
                  for t in node.targets if isinstance(t, ast.Name)}
        self.assertIn("STANDIN_PROFILES", values)
        self.assertEqual(ast.literal_eval(values["STANDIN_PROFILES"]), {"hdb5": "corrected"})

    def _models(self):
        return [m for m in ET.parse(WORLD).getroot().iter("model") if m.get("name") != "ground_plane"]

    def test_9_collisions_are_those_of_before_the_textures(self):
        out = [f'{m.get("name")}|{m.findtext("pose")}|{ET.canonicalize(ET.tostring(c, encoding="unicode"), strip_text=True)}'
               for m in ET.parse(WORLD).getroot().iter("model") for c in m.iter("collision")]
        self.assertEqual(hashlib.sha256("\n".join(out).encode()).hexdigest(), COLLISION_SHA256)

    def test_10_every_visual_is_textured_and_the_textures_exist(self):
        for visual in ET.parse(WORLD).getroot().iter("visual"):
            with self.subTest(visual=visual.get("name")):
                path = visual.findtext("material/pbr/metal/albedo_map")
                self.assertIsNotNone(path)
                self.assertTrue(path.startswith("textures/"), path)
                self.assertTrue((WORLD.parent / path).is_file(), path)

    def test_11_committed_textures_are_the_generator_output(self):
        want = flat.textures()
        folder = WORLD.parent / "textures"
        self.assertEqual(sorted(p.name for p in folder.iterdir()), sorted(want))
        for name, image in want.items():
            with self.subTest(texture=name):
                self.assertTrue(decode_png(folder / name) == image, "pixels differ: rerun flat_world.py")
        self.assertLess(sum(p.stat().st_size for p in folder.iterdir()), 3_000_000)

    def test_12_wall_panels_exactly_tile_the_wall(self):
        for model in self._models():
            if not model.get("name").startswith("wall_"):
                continue
            link = model.find("link")
            (lo, hi), = boxes_of(link, "collision")
            panels = sorted(boxes_of(link, "visual"))
            axis = 0 if hi[0] - lo[0] > hi[1] - lo[1] else 1
            with self.subTest(wall=model.get("name")):
                end = lo[axis]
                for a, b in panels:
                    self.assertAlmostEqual(a[axis], end, delta=1e-5)  # no gap, no overlap
                    end = b[axis]
                    self.assertLessEqual(b[axis] - a[axis], 1.3 + 1e-5)
                    for other in {0, 1, 2} - {axis}:  # same thickness and height: nothing protrudes
                        self.assertAlmostEqual(a[other], lo[other], delta=1e-5)
                        self.assertAlmostEqual(b[other], hi[other], delta=1e-5)
                self.assertAlmostEqual(end, hi[axis], delta=1e-5)
                textures = [v.findtext("material/pbr/metal/albedo_map") for v in link.findall("visual")]
                self.assertFalse([x for x, y in zip(textures, textures[1:]) if x == y], "neighbouring panels look alike")

    def test_13_furniture_visuals_equal_their_collisions(self):
        for model in self._models():
            if model.get("name").startswith("wall_"):
                continue
            geometry = lambda tag: [(e.findtext("pose"), ET.canonicalize(ET.tostring(e.find("geometry"), encoding="unicode"),
                                                                           strip_text=True)) for e in model.iter(tag)]
            with self.subTest(name=model.get("name")):
                self.assertEqual(geometry("visual"), geometry("collision"))


if __name__ == "__main__":
    unittest.main()
