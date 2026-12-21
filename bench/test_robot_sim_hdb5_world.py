"""L0: the generated HDB 5-room flat world (T0.25c). Stdlib only, runs nothing."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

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


if __name__ == "__main__":
    unittest.main()
