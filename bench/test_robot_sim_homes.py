"""L0: the three unseen Singapore homes (T0.25n). Stdlib only, runs no simulation.

The reachability report at the end only reports. A room the robot cannot reach is a fact about the home, not a
failure: do not widen a door to make it pass.
"""
import importlib.util
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[1]
WORLDS = REPO / "nav/robot_sim/worlds"
FOLDER = WORLDS / "homes"
sys.path.insert(0, str(REPO / "bench"))
sys.path.insert(0, str(REPO / "nav/robot_sim/scripts"))
sys.path.insert(0, str(REPO / "nav/robot_sim/launch"))
from sim_footprint import world_shapes  # noqa: E402
from sim_paths import check_meshes, sim_map_dir  # noqa: E402
import homes  # noqa: E402
import mesh  # noqa: E402

NAMES = sorted(homes.HOMES)

TOL = 0.002  # SDF numbers are written to 4 decimals


def bounds(corners):
    xs, ys = [p[0] for p in corners], [p[1] for p in corners]
    return min(xs), min(ys), max(xs), max(ys)


def overlap(a, b):
    return min(a[2], b[2]) - max(a[0], b[0]) > TOL and min(a[3], b[3]) - max(a[1], b[1]) > TOL


def gap_to(point, box):
    x, y = point
    return (max(box[0] - x, 0, x - box[2]) ** 2 + max(box[1] - y, 0, y - box[3]) ** 2) ** 0.5


class HomeWorldTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.shapes = {n: {k: bounds(v) for k, v in world_shapes(FOLDER / f"{n}.sdf").items()} for n in NAMES}

    def test_committed_files_are_the_generator_output(self):
        for path, text in homes.outputs().items():
            with self.subTest(file=path.name):
                self.assertEqual(path.read_text(), text, "rerun nav/robot_sim/scripts/homes.py")

    def test_world_name_and_plugins(self):
        plugins = lambda path: [p.get("filename") for p in ET.parse(path).getroot().iter("plugin")]
        want = plugins(WORLDS / "room.sdf")
        self.assertEqual(len(want), 5)
        for name in NAMES:
            with self.subTest(home=name):
                path = FOLDER / f"{name}.sdf"
                self.assertEqual(ET.parse(path).getroot().find("world").get("name"), "room")
                self.assertEqual(plugins(path), want)

    def test_textures_exist_and_are_not_copied(self):
        for name in NAMES:
            with self.subTest(home=name):
                maps = [e.text for e in ET.parse(FOLDER / f"{name}.sdf").getroot().iter("albedo_map")]
                self.assertTrue(maps)
                for path in maps:
                    self.assertTrue((FOLDER / path).is_file(), path)
        self.assertFalse(list(FOLDER.glob("**/*.png")), "reuse worlds/textures")

    def test_every_model_is_listed_with_its_size(self):
        for name, home in homes.HOMES.items():
            for part, (model, _) in home.get("models", {}).items():
                with self.subTest(home=name, part=part):
                    self.assertIn(part, [f[0] for f in home["furniture"]])
                    self.assertIn(model, homes.FURNITURE["bounds"])

    def test_models_fit_their_footprint(self):
        for name in NAMES:
            plan = homes.layout(name)
            for part, kind, _, _, sx, sy, h in plan["furniture"]:
                if part not in homes.HOMES[name].get("models", {}):
                    continue
                model, back = homes.HOMES[name]["models"][part]
                sx, sy = homes.footprint(kind, sx, sy)
                yaw, scale, at = homes.placing(model, back, sx, sy, h)
                c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
                low, high = homes.FURNITURE["bounds"][model]["low"], homes.FURNITURE["bounds"][model]["high"]
                corners = [(x * scale[0], y * scale[1]) for x in (low[0], high[0]) for y in (low[1], high[1])]
                xs = [at[0] + c * x - s * y for x, y in corners]
                ys = [at[1] + s * x + c * y for x, y in corners]
                with self.subTest(part=part):
                    for got, want in zip((min(xs), max(xs), min(ys), max(ys)), (-sx / 2, sx / 2, -sy / 2, sy / 2)):
                        self.assertAlmostEqual(got, want, delta=1e-6)

    def test_recorded_sizes_match_the_downloaded_models(self):
        folder = WORLDS / "models"
        if not folder.is_dir():
            self.skipTest("furniture models not downloaded (nav/robot_sim/scripts/fetch_furniture.py)")
        for model, size in homes.FURNITURE["bounds"].items():
            low, high = mesh.bounds(mesh.triangles(folder / model / size["mesh"]))
            with self.subTest(model=model):
                for got, want in zip((*low, *high), (*size["low"], *size["high"])):
                    self.assertAlmostEqual(got, want, delta=1e-3)

    def test_launch_refuses_a_world_with_missing_meshes(self):
        with tempfile.TemporaryDirectory() as tmp:
            world = Path(tmp) / "w.sdf"
            world.write_text("<sdf><uri>../models/none.dae</uri></sdf>")
            with self.assertRaises(ValueError):
                check_meshes(world)

    def test_furniture_overlaps_nothing(self):
        for name, shapes in self.shapes.items():
            furniture = [k for k in shapes if not k.startswith("wall_")]
            for i, a in enumerate(furniture):
                for b in shapes:
                    if b != a and b not in furniture[:i]:
                        with self.subTest(home=name, a=a, b=b):
                            self.assertFalse(overlap(shapes[a], shapes[b]))

    def test_door_gaps_are_free_and_equal_the_traced_widths(self):
        for name in NAMES:
            home = homes.HOMES[name]
            walls = [b for k, b in self.shapes[name].items() if k.startswith("wall_")]
            for door, axis, rect in home["doors"]:
                with self.subTest(home=name, door=door):
                    x0, y0, x1, y1 = box = homes.world_box(home, rect)
                    for part, other in self.shapes[name].items():
                        self.assertFalse(overlap(box, other), f"{part} is in the opening")
                    # a wall must end exactly at each side of the opening
                    lo, hi = (0, 2) if axis == "x" else (1, 3)
                    for edge, side in ((box[lo], hi), (box[hi], lo)):
                        across = 1 - lo
                        self.assertTrue([w for w in walls if abs(w[side] - edge) < TOL
                                         and w[across] < box[across + 2] and w[across + 2] > box[across]],
                                        f"no wall ends at {edge:.2f}")
                    traced = (rect[2] - rect[0] if axis == "x" else rect[3] - rect[1]) / home["px_per_m"]
                    self.assertAlmostEqual((x1 - x0) if axis == "x" else (y1 - y0), traced, delta=TOL)

    def test_nothing_added_sits_in_a_door_swing(self):
        # A household keeps a door able to open: its own width clear on both sides. Only for things the plan lacks.
        for name, home in homes.HOMES.items():
            added = [f[0] for f in home["furniture"] if f[3] is not None and f[1] != "chair"]  # the plans draw the chairs
            for door, axis, rect in home["doors"]:
                x0, y0, x1, y1 = homes.world_box(home, rect)
                width = x1 - x0 if axis == "x" else y1 - y0
                swing = (x0, y0 - width, x1, y1 + width) if axis == "x" else (x0 - width, y0, x1 + width, y1)
                for part in added:
                    with self.subTest(home=name, door=door, item=part):
                        self.assertFalse(overlap(swing, self.shapes[name][part]))

    def test_start_and_goals_are_clear(self):
        goals = json.loads((FOLDER / "goals.json").read_text())["homes"]
        half_width = 0.19  # robot outline: nothing nearer than this, or it stands inside something in any heading
        for name, shapes in self.shapes.items():
            self.assertEqual(len(goals[name]), 5)
            points = {"start": (0.0, 0.0), **{g["room"]: (g["x_m"], g["y_m"]) for g in goals[name]}}
            for label, point in points.items():
                with self.subTest(home=name, point=label):
                    # the start must also leave room to turn on the spot: the outline's far corner is 0.32 m out
                    want = 0.32 if label == "start" else half_width
                    self.assertGreaterEqual(min(gap_to(point, b) for b in shapes.values()), want)

    def test_seeded_arrangements_move_only_loose_things_and_stay_valid(self):
        goals = json.loads((FOLDER / "goals.json").read_text())["homes"]
        for name in NAMES:
            home, base = homes.HOMES[name], homes.layout(name)
            base_at = {f[0]: f for f in base["furniture"]}
            self.assertEqual(homes.arrangement(name, 3)["furniture"], homes.arrangement(name, 3)["furniture"])
            self.assertNotEqual(homes.arrangement(name, 1)["furniture"], homes.arrangement(name, 2)["furniture"])
            for seed in range(1, 6):
                furniture = homes.arrangement(name, seed)["furniture"]
                self.assertEqual([f[0] for f in furniture], list(base_at))
                boxes = {f[0]: (f[2] - w / 2, f[3] - d / 2, f[2] + w / 2, f[3] + d / 2)
                         for f in furniture for w, d in [homes.footprint(f[1], f[4], f[5])]}
                walls = [b for k, b in self.shapes[name].items() if k.startswith("wall_")]
                for f in furniture:
                    moved = f != base_at[f[0]]
                    if not moved:
                        continue
                    with self.subTest(home=name, seed=seed, item=f[0]):
                        self.assertIsNotNone(homes.reach_of(f[0]), "a fixed thing moved")
                        self.assertLessEqual(math.dist(f[2:4], base_at[f[0]][2:4]), homes.reach_of(f[0]) + 1e-9)
                        box = boxes[f[0]]
                        self.assertFalse([w for w in walls + [b for k, b in boxes.items() if k != f[0]] if overlap(box, w)])
                        self.assertFalse([d for d, axis, rect in home["doors"] if overlap(box, homes.swing(home, axis, rect))])
                        self.assertGreaterEqual(gap_to((0.0, 0.0), box), 0.32)
                        for g in goals[name]:
                            self.assertGreaterEqual(gap_to((g["x_m"], g["y_m"]), box), 0.19)

    def test_each_home_gets_its_own_sim_map_folder(self):
        folders = [sim_map_dir(f"homes/{n}", real=Path("/maps"), root=Path("/maps_sim")) for n in NAMES]
        self.assertEqual(len(set(folders)), len(NAMES))
        self.assertEqual(folders[0], Path("/maps_sim/homes/condo_3bed"))


if __name__ == "__main__":
    for name in NAMES:
        print(homes.report(name))
    unittest.main()
