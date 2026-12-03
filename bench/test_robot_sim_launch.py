"""L0: guards of the simulation launch (T0.25a). Stdlib only, constructs and runs nothing."""
import ast
import importlib.util
from pathlib import Path
import unittest

REPO = Path(__file__).resolve().parents[1]
LAUNCH_DIR = REPO / "nav/robot_sim/launch"


def load_sim_paths():
    spec = importlib.util.spec_from_file_location("sim_paths", LAUNCH_DIR / "sim_paths.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class SimGuardTests(unittest.TestCase):
    def test_sim_map_dir_is_per_world(self):
        result = load_sim_paths().sim_map_dir("room", Path("/home/u/maps"), Path("/home/u/maps_sim"))
        self.assertEqual(result, Path("/home/u/maps_sim/room"))

    def test_sim_map_dir_refuses_real_dir(self):
        with self.assertRaises(ValueError):
            load_sim_paths().sim_map_dir("room", Path("/home/u/maps_sim/room"), Path("/home/u/maps_sim"))

    def test_domain_91_refused(self):
        paths = load_sim_paths()
        with self.assertRaises(ValueError):
            paths.check_domain("91")
        paths.check_domain("131")
        paths.check_domain(None)

    def test_launch_calls_both_guards(self):
        tree = ast.parse((LAUNCH_DIR / "robot_sim.launch.py").read_text())
        names = {n.func.id for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Name)}
        self.assertLessEqual({"check_domain", "sim_map_dir"}, names)
        strings = {n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)}
        self.assertIn("IGN_PARTITION", strings)
        gz = [[e.value for e in n.elts if isinstance(e, ast.Constant)] for n in ast.walk(tree) if isinstance(n, ast.List)]
        self.assertTrue(any(c[:2] == ["ign", "gazebo"] and "--headless-rendering" in c for c in gz), gz)


if __name__ == "__main__":
    unittest.main()
