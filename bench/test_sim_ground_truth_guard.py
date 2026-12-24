"""L0: simulation ground truth stays in the bench (T0.25a). Stdlib only.

/sim/ground_truth/* carries Gazebo's true poses. If a robot node read it, navigation would be
scored against itself and pass in simulation for the wrong reason.
"""
from pathlib import Path
import unittest

REPO = Path(__file__).resolve().parents[1]
# gripper_standin.py is part of the simulator itself (it stands in for the gripper's physics, T0.25j),
# not a robot node: it needs the true box pose so that a close away from the box attaches nothing.
# sim_glasses.py too: it stands in for the user's eyes, which know where the object is (T0.25l).
ALLOWED = {REPO / "nav/robot_sim/config/bridge.yaml", REPO / "nav/robot_sim/scripts/gripper_standin.py",
           REPO / "nav/robot_sim/scripts/sim_glasses.py"}
SKIP_PARTS = {"docs", "log", "vendor", ".git"}


def offenders() -> list[str]:
    found = []
    for path in REPO.rglob("*"):
        parts = path.relative_to(REPO).parts
        if (path.suffix not in (".py", ".yaml", ".yml", ".cpp", ".hpp", ".xml", ".xacro")
                or parts[0] == "bench" or path in ALLOWED or not path.is_file()
                or SKIP_PARTS & set(parts) or parts[0].startswith(("build", "install"))):
            continue
        if "/sim/ground_truth" in path.read_text(errors="ignore"):
            found.append(str(path.relative_to(REPO)))
    return found


class GroundTruthGuardTests(unittest.TestCase):
    def test_only_bench_reads_ground_truth(self):
        self.assertEqual(offenders(), [])


if __name__ == "__main__":
    unittest.main()
