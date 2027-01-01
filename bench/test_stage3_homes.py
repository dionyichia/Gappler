#!/usr/bin/env python3
"""T3.17: the script still builds the homes stage 3 drove. Stdlib only."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "bench"), str(REPO / "nav/robot_sim/scripts")]
import stage3_homes

# sha256 of s3_01.sdf ... s3_25.sdf joined in name order, taken from the lab box copy that was driven (30 December 2026).
DRIVEN = "4aa1e0864ed72108e0cf302268d453c0e907fd7d4ceb28a7aa3d3f3b331656fe"


class Stage3Homes(unittest.TestCase):
    def test_same_worlds_and_goals_as_driven(self):
        with tempfile.TemporaryDirectory() as folder:
            goals = stage3_homes.build(Path(folder))
            worlds = b"".join(p.read_bytes() for p in sorted(Path(folder).glob("s3_*.sdf")))
        self.assertEqual(hashlib.sha256(worlds).hexdigest(), DRIVEN)
        listed = json.loads((REPO / "docs/bench-runs/2026-12-30-t3.10-stage3-list.json").read_text())["routes"]
        built = {f"{home}/{p['room']}": [p["x_m"], p["y_m"]] for home, points in goals.items() for p in points}
        self.assertEqual({k: v["goal"] for k, v in listed.items()}, {k: built[k] for k in listed})


if __name__ == "__main__":
    unittest.main()
