"""T3.17: the 24 homes stage 3 drove (s3_01 to s3_24) and s3_25, used only for the smoke drives. Stdlib only.

    python3 nav/robot_sim/scripts/stage3_homes.py FOLDER     write the 25 worlds and goals.json into FOLDER

tall_homes.py's generator unchanged, under new names: the random seed of each home is "T12.7:<name>". Routes, their order
and the recorded start times: docs/bench-runs/2026-12-30-t3.10-stage3-list.json. These homes have been driven: do not
choose another setting on them.
"""
import json
from pathlib import Path
import sys

import homes
import tall_homes

NAMES = [f"s3_{i:02d}" for i in range(1, 26)]  # 24 homes x 5 goal rooms = the 120 routes; the 25th is for the smoke drives


def build(folder: Path) -> dict:
    """Writes the worlds and goals.json into folder, returns {home: goal points}."""
    tall_homes.NAMES, tall_homes.FOLDER = NAMES, folder
    tall_homes.register()
    for name in NAMES:
        world = tall_homes.flat.build(homes.layout(name)).replace("homes.py (T0.25n)", "tall_homes.py (T12.7)")
        (folder / f"{name}.sdf").write_text(world)
    points = homes.goals()
    (folder / "goals.json").write_text(json.dumps(points, indent=1) + "\n")
    return points["homes"]


if __name__ == "__main__":
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    print(len(build(out)), "homes written to", out)
