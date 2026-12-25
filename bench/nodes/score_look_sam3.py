"""Score locate() with SAM 3's outlines on the pictures saved by test_robot_sim_look.py (T12.3). GPU, no simulation, no robot.

    .venv/bin/python bench/nodes/score_look_sam3.py

Same three marks as that test, plus: SAM 3 returns an outline in every case at the grasp client's min_score (0.5).
The outline is the one with the best score. There is only one such object in the picture, so choosing between two is not covered."""
from pathlib import Path
import sys

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(REPO / d) for d in ("shared", "bench/nodes", "bench", "shared_services/segmentation", "aria/aria_app")]
from gappler_common import config, path  # noqa: E402
from object_position import locate  # noqa: E402
from segmentation_logic import detections_from_sam3  # noqa: E402
from segmentation_service import CFG, Sam3  # noqa: E402
from test_robot_sim_look import OUT, score, verdict  # noqa: E402

MIN_SCORE = config("grasp", "grasp_segmentation_client")["min_score"]
model = Sam3(str(path("sam3_weights")), CFG["min_score"], CFG["model_precision"])
rows = []
for file in sorted(OUT.glob("*.npz")):
    d = np.load(file)
    prompt = "red can" if str(d["thing"]) == "can" else "red box"
    found = detections_from_sam3(model.process_text_prompt(d["image"], prompt), MIN_SCORE, 1)
    seen = locate(found[0].mask, d["depth"], d["k"], d["camera"], float(d["arm_x"])) if found else None
    rows.append((f"{d['name']}{'' if found else ' (no outline)'}", *score(seen, d["real"])))
verdict(rows, "SAM 3 outlines")
