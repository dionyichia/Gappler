"""L0: where the object is, from one wrist picture (shared/object_position.py, T12.3). Needs numpy. No ROS, no robot.

The depth pictures are calculated: a box or a can on a flat surface, seen by the wrist camera in the look pose.
Real SAM 3 outlines and real depth are not covered here."""
import math
import re
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))
from object_position import MIN_WITH_DEPTH, locate  # noqa: E402

try:
    from parking_pose import ReachTable, reach_margin  # arrives with the parking picker (T12.2)
except ImportError:
    reach_margin = None

K = (607.18, 0, 331.95, 0, 606.92, 250.13, 0, 0, 1)  # the wrist camera's own lens values
WIDTH, HEIGHT = 640, 480
# The camera in robot_base_link with the arm at 0 -60 70 0 110 90 degrees. Calculated from the arm model with the arm base at
# x 0.10, which is not taped yet.
CAMERA = np.array([[0, -0.5, 0.866, 0.0908], [-1, 0, 0, 0.02], [0, -0.866, -0.5, 1.101], [0, 0, 0, 1]])
ARM_X = 0.10
EDGE = 0.055        # arm axis to the front edge of its base, as in nav_config.yaml (T12.2)
ALLOWED = 0.03      # metres, from the T12.3 plan: the paper test of the parking rules allowed the look this much error


def picture(gap, left, surface, turn=0.0, can=False, size=0.06, tall=0.10):
    """(outline, depth) of an object whose centre is size / 2 behind the gap. Exact, no noise."""
    v, u = np.mgrid[0:HEIGHT, 0:WIDTH]
    rays = np.stack([(u - K[2]) / K[0], (v - K[5]) / K[4], np.ones(u.shape)], -1) @ CAMERA[:3, :3].T
    start = CAMERA[:3, 3] - (ARM_X + EDGE + gap + size / 2, left, surface)
    c, s = math.cos(turn), math.sin(turn)
    into = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]])
    rays, start = rays @ into.T, into @ start
    with np.errstate(divide="ignore", invalid="ignore"):
        ground = np.where(rays[..., 2] < 0, -start[2] / rays[..., 2], np.inf)
        ends = np.sort(np.stack([(0 - start[2]) / rays[..., 2], (tall - start[2]) / rays[..., 2]]), 0)
        if can:
            a = (rays[..., :2] ** 2).sum(-1)
            b = rays[..., :2] @ start[:2]
            root = np.sqrt(b * b - a * (start[:2] @ start[:2] - size ** 2 / 4))  # nan where the ray misses
            sides = [np.stack([(-b - root) / a, (-b + root) / a])]
        else:
            sides = [np.sort(np.stack([(-size / 2 - start[i]) / rays[..., i], (size / 2 - start[i]) / rays[..., i]]), 0)
                     for i in (0, 1)]
        enter = np.max([ends[0], *(side[0] for side in sides)], 0)
        leave = np.min([ends[1], *(side[1] for side in sides)], 0)
        mask = (enter < leave) & (enter > 0)
    return mask, np.where(mask, enter, np.where(np.isfinite(ground), ground, 0.0))


def spoiled(mask, depth, scale=1.02, seed=0):
    """The same picture with the faults of a real depth camera. All sizes are ASSUMED until real pictures are measured (January)."""
    dice = np.random.default_rng(seed)
    out = depth * scale                                   # 2 % off: the most Intel's datasheet allows a D435i at 2 m
    out += dice.normal(0, 0.005, depth.shape)             # 5 mm of noise in each pixel
    rim = mask & ~(np.roll(mask, 2, 0) & np.roll(mask, -2, 0) & np.roll(mask, 2, 1) & np.roll(mask, -2, 1))
    out[rim] += dice.uniform(0, 0.3, rim.sum())           # edge pixels that land between the object and what is behind it
    out[dice.random(depth.shape) < 0.2] = 0               # one pixel in five has no reading
    return out


def truth(gap, left, turn=0.0, can=False, size=0.06):
    """The object's nearest point, in the direction of its centre: metres ahead of the arm axis, metres left."""
    x, y = EDGE + gap + size / 2, left
    if can:
        near = math.hypot(x, y) - size / 2
    else:
        n = np.linspace(-size / 2, size / 2, 61)
        rim = np.concatenate([np.stack([n, np.full(61, e)], 1) for e in (-size / 2, size / 2)])
        rim = np.concatenate([rim, rim[:, ::-1]])
        c, s = math.cos(turn), math.sin(turn)
        near = np.hypot(x + rim[:, 0] * c - rim[:, 1] * s, y + rim[:, 0] * s + rim[:, 1] * c).min()
    return near * x / math.hypot(x, y), near * y / math.hypot(x, y)


# The nearest and farthest gap of the parking picker, the demo's lowest and highest surface, up to 12 cm to either side.
CASES = [dict(gap=gap, left=left, surface=surface, **shape)
         for gap in (0.35, 0.42) for left in (-0.12, 0.0, 0.12) for surface in (0.65, 0.90)
         for shape in (dict(), dict(turn=math.radians(45)), dict(can=True))]


def error(case, mask, depth):
    seen = locate(mask, depth, K, CAMERA, ARM_X)
    real = truth(**{k: v for k, v in case.items() if k != "surface"})
    return math.dist((seen.ahead, seen.left), real), abs(seen.top - case["surface"] - 0.10)


class ObjectPosition(unittest.TestCase):
    def test_perfect_picture(self):
        for case in CASES:
            with self.subTest(case):
                self.assertLess(max(error(case, *picture(**case))), 0.01)  # a third of what is allowed, the camera's faults take the rest

    def test_camera_faults_stay_within_what_the_plan_allows(self):
        for case in CASES:
            mask, depth = picture(**case)
            for scale in (0.98, 1.02):
                with self.subTest(case, scale=scale):
                    self.assertLess(max(error(case, mask, spoiled(mask, depth, scale))), ALLOWED)

    def test_object_cut_off_by_the_picture_edge_is_not_measured(self):
        mask, depth = picture(0.35, 0.0, 0.90, tall=0.35)
        self.assertTrue(mask[0].any() or mask[-1].any())  # the case is what it says
        self.assertIsNone(locate(mask, depth, K, CAMERA, ARM_X))

    def test_nothing_found_is_not_measured(self):
        _, depth = picture(0.35, 0.0, 0.78)
        self.assertIsNone(locate(np.zeros(depth.shape, bool), depth, K, CAMERA, ARM_X))

    def test_too_little_depth_is_not_measured(self):
        """Glass, or closer than the camera can see: the few readings left are of what is behind."""
        mask, depth = picture(0.35, 0.0, 0.78)
        few = np.where(mask & (np.random.default_rng(0).random(mask.shape) < 0.9), np.nan, depth)
        self.assertIsNone(locate(mask, few, K, CAMERA, ARM_X))

    def test_same_depth_rule_as_the_segmentation_service(self):
        text = (Path(__file__).resolve().parents[1] / "shared_services/shared_services_config.yaml").read_text()
        self.assertEqual(MIN_WITH_DEPTH, float(re.search(r"min_valid_depth_fraction: ([\d.]+)", text)[1]))

    @unittest.skipUnless(reach_margin, "shared/parking_pose.py is not on this branch yet (T12.2)")
    def test_fits_the_parking_pickers_reach_check(self):
        reach = ReachTable((-0.15, 0.0, 0.15), (0.300, 0.335, 0.300), (0.482, 0.505, 0.482))
        for gap, in_reach in ((0.40, True), (0.50, False)):
            mask, depth = picture(gap, 0.0, 0.78)
            seen = locate(mask, depth, K, CAMERA, ARM_X)
            self.assertEqual(reach_margin(seen.ahead, seen.left, reach) >= 0, in_reach)


if __name__ == "__main__":
    unittest.main()
