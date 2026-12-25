"""Where an object is, from one wrist picture taken after parking (T12.3). Needs numpy. No ROS."""
from typing import NamedTuple, Optional

import numpy as np

# At least this share of the outline needs a depth reading. The segmentation service uses the same rule and the same number
# (min_valid_depth_fraction in shared_services_config.yaml, tested). Fewer means the readings may be of what is behind the object.
MIN_WITH_DEPTH = 0.5
# The front is where this percentage of the object's points is nearer to the arm. Not the nearest point, because noise moves that one.
FRONT_PERCENT = 5


class Seen(NamedTuple):
    ahead: float  # the object's front from the arm axis, metres. Goes into reach_margin() of shared/parking_pose.py (T12.2)
    left: float
    top: float    # height of the object's top above the floor, metres


def locate(mask, depth_m, k, camera, arm_axis_x) -> Optional[Seen]:
    """The object's front and top, or None when the picture does not show them.

    mask: the object's outline from SAM 3, True on the object. depth_m: metres, 0 or nan is no reading, same size as mask.
    k: CameraInfo.k. camera: 4 x 4, the camera's optical frame in robot_base_link when the picture was taken.
    arm_axis_x: how far the arm axis is ahead of robot_base_link."""
    if mask.shape != depth_m.shape:
        raise ValueError(f"mask is {mask.shape}, depth is {depth_m.shape}")
    # An object that touches the picture edge may continue outside, and the missing part can be its front.
    if not mask.any() or mask[0].any() or mask[-1].any() or mask[:, 0].any() or mask[:, -1].any():
        return None
    good = mask & np.isfinite(depth_m) & (depth_m > 0)
    if good.sum() < MIN_WITH_DEPTH * mask.sum():
        return None
    v, u = np.nonzero(good)
    z = depth_m[v, u]
    # Each pixel to a 3D point: the pinhole model, then the camera's place on the robot.
    points = np.stack([(u - k[2]) * z / k[0], (v - k[5]) * z / k[4], z], 1) @ camera[:3, :3].T + camera[:3, 3]
    x, y = points[:, 0] - arm_axis_x, points[:, 1]
    front = np.percentile(np.hypot(x, y), FRONT_PERCENT)
    direction = np.median(np.arctan2(y, x))
    return Seen(float(front * np.cos(direction)), float(front * np.sin(direction)), float(np.percentile(points[:, 2], 100 - FRONT_PERCENT)))
