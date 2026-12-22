"""Choose where the base parks so the arm can reach an object (T12.2). Plain Python, no ROS."""
import math
from typing import NamedTuple

from nav_geometry import camera_goal_xy


class Pose(NamedTuple):
    x: float    # robot_base_link in the map, metres
    y: float
    yaw: float  # heading, radians
    gap: float  # arm's black base front edge to the object's front face, metres


def make_ring(object_x, object_y, arm_front_x, half_depth, gaps, n_angles):
    """Every parking pose around the object, each one facing it."""
    ring = []
    for i in range(n_angles):
        yaw = 2 * math.pi * i / n_angles
        for gap in gaps:
            # camera_goal_xy backs any point of the robot away from a target. Here: the arm's edge.
            x, y = camera_goal_xy(object_x, object_y, yaw, arm_front_x, 0.0, gap + half_depth)
            ring.append(Pose(x, y, yaw, gap))
    return ring
