"""Choose where the base parks so the arm can reach an object (T12.2). Plain Python, no ROS."""
import math
from bisect import bisect_left, bisect_right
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


class Grid(NamedTuple):
    """An OccupancyGrid's numbers: row by row from the origin corner. The map must not be rotated.
    Only 0 is free. Pass /map, not a Nav2 costmap: its inflated cells would all count as blocked."""
    resolution: float  # metres per cell
    width: int         # cells
    height: int
    origin_x: float    # map position of the corner of cell 0
    origin_y: float
    data: list


class Outline(NamedTuple):
    """The robot's rectangle on the floor, metres from robot_base_link."""
    front: float
    rear: float
    half_width: float
    padding: float


def outline_clearance(x, y, yaw, outline, grid, cap):
    """Free distance from the robot's outline to the nearest blocked cell, at most cap.
    0 means a cell touches the outline or lies anywhere inside it. Unknown cells and cells
    outside the map are blocked. The distance can read up to 0.21 cells low, never high."""
    if grid.resolution <= 0 or len(grid.data) != grid.width * grid.height:
        raise ValueError("map size and data do not match")
    c, s = math.cos(yaw), math.sin(yaw)
    half_length = (outline.front + outline.rear) / 2 + outline.padding
    half_width = outline.half_width + outline.padding
    middle = (outline.front - outline.rear) / 2  # the rectangle's centre is not robot_base_link
    cx, cy = x + middle * c, y + middle * s
    half_cell = grid.resolution / 2
    spread = half_cell * (abs(c) + abs(s))       # half a cell, seen along the robot's axes
    box_x = half_length * abs(c) + half_width * abs(s)  # upright box around the turned rectangle
    box_y = half_length * abs(s) + half_width * abs(c)

    def cells(centre, half, origin):
        first = math.floor((centre - half - cap - origin) / grid.resolution)
        return range(first, math.floor((centre + half + cap - origin) / grid.resolution) + 1)

    nearest = cap
    for row in cells(cy, box_y, grid.origin_y):
        dy = grid.origin_y + (row + 0.5) * grid.resolution - cy
        for col in cells(cx, box_x, grid.origin_x):
            inside_map = 0 <= row < grid.height and 0 <= col < grid.width
            if inside_map and grid.data[row * grid.width + col] == 0:
                continue
            dx = grid.origin_x + (col + 0.5) * grid.resolution - cx
            ahead = abs(dx * c + dy * s) - half_length   # cell centre beyond the rectangle
            aside = abs(dy * c - dx * s) - half_width
            # Two rectangles overlap unless one of these four directions separates them.
            if (ahead < spread and aside < spread
                    and abs(dx) < box_x + half_cell and abs(dy) < box_y + half_cell):
                return 0.0
            to_centre = math.hypot(max(ahead, 0.0), max(aside, 0.0))
            nearest = min(nearest, max(0.0, to_centre - half_cell * math.sqrt(2)))
    return nearest


class ReachTable(NamedTuple):
    """Where the arm can grasp, one row per sideways offset of the object's front face.
    Metres from the arm axis: sideways is + to the robot's left, nearest/farthest are straight ahead.
    ponytail: one object height and no holes in the region. Add a height once T12.1 has a sweep."""
    sideways: tuple  # rising
    nearest: tuple
    farthest: tuple


def reach_margin(ahead, left, table):
    """Metres to the nearer reach limit. Negative means out of reach.
    Between two rows the stricter limits count."""
    if not table.sideways[0] <= left <= table.sideways[-1]:
        return -math.inf
    below = bisect_right(table.sideways, left) - 1  # the same row twice when left is exactly on it
    above = bisect_left(table.sideways, left)
    near = max(table.nearest[below], table.nearest[above])
    far = min(table.farthest[below], table.farthest[above])
    return min(ahead - near, far - ahead)


class Stop(NamedTuple):
    """How far from its goal the base really stops, metres, in the goal pose's own directions."""
    short: float  # + is behind the goal
    left: float   # + is to the robot's left


def stopped_at(pose, stop):
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return pose.x - stop.short * c - stop.left * s, pose.y - stop.short * s + stop.left * c


def front_face_from_arm(gap, arm_edge, half_depth, stop):
    """The object's nearest face seen from the arm axis after this stop: metres ahead, left.
    The object is treated as round, so the face is half_depth in front of its centre."""
    ahead = arm_edge + gap + half_depth + stop.short
    left = -stop.left
    to_face = 1 - half_depth / math.hypot(ahead, left)
    return ahead * to_face, left * to_face
