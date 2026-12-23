"""Choose where the base parks so the arm can reach an object (T12.2). Plain Python, no ROS."""
import math
import warnings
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


class Settings(NamedTuple):
    n_angles: int
    gaps: tuple
    arm_axis_x: float     # arm axis ahead of robot_base_link
    arm_edge: float       # arm axis to its black base front edge
    outline: Outline
    reach: ReachTable
    stops: tuple          # bad stops every pose must survive, on top of a perfect one
    clearance_cap: float  # free space beyond this earns nothing more
    travel_scale: float   # a drive this long scores 0
    weights: tuple        # reach margin, clearance, travel


class Ranked(NamedTuple):
    pose: Pose
    score: float
    reach_margin: float  # the worst over all stops, metres
    clearance: float     # the worst over all stops, metres


class Rejected(NamedTuple):
    pose: Pose
    reason: str


def _when(stop):
    parts = []
    if stop.short:
        parts.append(f"{abs(stop.short) * 100:.3g} cm {'short' if stop.short > 0 else 'too far'}")
    if stop.left:
        parts.append(f"{abs(stop.left) * 100:.3g} cm {'left' if stop.left > 0 else 'right'}")
    return " if it stops " + " and ".join(parts) if parts else ""


def _judge(pose, half_depth, grid, mask, cfg):
    """(worst reach margin, worst clearance), or the reason this pose is no good."""
    margin, clearance = math.inf, cfg.clearance_cap
    for stop in (Stop(0.0, 0.0), *cfg.stops):
        face = front_face_from_arm(pose.gap, cfg.arm_edge, half_depth, stop)
        margin = min(margin, reach_margin(*face, cfg.reach))
        if margin < 0:
            return "out of arm reach" + _when(stop)
        x, y = stopped_at(pose, stop)
        for layer, name in ((grid, "an obstacle"), (mask, "furniture")):
            if layer is None:
                continue
            free = outline_clearance(x, y, pose.yaw, cfg.outline, layer, cfg.clearance_cap)
            if free <= 0:
                return f"outline hits {name}" + _when(stop)
            clearance = min(clearance, free)
    return margin, clearance


def pick_parking_poses(object_xy, half_depth, robot_xy, grid, mask, cfg, *, real_robot):
    """Two lists: poses that pass every check, best first, and the rest with a reason each.

    object_xy is the object's centre and robot_xy the robot now, both in the map. grid is /map.
    mask marks furniture the scan misses, such as tabletops. It may be None in simulation, but
    on the real robot no mask means no pose. The folded arm is not checked (T1.18), and neither
    is the arm's path to the object.
    """
    ring = make_ring(*object_xy, cfg.arm_axis_x + cfg.arm_edge, half_depth, cfg.gaps, cfg.n_angles)
    if real_robot and mask is None:
        return [], [Rejected(pose, "no furniture mask") for pose in ring]

    # The best margin the table allows straight ahead, so every score term runs from 0 to 1.
    best_margin = max((far - near) / 2 for near, far in zip(cfg.reach.nearest, cfg.reach.farthest))
    ranked, rejected = [], []
    for pose in ring:
        verdict = _judge(pose, half_depth, grid, mask, cfg)
        if isinstance(verdict, str):
            rejected.append(Rejected(pose, verdict))
            continue
        margin, clearance = verdict
        # ponytail: straight-line distance. Use Nav2's path length when the caller has one.
        travel = math.dist(robot_xy, (pose.x, pose.y))
        terms = (margin / best_margin, clearance / cfg.clearance_cap,
                 max(0.0, 1 - travel / cfg.travel_scale))
        ranked.append(Ranked(pose, sum(w * t for w, t in zip(cfg.weights, terms)), margin, clearance))
    ranked.sort(key=lambda r: r.score, reverse=True)
    return ranked, rejected


def settings_from_config():
    """The parking_pose section of nav/nav_config.yaml, plus the arm mount from global_config.yaml."""
    from gappler_common import config  # here, because it needs PyYAML and the geometry does not
    c = config("nav", "parking_pose")
    if c["reach_is_placeholder"]:
        warnings.warn("parking_pose: the reach table is a PLACEHOLDER, not a measured one (T12.1)")
    shorts, lefts = c["stop_short_m"], c["stop_left_m"]
    if len(shorts) != len(lefts):
        raise ValueError("stop_short_m and stop_left_m need the same number of entries")
    return Settings(
        n_angles=c["ring_angles"], gaps=tuple(c["ring_gaps_m"]),
        arm_axis_x=c["geometry"]["arm_mount"]["xyz_m"][0], arm_edge=c["arm_axis_to_edge_m"],
        outline=Outline(c["outline_front_m"], c["outline_rear_m"], c["outline_half_width_m"],
                        c["outline_padding_m"]),
        reach=ReachTable(tuple(c["reach_sideways_m"]), tuple(c["reach_nearest_m"]),
                         tuple(c["reach_farthest_m"])),
        stops=tuple(Stop(short, left) for short, left in zip(shorts, lefts)),
        clearance_cap=c["clearance_cap_m"], travel_scale=c["travel_scale_m"],
        weights=(c["weight_reach_margin"], c["weight_clearance"], c["weight_travel"]))
