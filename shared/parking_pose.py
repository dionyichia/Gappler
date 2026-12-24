"""Choose where the base parks so the arm can reach an object (T12.2). Plain Python, no ROS."""
import csv
import math
import random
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
    turn: float = 0.0  # radians, + is turned to the left


def stopped_at(pose, stop):
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return pose.x - stop.short * c - stop.left * s, pose.y - stop.short * s + stop.left * c


def front_face_from_arm(gap, arm_axis_x, arm_edge, half_depth, stop):
    """The object's nearest face seen from the arm axis after this stop: metres ahead, left.
    The object is treated as round, so the face is half_depth in front of its centre."""
    # The object's centre from robot_base_link, along the goal heading and then the real one.
    x, y = arm_axis_x + arm_edge + gap + half_depth + stop.short, -stop.left
    c, s = math.cos(stop.turn), math.sin(stop.turn)
    ahead, left = x * c + y * s - arm_axis_x, y * c - x * s
    to_face = 1 - half_depth / math.hypot(ahead, left)
    return ahead * to_face, left * to_face


class Settings(NamedTuple):
    n_angles: int
    gaps: tuple
    arm_axis_x: float     # arm axis ahead of robot_base_link
    arm_edge: float       # arm axis to its black base front edge
    outline: Outline
    reach: ReachTable
    stops: tuple          # bad stops a ranked pose must survive, on top of a perfect one
    clearance_cap: float  # free space beyond this earns nothing more
    travel_scale: float   # a drive this long scores 0
    weights: tuple        # reach margin, clearance, travel


class Ranked(NamedTuple):
    pose: Pose
    score: float
    reach_margin: float  # the worst over all stops, metres
    clearance: float     # the worst over all stops, metres


class Risky(NamedTuple):
    pose: Pose
    survived: float  # share of the bad stops it survives, 0 to 1
    score: float     # as in Ranked, but for a perfect stop
    reason: str      # the first bad stop that breaks it


class Rejected(NamedTuple):
    pose: Pose
    reason: str


def _when(stop):
    parts = []
    if stop.short:
        parts.append(f"{abs(stop.short) * 100:.3g} cm {'short' if stop.short > 0 else 'too far'}")
    if stop.left:
        parts.append(f"{abs(stop.left) * 100:.3g} cm {'left' if stop.left > 0 else 'right'}")
    if stop.turn:
        parts.append(f"turned {abs(math.degrees(stop.turn)):.3g} degrees {'left' if stop.turn > 0 else 'right'}")
    return " if it stops " + " and ".join(parts) if parts else ""


def _check(pose, stop, half_depth, grid, mask, cfg):
    """(reach margin, clearance) after this stop, or the reason it is no good."""
    face = front_face_from_arm(pose.gap, cfg.arm_axis_x, cfg.arm_edge, half_depth, stop)
    margin = reach_margin(*face, cfg.reach)
    if margin < 0:
        return "out of arm reach" + _when(stop)
    x, y = stopped_at(pose, stop)
    clearance = cfg.clearance_cap
    for layer, name in ((grid, "an obstacle"), (mask, "furniture")):
        if layer is None:
            continue
        clearance = min(clearance, outline_clearance(x, y, pose.yaw + stop.turn, cfg.outline, layer,
                                                     cfg.clearance_cap))
        if clearance <= 0:
            return f"outline hits {name}" + _when(stop)
    return margin, clearance


def pick_parking_poses(object_xy, half_depth, robot_xy, grid, mask, cfg, *, real_robot):
    """Three lists: ranked poses survive every bad stop, best first. Risky ones work only if the base
    stops well, safest first: the caller decides whether to use one. Rejected ones never work.

    object_xy is the object's centre and robot_xy the robot now, both in the map. grid is /map.
    mask marks furniture the scan misses, such as tabletops. It may be None in simulation, but
    on the real robot no mask means no pose. The folded arm is not checked (T1.18), and neither
    is the arm's path to the object.
    """
    ring = make_ring(*object_xy, cfg.arm_axis_x + cfg.arm_edge, half_depth, cfg.gaps, cfg.n_angles)
    if real_robot and mask is None:
        return [], [], [Rejected(pose, "no furniture mask") for pose in ring]

    # The best margin the table allows straight ahead, so every score term runs from 0 to 1.
    best_margin = max((far - near) / 2 for near, far in zip(cfg.reach.nearest, cfg.reach.farthest))

    def score(pose, margin, clearance):
        # ponytail: straight-line distance. Use Nav2's path length when the caller has one.
        travel = math.dist(robot_xy, (pose.x, pose.y))
        terms = (margin / best_margin, clearance / cfg.clearance_cap,
                 max(0.0, 1 - travel / cfg.travel_scale))
        return sum(w * t for w, t in zip(cfg.weights, terms))

    ranked, risky, rejected = [], [], []
    for pose in ring:
        perfect = _check(pose, Stop(0.0, 0.0), half_depth, grid, mask, cfg)
        if isinstance(perfect, str):
            rejected.append(Rejected(pose, perfect))
            continue
        results = [_check(pose, stop, half_depth, grid, mask, cfg) for stop in cfg.stops]
        reasons = [r for r in results if isinstance(r, str)]
        if reasons:
            survived = 1 - len(reasons) / len(results)
            risky.append(Risky(pose, survived, score(pose, *perfect), reasons[0]))
            continue
        margin, clearance = map(min, zip(perfect, *results))  # the worst over all stops
        ranked.append(Ranked(pose, score(pose, margin, clearance), margin, clearance))
    ranked.sort(key=lambda r: r.score, reverse=True)
    risky.sort(key=lambda r: (r.survived, r.score), reverse=True)
    return ranked, risky, rejected


# The second ranking: by expected time, with the grasps counted from the T12.1 reach sweep.

class GraspShares(NamedTuple):
    """Share (0 to 1) of the grasp directions the arm can do, per place of the object's middle around the arm axis."""
    heights: tuple  # of the grasp above the floor, metres, rising
    aheads: tuple   # metres ahead of the arm axis, rising, evenly spaced
    lefts: tuple    # metres to the robot's left, rising, evenly spaced
    cells: dict     # (height, ahead, left) to share

    def at(self, height, ahead, left):
        """The nearest swept place. 0 outside the sweep, an error for a height that was not swept."""
        found = []
        for value, steps, name in ((height, self.heights, "height"), (ahead, self.aheads, "ahead"), (left, self.lefts, "left")):
            near = min(steps, key=lambda step: abs(step - value))
            room = (steps[1] - steps[0]) / 2 if len(steps) > 1 else 0.025
            if abs(near - value) > room + 1e-9:
                if name == "height":
                    raise ValueError(f"no reach sweep for a grasp {value:.2f} m above the floor")
                return 0.0
            found.append(near)
        return self.cells[tuple(found)]


def read_grasp_shares(path):
    """nav/reach_table.csv: one row per height and distance, one column per sideways place."""
    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    lefts = tuple(float(v) for v in rows[0][2:])
    cells = {(float(h), float(a), left): float(share) for h, a, *line in rows[1:] for left, share in zip(lefts, line, strict=True)}
    return GraspShares(tuple(sorted({k[0] for k in cells})), tuple(sorted({k[1] for k in cells})), lefts, cells)


class TimeSettings(NamedTuple):
    gaps: tuple          # as in Settings, but measured along the line from the arm axis to the object
    turns: tuple         # headings tried at each place, radians from facing the object
    shares: GraspShares
    draws: tuple         # stops drawn from the measured spread, to average the grasps over
    tries: int           # grasps tried before the robot gives up on this parking pose
    retry_s: float       # what giving up costs
    speed: float         # driving speed, m/s
    shortlist: int       # stop looking after this many safe poses


class Timed(NamedTuple):
    pose: Pose
    seconds: float  # expected: the drive, plus the chance of failing times retry_s
    fails: float    # chance that none of the tried grasps works, 0 to 1


def make_turned_ring(object_x, object_y, cfg, half_depth, t):
    """Every place of the arm axis around the object, with several headings at each."""
    ring = []
    for i in range(cfg.n_angles):
        towards = 2 * math.pi * i / cfg.n_angles
        for gap in t.gaps:
            away = cfg.arm_edge + gap + half_depth
            axis_x, axis_y = object_x - away * math.cos(towards), object_y - away * math.sin(towards)
            for turn in t.turns:
                yaw = towards + turn
                ring.append(Pose(axis_x - cfg.arm_axis_x * math.cos(yaw), axis_y - cfg.arm_axis_x * math.sin(yaw), yaw, gap))
    return ring


def object_from_arm(object_xy, pose, stop, arm_axis_x):
    """The object's middle seen from the arm axis after this stop: metres ahead, left."""
    x, y = stopped_at(pose, stop)
    dx, dy, yaw = object_xy[0] - x, object_xy[1] - y, pose.yaw + stop.turn
    c, s = math.cos(yaw), math.sin(yaw)
    return dx * c + dy * s - arm_axis_x, dy * c - dx * s


def _outline_hit(pose, stop, layers, cfg):
    """What the outline touches after this stop, or None."""
    x, y = stopped_at(pose, stop)
    for layer, name in layers:
        if layer is not None and outline_clearance(x, y, pose.yaw + stop.turn, cfg.outline, layer, 0.01) <= 0:
            return f"outline hits {name}" + _when(stop)
    return None


def rank_by_time(object_xy, grasp_height, half_depth, robot_xy, grid, mask, cfg, t, *, real_robot):
    """Like pick_parking_poses, with the same three lists, but the ranked poses are Timed: least expected time first.

    grasp_height is the object's middle above the floor. A pose is ranked if no bad stop makes it touch anything, and the
    search ends after t.shortlist of them, so poses worse than those are in no list.
    ponytail: a straight-line drive, and each tried grasp works or not on its own. Fit both to logged runs when there are some.
    """
    ring = make_turned_ring(*object_xy, cfg, half_depth, t)
    if real_robot and mask is None:
        return [], [], [Rejected(pose, "no furniture mask") for pose in ring]
    layers = (grid, "an obstacle"), (mask, "furniture")
    timed, ranked, risky, rejected = [], [], [], []
    for pose in ring:
        shares = [t.shares.at(grasp_height, *object_from_arm(object_xy, pose, stop, cfg.arm_axis_x)) for stop in t.draws]
        fails = sum((1 - share) ** t.tries for share in shares) / len(shares)
        if not any(shares):
            rejected.append(Rejected(pose, "out of arm reach"))
            continue
        timed.append(Timed(pose, math.dist(robot_xy, pose[:2]) / t.speed + fails * t.retry_s, fails))
    timed.sort(key=lambda r: r.seconds)
    for r in timed:  # the outline check is the slow part, so it runs best first and stops early
        if len(ranked) == t.shortlist:
            break
        hit = _outline_hit(r.pose, Stop(0.0, 0.0), layers, cfg)
        if hit:
            rejected.append(Rejected(r.pose, hit))
            continue
        hits = [h for h in (_outline_hit(r.pose, stop, layers, cfg) for stop in cfg.stops) if h]
        if hits:
            risky.append(Risky(r.pose, 1 - len(hits) / len(cfg.stops), -r.seconds, hits[0]))
        else:
            ranked.append(r)
    risky.sort(key=lambda r: (r.survived, r.score), reverse=True)
    return ranked, risky, rejected


def pick_from_table(object_xy, grasp_height, half_depth, robot_xy, grid, mask, cfg, t, turn_weight, *, real_robot):
    """pick_parking_poses with two changes: the reach term is the share of grasps in the swept table, and the headings of
    t.turns are tried at each place. Same three lists. In a Ranked, reach_margin is that share, not metres.

    turn_weight is what the largest turn costs, so straight-on wins unless a turn clearly helps. The search ends once
    nothing left can beat the best t.shortlist poses, so poses worse than those are in no list.
    """
    ring = make_turned_ring(*object_xy, cfg, half_depth, t._replace(gaps=cfg.gaps))
    if real_robot and mask is None:
        return [], [], [Rejected(pose, "no furniture mask") for pose in ring]
    layers = [layer for layer in (grid, mask) if layer is not None]
    best_share = max(share for (height, *_), share in t.shares.cells.items()
                     if height == min(t.shares.heights, key=lambda h: abs(h - grasp_height))) or 1.0
    most = max(map(abs, t.turns)) or 1.0

    def share(pose, stop):
        return t.shares.at(grasp_height, *object_from_arm(object_xy, pose, stop, cfg.arm_axis_x))

    def score(pose, grasps, clearance):
        towards = math.atan2(object_xy[1] - pose.y - cfg.arm_axis_x * math.sin(pose.yaw),
                             object_xy[0] - pose.x - cfg.arm_axis_x * math.cos(pose.yaw))
        terms = (grasps / best_share, clearance / cfg.clearance_cap,
                 max(0.0, 1 - math.dist(robot_xy, pose[:2]) / cfg.travel_scale))
        turned = abs(math.remainder(pose.yaw - towards, 2 * math.pi)) / most
        return sum(w * v for w, v in zip(cfg.weights, terms)) - turn_weight * turned

    todo, ranked, risky, rejected = [], [], [], []
    for pose in ring:
        perfect = share(pose, Stop(0.0, 0.0))
        if perfect <= 0:
            rejected.append(Rejected(pose, "out of arm reach"))
            continue
        after = [share(pose, stop) for stop in cfg.stops]
        todo.append((score(pose, min([perfect, *after]), cfg.clearance_cap), pose, perfect, after))
    todo.sort(key=lambda row: -row[0])
    for bound, pose, perfect, after in todo:  # bound: its score if it had all the free space that counts
        if len(ranked) >= t.shortlist and sorted((r.score for r in ranked), reverse=True)[t.shortlist - 1] >= bound:
            break
        hit = _outline_hit(pose, Stop(0.0, 0.0), ((grid, "an obstacle"), (mask, "furniture")), cfg)
        if hit:
            rejected.append(Rejected(pose, hit))
            continue
        reasons = []
        for stop, grasps in zip(cfg.stops, after):
            reason = "out of arm reach" + _when(stop) if grasps <= 0 else _outline_hit(
                pose, stop, ((grid, "an obstacle"), (mask, "furniture")), cfg)
            reasons += [reason] if reason else []
        if reasons:
            risky.append(Risky(pose, 1 - len(reasons) / len(cfg.stops), score(pose, perfect, 0.0), reasons[0]))
            continue
        clearance = min(outline_clearance(*stopped_at(pose, stop), pose.yaw + stop.turn, cfg.outline, layer, cfg.clearance_cap)
                        for stop in (Stop(0.0, 0.0), *cfg.stops) for layer in layers)
        grasps = min([perfect, *after])
        ranked.append(Ranked(pose, score(pose, grasps, clearance), grasps, clearance))
    ranked.sort(key=lambda r: r.score, reverse=True)
    risky.sort(key=lambda r: (r.survived, r.score), reverse=True)
    return ranked, risky, rejected


def time_settings_from_config():
    """The time_ values in the parking_pose section of nav/nav_config.yaml."""
    from gappler_common import ROOT, config
    c = config("nav", "parking_pose")
    dice = random.Random(0)  # the same draws every time, so the same room always gives the same pose
    spread = [(c[f"time_stop_{name}_mean"], c[f"time_stop_{name}_spread"]) for name in ("short_m", "left_m", "turn_rad")]
    return TimeSettings(
        gaps=tuple(c["time_gaps_m"]), turns=tuple(math.radians(v) for v in c["time_turns_deg"]),
        shares=read_grasp_shares(ROOT / c["time_reach_table"]),
        draws=tuple(Stop(*(dice.gauss(*one) for one in spread)) for _ in range(c["time_draws"])),
        tries=c["time_grasps_tried"], retry_s=c["time_retry_s"], speed=c["time_drive_speed_mps"], shortlist=c["time_shortlist"])


def settings_from_config():
    """The parking_pose section of nav/nav_config.yaml, plus the arm mount from global_config.yaml."""
    from gappler_common import config  # here, because it needs PyYAML and the geometry does not
    c = config("nav", "parking_pose")
    if c["reach_is_placeholder"]:
        warnings.warn("parking_pose: the reach table is a PLACEHOLDER, not a measured one (T12.1)")
    columns = c["stop_short_m"], c["stop_left_m"], c["stop_turn_rad"]
    if len({len(column) for column in columns}) != 1:
        raise ValueError("stop_short_m, stop_left_m and stop_turn_rad need the same number of entries")
    return Settings(
        n_angles=c["ring_angles"], gaps=tuple(c["ring_gaps_m"]),
        arm_axis_x=c["geometry"]["arm_mount"]["xyz_m"][0], arm_edge=c["arm_axis_to_edge_m"],
        outline=Outline(c["outline_front_m"], c["outline_rear_m"], c["outline_half_width_m"],
                        c["outline_padding_m"]),
        reach=ReachTable(tuple(c["reach_sideways_m"]), tuple(c["reach_nearest_m"]),
                         tuple(c["reach_farthest_m"])),
        stops=tuple(Stop(*stop) for stop in zip(*columns)),
        clearance_cap=c["clearance_cap_m"], travel_scale=c["travel_scale_m"],
        weights=(c["weight_reach_margin"], c["weight_clearance"], c["weight_travel"]))
