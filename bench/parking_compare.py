"""Compare the ways to choose a parking pose on many random rooms, on paper: no ROS, no Gazebo (T12.2).

Each rule picks one pose per room from the same map. The pose is then judged by things no rule scores:
  1. can the robot get there: a path at least as wide as the robot, over the map
  2. does the robot's real outline touch anything after each of many stops MEASURED in simulation (bench/parking_stops.csv)
  3. which of the grasps square to this box's own faces the arm can do there: exact joint angles over the whole 10 cm
     straight way in, with the arm, as thick lines, clear of the table and of what stands around it
A stop counts as a success if it touches nothing and at least one grasp works.
Not judged: Nav2's driving, the camera's view, the way from the driving pose to the grasp, a real gripper.

  python3 bench/parking_compare.py ROOMS FIRST_SEED OUT.csv [RULE...]      needs PyYAML
ROOMS is per kind of room, 4 kinds. Tune on seeds from 100000 up and compare on seeds below that.
200 rooms with all rules take about 2.5 minutes on 4 cores.
"""
import csv
import math
import random
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "shared"), str(ROOT / "bench")]

import park_reach_scene as ps  # noqa: E402
import parking_pose as pp  # noqa: E402
import reach_sweep as rs  # noqa: E402
from sim_footprint import box, clearance  # noqa: E402

KINDS = ("narrow", "deep", "clutter", "table_end")
RULES = ("picker", "picker_far", "picker_turns", "picker_both", "table_picker", "table_far", "time", "time_far", "nearest")
FALLBACK_GAP = 0.45              # Dion's estimate of the farthest gap that still leaves front grasps
SIZE, RES = 120, 0.05            # a 6 x 6 m room, 5 cm cells
ARM_X, ARM_Z = 0.10, 0.558       # the arm where the simulation puts it, base_link above the floor
ROBOT = (-0.26, 0.23, 0.19)      # rear, front, half width: the outline without padding
STOPS_PER_ROOM = 30
# Half thickness of the arm and of the hand. Thinner than the real arm (about 5 cm) on purpose: with these, 4000 grasps of
# the MoveIt sweep (T12.1) get the same answer here. With 5 and 3 cm this check refused 4 in 10 that MoveIt allows.
ARM_RADIUS, HAND_RADIUS = 0.03, 0.02
KEEP_AWAY = 0.01                 # as in the arm's planning: nothing closer than this


def make_room(kind, seed):
    """(scene, table height). The robot stands at (-1.2, 0) and has free floor around it."""
    dice = random.Random(f"{kind} {seed}")
    while True:
        length, width = dice.uniform(1.0, 1.6), dice.uniform(0.6, 0.9)
        along = dice.uniform(-0.35, 0.35) * length
        inset = dice.uniform(0.08, 0.16)
        if kind == "deep":
            inset = dice.uniform(0.18, 0.30)
        if kind == "table_end":
            along = dice.choice((-1, 1)) * (length / 2 - dice.uniform(0.05, 0.12))
        table_xy = dice.uniform(0.9, 2.2), dice.uniform(-1.3, 1.3)
        turned = dice.uniform(-150, -30)
        scene = ps._scene(table_xy, turned, along, inset, dice.uniform(0, 90), size=(length, width))
        table, (bx, by, _) = box(*table_xy, length, width, scene.table[2]), scene.box
        clutter = []
        if kind == "narrow":  # two boxes on both sides of the box's nearest table edge, with a gap the robot just fits
            half, back = dice.uniform(0.30, 0.45), inset + dice.uniform(0.25, 0.45)
            yaw = scene.table[2]
            for side in (-1, 1):
                size = dice.uniform(0.25, 0.4)
                u, v = side * (half + size * 0.6), -back
                clutter.append((bx + u * math.cos(yaw) - v * math.sin(yaw), by + u * math.sin(yaw) + v * math.cos(yaw), size, size))
        for _ in range({"clutter": 6, "narrow": 1}.get(kind, dice.randint(0, 2))):
            clutter.append((dice.uniform(-0.3, 2.7), dice.uniform(-2.5, 2.5), dice.uniform(0.2, 0.5), dice.uniform(0.2, 0.5)))
        shapes = [box(*c) for c in clutter]
        far_from_start = all(clearance(ROBOT, (-ps.BACK_UP, 0.0, 0.0), s) > 0.35 for s in (table, *shapes))
        inside = all(abs(v) < 2.95 for corner in (*table, *(p for s in shapes for p in s)) for v in corner)
        apart = all(clearance((-c[2] / 2, c[2] / 2, c[3] / 2), (c[0], c[1], 0.0), table) > 0.02 for c in clutter)
        if far_from_start and inside and apart:
            return scene._replace(clutter=tuple(clutter)), dice.uniform(0.65, 0.85)


def cells_near(shapes, half_x, half_y, reach):
    """Every cell whose half_x by half_y rectangle, or a circle of radius reach around its middle, touches a shape."""
    found = set()
    for shape in shapes:
        cols, rows = (range(max(0, int((min(v) - reach + 3) / RES) - 1), min(SIZE, int((max(v) + reach + 3) / RES) + 2)) for v in zip(*shape))
        for row in rows:
            for col in cols:
                if clearance((-half_x, half_x, half_y), (-3 + (col + 0.5) * RES, -3 + (row + 0.5) * RES, 0.0), shape) <= reach:
                    found.add(row * SIZE + col)
    return found


def paint(shapes):
    """A perfect map: every cell one of the shapes touches is blocked, and so is the edge of the room."""
    blocked = cells_near(shapes, RES / 2, RES / 2, 0.0)
    edge = (0, SIZE - 1)
    return pp.Grid(RES, SIZE, SIZE, -3.0, -3.0,
                   [100 if i in blocked or i % SIZE in edge or i // SIZE in edge else 0 for i in range(SIZE * SIZE)])


def reachable_floor(shapes, start):
    """Cells a circle as wide as the robot can roll to from the start."""
    blocked = cells_near(shapes, 0.001, 0.001, ROBOT[2])
    seen, todo = set(), [int((start[1] + 3) / RES) * SIZE + int((start[0] + 3) / RES)]
    while todo:
        i = todo.pop()
        if i in seen or i in blocked or not (4 <= i % SIZE < SIZE - 4 and 4 <= i // SIZE < SIZE - 4):
            continue
        seen.add(i)
        todo += (i + 1, i - 1, i + SIZE, i - SIZE)
    return seen


def with_placeholder_reach(object_xy, half_depth, robot_xy, grid, mask, cfg, t, turn_weight):
    """The current picker as a control: its own score and hand-set reach limits, with turned headings (turn_weight) or
    without (None). The limits end at a gap of 0.45 m, so with that gap they move out by the 4 cm between the two farthest gaps:
    else no 0.45 m pose could survive a bad stop."""
    if cfg.gaps == (FALLBACK_GAP,):
        cfg = cfg._replace(reach=cfg.reach._replace(farthest=tuple(v + FALLBACK_GAP - 0.41 for v in cfg.reach.farthest)))
    ring = pp.make_turned_ring(*object_xy, cfg, half_depth, t._replace(gaps=cfg.gaps, turns=(0.0,) if turn_weight is None else t.turns))
    most = max(map(abs, t.turns))
    best_margin = max((far - near) / 2 for near, far in zip(cfg.reach.nearest, cfg.reach.farthest))
    ranked, risky = [], []
    for pose in ring:
        results = []
        for stop in (pp.Stop(0.0, 0.0), *cfg.stops):
            ahead, left = pp.object_from_arm(object_xy, pose, stop, cfg.arm_axis_x)
            shrink = 1 - half_depth / math.hypot(ahead, left)  # the limits are for the box's near face
            margin = pp.reach_margin(ahead * shrink, left * shrink, cfg.reach)
            x, y = pp.stopped_at(pose, stop)
            free = 0.0 if margin < 0 else min(pp.outline_clearance(x, y, pose.yaw + stop.turn, cfg.outline, layer, cfg.clearance_cap)
                                              for layer in (grid, mask))
            results.append((margin, free))
            if len(results) == 1 and free <= 0:
                break
        good = [r for r in results if r[1] > 0]
        if results[0][1] <= 0:
            continue
        margin, free = map(min, zip(*good))
        towards = math.atan2(object_xy[1] - pose.y - cfg.arm_axis_x * math.sin(pose.yaw), object_xy[0] - pose.x - cfg.arm_axis_x * math.cos(pose.yaw))
        terms = margin / best_margin, free / cfg.clearance_cap, max(0.0, 1 - math.dist(robot_xy, pose[:2]) / cfg.travel_scale)
        score = sum(w * v for w, v in zip(cfg.weights, terms)) - (turn_weight or 0.0) * abs(math.remainder(pose.yaw - towards, 2 * math.pi)) / most
        if len(good) == len(results):
            ranked.append(pp.Ranked(pose, score, margin, free))
        else:
            risky.append(pp.Risky(pose, (len(good) - 1) / len(cfg.stops), score, ""))
    return sorted(ranked, key=lambda r: -r.score), sorted(risky, key=lambda r: (-r.survived, -r.score))


def choose(rule, scene, top, grid, mask, cfg, t, turn_weight):
    """(pose, safe or risky, seconds it took), or (None, reason, seconds)."""
    began, args = time.perf_counter(), (ps.BOX_SIDE / 2, (-ps.BACK_UP, 0.0), grid, mask)
    if rule.endswith("_far") or rule == "picker_both":  # the same rule, and one farther gap only where it finds nothing safe
        near = {"table_far": "table_picker", "time_far": "time", "picker_far": "picker", "picker_both": "picker_turns"}[rule]
        first = choose(near, scene, top, grid, mask, cfg, t, turn_weight)
        if first[1] == "safe":
            return first
        far = (FALLBACK_GAP,)
        second = choose(near, scene, top, grid, mask, cfg._replace(gaps=far), t._replace(gaps=far), turn_weight)
        return (*(second if second[1] == "safe" or not first[0] else first)[:2], first[2] + second[2])
    if rule in ("time", "table_picker"):
        height = top + ps.BOX_HEIGHT / 2
        ranked, risky, _ = (pp.rank_by_time(scene.box[:2], height, *args, cfg, t, real_robot=False) if rule == "time" else
                            pp.pick_from_table(scene.box[:2], height, *args, cfg, t, turn_weight, real_robot=False))
    elif rule == "picker_turns" or cfg.gaps == (FALLBACK_GAP,):
        ranked, risky = with_placeholder_reach(scene.box[:2], *args, cfg, t, turn_weight if rule == "picker_turns" else None)
    else:
        if rule == "nearest":
            cfg = cfg._replace(stops=(), weights=(0.0, 0.0, 1.0))
        ranked, risky, _ = pp.pick_parking_poses(scene.box[:2], *args, cfg, real_robot=False)
    took = time.perf_counter() - began
    return (((ranked or risky)[0].pose, "safe" if ranked else "risky", took) if ranked or risky else (None, "no pose", took))


def arm_lines(joints):
    """The arm as (from, to, radius) in base_link: upper arm, forearm, hand."""
    position, rows, points = (0.0, 0.0, 0.0), rs.rz(0), []
    for (xyz, *_), fixed, q in zip(rs.CHAIN, rs.FIXED, joints):
        position = tuple(a + b for a, b in zip(position, rs.turn(rows, xyz)))
        rows = rs.mul(rs.mul(rows, fixed), rs.rz(q))
        points.append(position)
    tip = tuple(p + rs.TIP * r[2] for p, r in zip(position, rows))
    return (points[1], points[2], ARM_RADIUS), (points[2], points[3], ARM_RADIUS), (points[3], tip, HAND_RADIUS)


def arm_touches(joints, blocks):
    """Does the arm come too close to a block? blocks: (centre x, y, yaw, length, width, bottom, top) in base_link."""
    for start, end, radius in arm_lines(joints):
        for k in range(9):
            x, y, z = (a + (b - a) * k / 8 for a, b in zip(start, end))
            for bx, by, yaw, length, width, low, high in blocks:
                c, s = math.cos(yaw), math.sin(yaw)
                u, v = (x - bx) * c + (y - by) * s, (y - by) * c - (x - bx) * s
                away = (max(0.0, abs(u) - length / 2), max(0.0, abs(v) - width / 2), max(0.0, low - z, z - high))
                if math.hypot(*away) < radius + KEEP_AWAY:
                    return True
    return False


def blocks_from(robot, scene, top):
    """The table top and the floor boxes as base_link sees them. The robot looks along -x of base_link."""
    c, s = math.cos(robot[2]), math.sin(robot[2])
    found = []
    for x, y, yaw, length, width, low, high in ((*scene.table, top - ps.TABLE_THICK, top),
                                                *((x, y, 0.0, sx, sy, 0.0, ps.CLUTTER_HEIGHT) for x, y, sx, sy in scene.clutter)):
        dx, dy = x - robot[0], y - robot[1]
        found.append((ARM_X - (dx * c + dy * s), -(dy * c - dx * s), yaw - robot[2], length, width, low - ARM_Z, high - ARM_Z))
    return found


def grasps_that_work(robot, scene, top):
    """(how many, of how many) grasps square to the box's own faces the arm can do from here."""
    c, s = math.cos(robot[2]), math.sin(robot[2])
    dx, dy = scene.box[0] - robot[0], scene.box[1] - robot[1]
    ahead, left, blocks = dx * c + dy * s - ARM_X, dy * c - dx * s, blocks_from(robot, scene, top)
    good = total = 0
    for quarter in range(4):
        yaw = math.degrees(math.remainder(scene.box[2] + quarter * math.pi / 2 - robot[2], 2 * math.pi))
        if abs(yaw) > 90:
            continue
        for tilt in (0, 30, 60, 90):
            total += 1
            point = (ahead, left, top + ps.BOX_HEIGHT / 2 + ps.lift(tilt) - ARM_Z)
            good += any(not any(arm_touches(q, blocks) for q in way) for _, way in rs.ways_in(point, tilt, yaw))
    return good, total


def judge(pose, scene, top, shapes, floor, stops):
    """What happens at this pose after each stop: shares of the stops, and the mean number of grasps that work."""
    cell = int((pose.y + 3) / RES) * SIZE + int((pose.x + 3) / RES)
    touched, reached, grasps, closest = 0, 0, 0, []
    for stop in stops:
        robot = (*pp.stopped_at(pose, stop), pose.yaw + stop.turn)
        closest.append(min(clearance(ROBOT, robot, shape) for shape in shapes))
        if closest[-1] == 0:
            touched += 1
            continue
        good = grasps_that_work(robot, scene, top)[0]
        reached += good > 0
        grasps += good
    n = len(stops)
    get_there = cell in floor
    return dict(get_there=int(get_there), touched=touched / n, success=reached / n if get_there else 0.0, grasps=grasps / n,
                closest_m=sum(closest) / n, closest_worst_m=min(closest))


def read_stops():
    with open(ROOT / "bench/parking_stops.csv", newline="") as f:
        return [pp.Stop(float(r["short_cm"]) / 100, float(r["left_cm"]) / 100, math.radians(float(r["turn_deg"])))
                for r in csv.DictReader(f)]


def one_room(job):
    kind, seed, rules, cfg, t, turn_weight = job
    scene, top = make_room(kind, seed)
    table = box(*scene.table[:2], *scene.table[3:], scene.table[2])
    clutter = [box(*c) for c in scene.clutter]
    grid, mask = paint(clutter), paint([table])
    floor = reachable_floor([table, *clutter], (-ps.BACK_UP, 0.0))
    stops = random.Random(f"stops {kind} {seed}").choices(read_stops(), k=STOPS_PER_ROOM)  # the same for every rule
    rows = []
    for rule in rules:
        pose, note, took = choose(rule, scene, top, grid, mask, cfg, t, turn_weight)
        row = dict(kind=kind, seed=seed, rule=rule, note=note, choose_s=round(took, 3))
        if pose:
            towards = math.atan2(scene.box[1] - pose.y - ARM_X * math.sin(pose.yaw), scene.box[0] - pose.x - ARM_X * math.cos(pose.yaw))
            row |= dict(x=round(pose.x, 3), y=round(pose.y, 3), yaw_deg=round(math.degrees(pose.yaw), 1), gap_m=pose.gap,
                        turn_deg=round(math.degrees(math.remainder(pose.yaw - towards, 2 * math.pi))),
                        drive_m=round(math.dist(pose[:2], (-ps.BACK_UP, 0.0)), 2), **judge(pose, scene, top, [table, *clutter], floor, stops))
        rows.append(row)
    return rows


FIELDS = ["kind", "seed", "rule", "note", "choose_s", "x", "y", "yaw_deg", "gap_m", "turn_deg", "drive_m", "get_there", "touched", "success", "grasps", "closest_m", "closest_worst_m"]


def settings():
    from gappler_common import config
    return (pp.settings_from_config()._replace(arm_axis_x=ARM_X), pp.time_settings_from_config(),
            config("nav", "parking_pose")["table_turn_weight"])


def summary(rows):
    lines = []
    for kind in ("all", *KINDS):
        for rule in RULES:
            R = [r for r in rows if r["rule"] == rule and kind in ("all", r["kind"])]
            P = [r for r in R if "success" in r]
            if not P:
                continue
            mean = lambda k, among=P: sum(r[k] for r in among) / len(among)
            lines.append(f"{kind:10} {rule:13} rooms {len(R):4}  no pose {len(R) - len(P):3}  cannot get there {sum(not r['get_there'] for r in P):3}"
                         f"  success {100 * sum(r['success'] for r in P) / len(R):5.1f}%  touches {100 * mean('touched'):4.1f}%"
                         f"  grasps {mean('grasps'):4.2f}  turned {sum(r['turn_deg'] != 0 for r in P):3}  drive {mean('drive_m'):.2f} m  free {100 * mean('closest_m'):.1f} cm"
                         f"  choosing {max(r['choose_s'] for r in R):.2f} s at most")
    return "\n".join(lines)


def run(rooms, first, rules=RULES, change=lambda cfg, t, w: (cfg, t, w), workers=4):
    cfg, t, w = change(*settings())
    jobs = [(kind, seed, rules, cfg, t, w) for seed in range(first, first + rooms) for kind in KINDS]
    with ProcessPoolExecutor(workers) as pool:
        return [row for rows in pool.map(one_room, jobs, chunksize=4) for row in rows]


if __name__ == "__main__":
    found = run(int(sys.argv[1]), int(sys.argv[2]), tuple(sys.argv[4:]) or RULES)
    with open(sys.argv[3], "w", newline="") as f:
        out = csv.DictWriter(f, FIELDS)
        out.writeheader()
        out.writerows(found)
    print(summary(found))
