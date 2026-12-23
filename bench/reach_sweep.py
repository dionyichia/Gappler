"""Which grasps the RM65 can make around it (T12.1): the arm's exact joint angles and the grid to sweep. No ROS.

Joints 4 to 6 meet in one point, and so do joints 1 and 2. So every solution follows from a formula: an empty list
means the arm cannot get there, not that a search gave up. Collisions are MoveIt's job (nodes/run_reach_sweep.py).
"""
import csv
import math
import sys

H = math.pi / 2
# One row per joint of rm_65.urdf.xacro: where it sits on the link before (xyz, rpy) and its limit, both ways, in rad.
CHAIN = (((0.0, 0.0, 0.2405), (0, 0, 0), 3.1), ((0.0, 0.0, 0.0), (H, -H, 0), 2.268), ((0.256, 0.0, 0.0), (0, 0, H), 2.355),
         ((0.0, -0.21, 0.0), (H, 0, 0), 3.1), ((0.0, 0.0, 0.0), (-H, 0, 0), 2.233), ((0.0, -0.144, 0.0), (H, 0, 0), 6.28))
SHOULDER_Z, UPPER, FORE, WRIST = CHAIN[0][0][2], CHAIN[2][0][0], -CHAIN[3][0][1], -CHAIN[5][0][1]
TIP = 0.1475            # Link6 to grasp_frame, rm_65_w_gripper.urdf.xacro
APPROACHES = (0.10, 0.05, 0.0)  # straight ways in to try, metres. 0.10 is pregrasp_distance_m in grasp/grasp_config.yaml
STEPS = 5               # points checked on the way in, the grasp included
MAX_JUMP = 1.0          # rad. A joint that turns more between two steps has flipped to another solution

# The grid. A point is where the fingertips' middle goes: metres ahead of the arm axis and to the robot's left.
AHEAD = tuple(round(0.275 + 0.025 * i, 3) for i in range(15))     # to 0.625
LEFT = tuple(round(-0.30 + 0.05 * i, 2) for i in range(13))
TABLES = (0.65, 0.70, 0.75, 0.80, 0.85)  # table tops above the floor
ABOVE_TABLE = 0.05      # the fingertips' middle above the table: half way up a 10 cm object
TILTS = (0, 30, 45, 60, 90)              # 0 front grasp, 90 top grasp, degrees
YAWS = (-90, -60, -30, 0, 30, 60, 90)    # approach direction against the robot's heading, + to its left


def mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def turn(a, v):
    return tuple(sum(a[i][k] * v[k] for k in range(3)) for i in range(3))


def flip(a):
    return tuple(zip(*a))


def rx(t):
    c, s = math.cos(t), math.sin(t)
    return (1, 0, 0), (0, c, -s), (0, s, c)


def ry(t):
    c, s = math.cos(t), math.sin(t)
    return (c, 0, s), (0, 1, 0), (-s, 0, c)


def rz(t):
    c, s = math.cos(t), math.sin(t)
    return (c, -s, 0), (s, c, 0), (0, 0, 1)


FIXED = [mul(mul(rz(y), ry(p)), rx(r)) for _, (r, p, y), _ in CHAIN]


def fk(joints):
    """Link6 in base_link: (position, rotation as three rows)."""
    position, rows = (0.0, 0.0, 0.0), rz(0)
    for (xyz, *_), fixed, q in zip(CHAIN, FIXED, joints):
        position = tuple(a + b for a, b in zip(position, turn(rows, xyz)))
        rows = mul(mul(rows, fixed), rz(q))
    return position, rows


def ik(position, rows):
    """Every way to put Link6 there within the joint limits, up to 8."""
    found = []
    x, y, z = (p - WRIST * r[2] for p, r in zip(position, rows))  # where joints 4 to 6 meet
    z -= SHOULDER_Z
    out = math.hypot(x, y)
    bend = (out * out + z * z - UPPER ** 2 - FORE ** 2) / (2 * UPPER * FORE)
    if abs(bend) > 1:
        return found
    for q1, r in ((math.atan2(y, x), out), (math.atan2(-y, -x), -out)):
        for q3 in (math.acos(bend), -math.acos(bend)):
            q2 = math.atan2(r, z) - math.atan2(FORE * math.sin(q3), UPPER + FORE * math.cos(q3))
            q2 = math.remainder(q2, 2 * math.pi)
            before = rz(0)
            for fixed, q in zip(FIXED, (q1, -q2, -q3)):
                before = mul(mul(before, fixed), rz(q))
            n = mul(mul(flip(before), rows), rx(-H))  # = ry(-q4) rz(q5) ry(-q6)
            q5 = math.acos(max(-1.0, min(1.0, n[1][1])))
            if math.sin(q5) < 1e-6:
                wrists = [(0.0, 0.0, -math.atan2(n[0][2], n[0][0]))] if n[1][1] > 0 else []
            else:
                q4, q6 = -math.atan2(n[2][1], -n[0][1]), -math.atan2(n[1][2], n[1][0])
                wrists = [(q4, q5, q6), (math.remainder(q4 + math.pi, 2 * math.pi), -q5, math.remainder(q6 + math.pi, 2 * math.pi))]
            for wrist in wrists:
                q = (q1, -q2, -q3, *wrist)  # joints 2 and 3 lean the arm towards -x when positive
                if all(abs(v) <= limit for v, (*_, limit) in zip(q, CHAIN)):
                    found.append(q)
    return found


def margin(joints):
    """Radians left to the nearest limit. Joint 6 can turn twice round, so it hardly counts."""
    return min(limit - abs(v) for v, (*_, limit) in zip(joints, CHAIN))


def grasp(point, tilt_deg, yaw_deg, side):
    """The Link6 pose that puts the fingertips' middle at (ahead, left, up from base_link). side 1 or -1: the same grasp
    with the hand turned by half a turn. The robot looks along -x of base_link."""
    yaw, t = math.pi + math.radians(yaw_deg), math.radians(tilt_deg)
    z = (math.cos(yaw) * math.cos(t), math.sin(yaw) * math.cos(t), -math.sin(t))
    x = (-side * math.sin(yaw), side * math.cos(yaw), 0.0)  # the fingers close along Link6 x
    y = (z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
    centre = (-point[0], -point[1], point[2])
    return tuple(p - TIP * d for p, d in zip(centre, z)), tuple(zip(x, y, z))


def ways_in(point, tilt_deg, yaw_deg, approach=APPROACHES[0]):
    """[(joint margin, joints from `approach` metres away to the grasp)], the roomiest first. No collision check."""
    ways = []
    for side in (1, -1):
        position, rows = grasp(point, tilt_deg, yaw_deg, side)
        spots = [ik(tuple(p - approach * k / (STEPS - 1) * r[2] for p, r in zip(position, rows)), rows) for k in range(1, STEPS) if approach]
        for end in ik(position, rows):
            steps = [end]
            for spot in spots:
                if not spot:
                    break
                jump, near = min((max(abs(math.remainder(a - b, 2 * math.pi)) for a, b in zip(q, steps[-1])), q) for q in spot)
                if jump >= MAX_JUMP:
                    break
                steps.append(near)
            else:
                ways.append((min(map(margin, steps)), steps[::-1]))
    return sorted(ways, key=lambda way: -way[0])


def write_table(sweep_csv, table_csv):
    """The table the parking pose picker reads: the share of directions within 60 deg of ahead, all tilts, that work with
    the full straight way in. One row per grasp height and distance, one column per sideways place."""
    count = {}
    with open(sweep_csv, newline="") as f:
        for r in csv.DictReader(f):
            if abs(int(r["yaw_deg"])) <= 60:
                n = count.setdefault((round(float(r["table_m"]) + ABOVE_TABLE, 3), float(r["ahead_m"]), float(r["left_m"])), [0, 0])
                n[0] += r["result"] == "ok" and float(r["approach_m"]) == APPROACHES[0]
                n[1] += 1
    lefts = sorted({k[2] for k in count})
    with open(table_csv, "w", newline="") as f:
        out = csv.writer(f)
        out.writerow(["grasp_height_m", "ahead_m", *lefts])
        for h, a in sorted({k[:2] for k in count}):
            out.writerow([h, a, *(round(count[h, a, left][0] / count[h, a, left][1], 2) for left in lefts)])


if __name__ == "__main__":  # python3 bench/reach_sweep.py SWEEP.csv nav/reach_table.csv
    write_table(*sys.argv[1:3])
