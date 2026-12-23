#!/usr/bin/env python3
"""T1.18: screen RM65 driving poses by forward kinematics. Offline, stdlib only, moves nothing.

Lists arm poses whose moving links, gripper and wrist camera stay inside the base footprint in
plan view. A pose passing here is a candidate for the simulated arm, never for the real one.
"""
import json
import math
import os
import re
import struct
import time
import xml.etree.ElementTree as ET
from itertools import product
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
DESCRIPTION = ROOT / "arm/vendor/rm_description"
ARM_MESHES = DESCRIPTION / "meshes/rm_65_arm"
GRIPPER_MESHES = ROOT / "arm/vendor/eg2_4b_description/meshes"


def _value(yaml_path: str, key: str):
    """One `key: <JSON value>` line of a config file (this Mac's python has no PyYAML)."""
    found = re.findall(rf"^\s*{key}:\s*(\{{.*\}}|\[.*?\]|[-\d.]+)", (ROOT / yaml_path).read_text(), re.M)
    if len(found) != 1:
        raise ValueError(f"expected one {key!r} in {yaml_path}, found {len(found)}")
    return json.loads(found[0])


MARGIN = _value("arm/arm_config.yaml", "joint_limit_margin_rad")
GRID = _value("arm/arm_config.yaml", "grid_points")
HOME = tuple(_value("grasp/grasp_config.yaml", "home_joints_rad"))
WALL_X = _value("grasp/grasp_config.yaml", "safety_wall_front_x_m")
WALL_Y = _value("grasp/grasp_config.yaml", "safety_wall_side_y_m")
WALL_T = _value("grasp/grasp_config.yaml", "safety_wall_thickness_m")
_TABLE_TOP = _value("grasp/grasp_config.yaml", "table_top_z_m")
_TABLE_X = _value("grasp/grasp_config.yaml", "table_box_centre_x_m")
_TABLE_HALF = _value("grasp/grasp_config.yaml", "table_box_size_m") / 2
# MoveIt's table slab in arm base_link, (low, high) per axis (grasp_state_machine.cpp addSafetyWalls).
TABLE = ((_TABLE_X - _TABLE_HALF, _TABLE_X + _TABLE_HALF), (-_TABLE_HALF, _TABLE_HALF),
         (_TABLE_TOP - WALL_T, _TABLE_TOP))

_MOUNT = _value("shared/global_config.yaml", "arm_mount")
MOUNT_X, MOUNT_Y, MOUNT_Z = _MOUNT["xyz_m"]
# The shared value (0.18) is what the real robot reads. Photos put the arm at 0.10 (T0.25k), to be
# taped in January 2027, so ARM_MOUNT_X=0.10 screens that position without changing the shared value.
MOUNT_X = float(os.environ.get("ARM_MOUNT_X", MOUNT_X))
if _MOUNT["rpy_rad"][:2] != [0.0, 0.0]:
    raise ValueError("this screen assumes the arm is mounted level (roll and pitch 0)")
MOUNT_C, MOUNT_S = math.cos(_MOUNT["rpy_rad"][2]), math.sin(_MOUNT["rpy_rad"][2])
# Base footprint around robot_base_link, +x forward: 0.460 x 0.380 m, taped in T1.4
# (docs/sherman_docs/setup/T0.9_BASE_FOOTPRINT.md).
HALF_X, HALF_Y = 0.230, 0.190


# A transform is 12 numbers: the 3x4 matrix [R | t], row by row.
def transform(xyz, rpy):
    """URDF origin: rpy means Rz(yaw) * Ry(pitch) * Rx(roll)."""
    (cr, sr), (cp, sp), (cy, sy) = [(math.cos(a), math.sin(a)) for a in rpy]
    return (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, xyz[0],
            sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, xyz[1],
            -sp, cp * sr, cp * cr, xyz[2])


def compose(a, b):
    return tuple(a[r] * b[c] + a[r + 1] * b[c + 4] + a[r + 2] * b[c + 8] + (a[r + 3] if c == 3 else 0)
                 for r in (0, 4, 8) for c in range(4))


def apply(t, p):
    x, y, z = p
    return (t[0] * x + t[1] * y + t[2] * z + t[3],
            t[4] * x + t[5] * y + t[6] * z + t[7],
            t[8] * x + t[9] * y + t[10] * z + t[11])


def unapply(t, p):
    x, y, z = p[0] - t[3], p[1] - t[7], p[2] - t[11]
    return (t[0] * x + t[4] * y + t[8] * z, t[1] * x + t[5] * y + t[9] * z, t[2] * x + t[6] * y + t[10] * z)


def to_robot(p):
    """Arm base_link point to robot_base_link."""
    return (MOUNT_X + MOUNT_C * p[0] - MOUNT_S * p[1], MOUNT_Y + MOUNT_S * p[0] + MOUNT_C * p[1], MOUNT_Z + p[2])


def _joints(path):
    for joint in ET.parse(path).getroot().findall("joint"):
        origin = joint.find("origin")
        t = transform([float(v) for v in origin.get("xyz").split()], [float(v) for v in origin.get("rpy").split()])
        yield joint, joint.find("parent").get("link"), joint.find("child").get("link"), t


ARM = []     # (child link, origin transform) for joint1..joint6
LIMITS = []
for _joint, _, _child, _t in _joints(DESCRIPTION / "urdf/rm_65.urdf"):
    if _joint.find("axis").get("xyz") != "0 0 1":
        raise ValueError(f"{_joint.get('name')}: this screen assumes every joint turns about z")
    ARM.append((_child, _t))
    LIMITS.append((float(_joint.find("limit").get("lower")), float(_joint.find("limit").get("upper"))))


def fk(q):
    """Link name -> transform in arm base_link."""
    frames = {"base_link": transform((0, 0, 0), (0, 0, 0))}
    t = frames["base_link"]
    for (child, origin), angle in zip(ARM, q):
        t = compose(t, compose(origin, transform((0, 0, 0), (0, 0, angle))))
        frames[child] = t
    return frames


def _vertices(path):
    data = path.read_bytes()
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + 50 * count:
        raise ValueError(f"{path.name} is not a binary STL")
    points = set()
    for i in range(count):
        v = struct.unpack_from("<9f", data, 96 + 50 * i)
        points.update((v[0:3], v[3:6], v[6:9]))
    return sorted(points)


def _corners(points):
    lo, hi = [min(c) for c in zip(*points)], [max(c) for c in zip(*points)]
    return list(product(*zip(lo, hi)))


# Every checked body: (name, arm link it rides on, chain index, 8 box corners in that link's frame,
# sample points for the self-hit warning).
def _load_bodies():
    bodies = []
    for i, (link, _) in enumerate(ARM, 1):
        points = _vertices(ARM_MESHES / f"{link.lower()}.STL")
        bodies.append((link, link, i, _corners(points), points[::10]))
    # Gripper on Link6: gripper_attach in rm_65_w_gripper.urdf.xacro, the rest are fixed joints.
    on_link6 = {"gripper_base_link": transform((0, 0, 0.004), (0, 0, 1.5708))}
    for _, parent, child, t in _joints(DESCRIPTION / "urdf/eg2_4b_description_patch.urdf"):
        on_link6[child] = compose(on_link6[parent], t)
    for name, t in on_link6.items():
        points = _vertices(GRIPPER_MESHES / f"{name}.STL")
        bodies.append((name, "Link6", 6, [apply(t, p) for p in _corners(points)], [apply(t, p) for p in points[::10]]))
    # D435 body: screw frame on Link6 (rm_65_w_gripper.urdf.xacro), box from realsense2_description.
    screw = transform((-0.0125, 0.0475, 0.014), (0, -1.5708, -1.5708))
    spans = [(c - s / 2, c + s / 2) for c, s in zip((0.0106, 0, 0.0125), (0.025, 0.090, 0.025))]
    camera = [apply(screw, p) for p in product(*spans)]
    grid = [apply(screw, p) for p in product(*([lo + (hi - lo) * k / 4 for k in range(5)] for lo, hi in spans))]
    bodies.append(("camera", "Link6", 6, camera, grid))
    return bodies


BODIES = _load_bodies()
# Fixed arm base, shoulder, upper arm and forearm, as boxes, for the self-hit warning.
_TARGETS = []
for _i, _name in enumerate(("base_link", "Link1", "Link2", "Link3")):
    _c = _corners(_vertices(ARM_MESHES / f"{'base_link' if _i == 0 else _name.lower()}.STL"))
    _TARGETS.append((_name, _i, tuple(map(min, zip(*_c))), tuple(map(max, zip(*_c)))))


def self_hits(q):
    """Warning, not a collision check: (body, target) pairs where a sampled point of a distal
    body lies inside the box of base_link, Link1, Link2 or Link3. Adjacent links are skipped."""
    frames = fk(q)
    hits = []
    for name, link, index, _, samples in BODIES:
        points = None
        for target, target_index, lo, hi in _TARGETS:
            if index - target_index < 2:
                continue
            points = points or [apply(frames[link], p) for p in samples]
            for p in points:
                local = unapply(frames[target], p)
                if all(low <= v <= high for low, v, high in zip(lo, local, hi)):
                    hits.append((name, target))
                    break
    return hits


def measure(points):
    """One body from its corners in arm base_link: (clearance to the footprint edge in m,
    top z, lowest z in robot frame, clear of MoveIt's walls and table)."""
    clearance, top, bottom = 9.0, -9.0, 9.0
    lo, hi = [9.0] * 3, [-9.0] * 3
    for p in points:
        x, y, z = to_robot(p)
        clearance = min(clearance, HALF_X - abs(x), HALF_Y - abs(y))
        top, bottom = max(top, z), min(bottom, z)
        lo = [min(a, b) for a, b in zip(lo, p)]
        hi = [max(a, b) for a, b in zip(hi, p)]
    in_table = all(l <= high and h >= low for l, h, (low, high) in zip(lo, hi, TABLE))
    walls = hi[0] <= WALL_X and max(-lo[1], hi[1]) <= WALL_Y and not in_table
    return clearance, top, bottom, walls


def joint_margin(q):
    return min(min(a - low, high - a) for a, (low, high) in zip(q, LIMITS))


def evaluate(q, margin=MARGIN):
    frames = fk(q)
    results = [(name, *measure([apply(frames[link], p) for p in corners]))
               for name, link, _, corners, _ in BODIES]
    tightest = min(results, key=lambda r: r[1])
    out = {"q": tuple(q), "clearance_mm": tightest[1] * 1000, "tightest": tightest[0],
           "top_z": max(r[2] for r in results), "margin": joint_margin(q),
           "deck_mm": (min(r[3] for r in results) - MOUNT_Z) * 1000}
    out["deck_ok"] = out["deck_mm"] >= -1e-3
    out["margin_ok"] = out["margin"] >= margin - 1e-9
    out["full"] = out["margin_ok"] and out["deck_ok"] and tightest[1] >= 0
    out["walls"] = out["full"] and all(r[4] for r in results)
    return out


def search():
    """Every grid pose that passes the footprint, deck and limit rules: (top z, -margin, walls, q).

    Joint 1 turns the whole arm about its own vertical axis, so joints 2 to 6 are built with
    joint 1 at 0 and turned afterwards. A branch is dropped at the first link that fails."""
    values = [[low + MARGIN + (high - low - 2 * MARGIN) * k / (n - 1) for k in range(n)]
              for (low, high), n in zip(LIMITS, GRID)]
    turns = [(v, math.cos(v), math.sin(v)) for v in values[0]]
    by_link = [[b for b in BODIES if b[1] == link] for link, _ in ARM]
    found = []

    def fits(corners, alive):
        """alive: [(joint1, cos, sin, walls ok, top)]. Returns those where this body also fits."""
        out = []
        for q1, c, s, walls, top in alive:
            clearance, body_top, _, body_walls = measure(
                [(c * x - s * y, s * x + c * y, z) for x, y, z in corners])
            if clearance >= 0:
                out.append((q1, c, s, walls and body_walls, max(top, body_top)))
        return out

    def walk(joint, t, q, alive):
        _, origin = ARM[joint]
        for angle in values[joint]:
            here = compose(t, compose(origin, transform((0, 0, 0), (0, 0, angle))))
            left = alive
            for body in by_link[joint]:
                corners = [apply(here, p) for p in body[3]]
                # Deck floor: no point below the arm's mount plane (z does not depend on joint 1).
                left = fits(corners, left) if min(p[2] for p in corners) >= -1e-6 else []
                if not left:
                    break
            if not left:
                continue
            if joint == 5:
                for q1, _, _, walls, top in left:
                    full_q = (q1, *q, angle)
                    found.append((round(top, 3), -round(joint_margin(full_q), 3), walls, full_q))
            else:
                walk(joint + 1, here, q if joint == 0 else (*q, angle), left)

    # Joint 1's own link depends only on joint 1. Then walk joints 2 to 6 with joint 1 at 0.
    alive = []
    for q1, c, s in turns:
        link1 = compose(ARM[0][1], transform((0, 0, 0), (0, 0, q1)))
        for body in by_link[0]:
            clearance, top, _, walls = measure([apply(link1, p) for p in body[3]])
            if clearance >= 0:
                alive.append((q1, c, s, walls, top))
    walk(1, ARM[0][1], (), alive)
    return found


def key(result):
    """Lowest overall height first, then the largest smallest joint margin (1 mm, 0.001 rad)."""
    return round(result["top_z"], 3), -round(result["margin"], 3)


def refine(result, which):
    """Hill climb from a grid pose with shrinking steps, staying inside the same list."""
    for step in (0.2, 0.1, 0.05, 0.02):
        improved = True
        while improved:
            improved = False
            for joint, sign in product(range(6), (1, -1)):
                q = list(result["q"])
                q[joint] += sign * step
                trial = evaluate(q)
                if trial[which] and key(trial) < key(result) and not self_hits(q):
                    result, improved = trial, True
    return result


def different(a, b):
    """Clearly different shapes: one of joints 1 to 5 differs by more than 0.8 rad."""
    return max(abs(x - y) for x, y in zip(a["q"][:5], b["q"][:5])) > 0.8


def best(found, which, count=5):
    """The best `count` clearly different poses of one list, and how many grid poses the
    self-hit warning removed on the way."""
    seeds, dropped = [], 0
    for _, _, walls, q in found:
        if which == "walls" and not walls:
            continue
        candidate = {"q": q}
        if not all(different(candidate, s) for s in seeds):
            continue
        if self_hits(q):
            dropped += 1
            continue
        seeds.append(evaluate(q))
        if len(seeds) == 3 * count:   # spare seeds: refining can slide two onto the same pose
            break
    picked = []
    for result in sorted((refine(s, which) for s in seeds), key=key):
        if all(different(result, p) for p in picked):
            picked.append(result)
    return picked[:count], dropped


def row(label, r):
    rad = " ".join(f"{v:6.2f}" for v in r["q"])
    deg = " ".join(f"{math.degrees(v):5.0f}" for v in r["q"])
    return (f"{label:<9}| {rad} | {deg} | {r['clearance_mm']:8.1f} | {r['deck_mm']:7.0f} | {r['top_z']:.3f} | "
            f"{r['margin']:.2f} | {r['tightest']}")


HEADER = ("pose     | joints 1-6 (rad)                          | joints 1-6 (deg)"
          "                    | clear mm | deck mm | top m | margin | tightest body")


def main():
    start = time.time()
    print(f"Arm base x {MOUNT_X} m. Footprint x +-{HALF_X} m, y +-{HALF_Y} m. Joint limit margin {MARGIN} rad. Deck z {MOUNT_Z} m.")
    print("Checked: Link1-Link6, gripper, wrist camera (a box around each part). "
          "Exempt: the fixed arm base_link.\n")
    print("Reference poses (negative clearance = outside the footprint)")
    print(HEADER)
    for label, q in (("HOME", HOME), ("zero", (0.0,) * 6)):
        r = evaluate(q)
        verdict = "PASS within walls" if r["walls"] else "PASS full deck only" if r["full"] else "FAIL"
        print(f"{row(label, r)}  -> {verdict}")

    found = search()
    print(f"\n{len(found)} grid poses pass footprint, deck and limits "
          f"({sum(f[2] for f in found)} also inside the walls).")
    found.sort()
    for which, title in (("walls", "List 1: within today's MoveIt walls"),
                         ("full", "List 2: full deck, walls ignored")):
        picked, dropped = best(found, which)
        print(f"\n{title}")
        print(HEADER)
        for n, r in enumerate(picked, 1):
            print(row(f"{which[0].upper()}{n}", r))
        if not picked:
            print("(empty)")
        print(f"Self-hit filter removed {dropped} higher-ranked grid poses from this list.")

    print("\nNOT PROVEN: exact self-collision (the filter only samples points against boxes of "
          "base_link and Link1 to Link3, so an edge can cross a box between sample points); hitting deck "
          "equipment (LiDAR mast, computer, cables: not modelled); the path to reach a pose; "
          "anything on the real arm. No pose goes to the real arm from this script.")
    print(f"Run time {time.time() - start:.1f} s")


if __name__ == "__main__":
    main()
