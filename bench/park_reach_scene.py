"""Rooms and geometry for the park-and-reach simulation test (T12.5). Plain Python, no ROS.

Each scene is a 6 x 6 m room, a table and a red box to grasp on it. The robot starts at (0, 0) facing +x,
so the map frame and the world frame are the same. It backs up BACK_UP before anything is chosen.
"""
import json
import math
import os
from typing import NamedTuple

import parking_pose as pp

TABLE_TOP_Z, TABLE_THICK = 0.68, 0.03  # the lab table's height (T12.2 note in docs/task-log.html)
BOX_SIDE, BOX_HEIGHT = 0.06, 0.12      # the box used in the real grasps is 6 cm wide (T1.35)
TIP_FROM_LINK6 = 0.1475                # grasp_frame in rm_65_w_gripper.urdf.xacro
PALM_BACK, PALM_HALF_THICK = 0.0355, 0.0125  # palm front behind the fingertips, half its height: gripper_base_link.STL
CLUTTER_HEIGHT = 0.8
BACK_UP = 1.2                          # metres, so the point 1 m before a pose is ahead of the robot, not beside it
# Driving and look poses of T1.18 (docs/sherman_docs/setup/T1.18_DRIVING_POSE.md). Sherman chose F on 2026-12-24, in the version
# adjusted for tables of 65 to 85 cm (095d9f7), and the look pose that goes with it. PROVISIONAL: not agreed with Dion.
# This test does not load the MoveIt safety walls: today's front wall (safety_wall_front_x_m 0.15) refuses F.
# C and the older look pose are what every run of 2026-12-23 used. PARK_REACH_POSE=C goes back to C with that look pose.
DRIVING_POSES = {
    "A": (0.0, 0.0, -0.215, -1.087, 0.678, 1.216),     # upright, 1.51 m tall
    "C": (0.0, -1.676, 1.676, 0.0, 1.850, 1.571),      # folded over the deck, 1.02 m
    "D": (-1.571, -0.419, 1.972, 0.0, 1.745, 1.571),   # folded to the side, 1.08 m
    "F": (0.0, -1.361, 1.361, 0.0, 1.955, 1.571),      # adjusted on 2026-12-23, was -1.274 and 1.920
    "D2": (-2.025, -0.314, 1.728, 0.0, 1.728, 2.618),
}
_POSE = os.environ.get("PARK_REACH_POSE", "F")
DRIVING_POSE_NAME, DRIVING_POSE = f"T1.18 {_POSE}{' adjusted' if _POSE == 'F' else ''} (provisional)", DRIVING_POSES[_POSE]
LOOK_POSE_NAME, LOOK_POSE = (("T1.18 look adjusted (provisional)", (0.0, -1.047, 1.222, 0.0, 1.920, 1.571)) if _POSE == "F"
                             else ("T1.18 look (provisional)", (0.0, -0.349, 0.785, 0.0, 1.920, 1.571)))
TOUCH_TOPIC = "/park_reach/touch"       # Gazebo reports here whatever touches the furniture or the red box
PREGRASP = 0.10                        # pregrasp_distance_m in grasp/grasp_config.yaml


class Scene(NamedTuple):
    table: tuple          # centre x, y, yaw (rad), length, width
    box: tuple            # the red box's centre x, y and yaw (rad)
    clutter: tuple = ()   # floor boxes: centre x, y, size x, size y


def _scene(table_xy, table_yaw_deg, along, inset, box_turn_deg, clutter=(), size=(1.2, 0.7)):
    """The box stands `inset` in from the middle of the table's near long side, shifted `along` it."""
    yaw = math.radians(table_yaw_deg)
    u, v = along, -size[1] / 2 + inset
    x = table_xy[0] + u * math.cos(yaw) - v * math.sin(yaw)
    y = table_xy[1] + u * math.sin(yaw) + v * math.cos(yaw)
    return Scene((*table_xy, yaw, *size), (x, y, yaw + math.radians(box_turn_deg)), tuple(clutter))


# Table yaw -90 puts the near long side towards the robot's start.
SCENES = {
    "plain": _scene((2.2, 0.0), -90, 0.0, 0.12, 0),
    "corner": _scene((2.0, 0.9), -90, 0.45, 0.12, 0),
    "side_blocked": _scene((2.1, -0.3), -90, 0.2, 0.12, 0, [(1.0, 0.45, 0.3, 0.3)]),
    # Tight on purpose. With the arm at x 0.18 m the blocker stood at y -0.35; at 0.10 m no pose is left there.
    "front_blocked": _scene((2.0, 0.0), -90, 0.3, 0.12, 0, [(1.0, -0.6, 0.3, 0.3)]),
    "two_chairs": _scene((2.1, 0.2), -90, 0.0, 0.12, 0, [(1.35, 0.95, 0.35, 0.35), (1.35, -0.6, 0.35, 0.35)]),
    "turned_box": _scene((2.2, 0.0), -90, 0.0, 0.14, 45),
    "turned_table": _scene((1.9, 0.9), -60, 0.0, 0.12, 0),
    "deep_box": _scene((2.2, 0.3), -90, -0.2, 0.22, 0),
}


def room(name):
    """(scene, table height): one of SCENES, or a random room of bench/parking_compare.py named KIND-SEED, such as deep-212."""
    if name in SCENES:
        return SCENES[name], TABLE_TOP_Z
    import parking_compare as pc  # here, because it imports this file
    kind, _, seed = name.rpartition("-")
    if kind not in pc.KINDS or not seed.isdigit():
        raise KeyError(name)
    return pc.make_room(kind, int(seed))


def _box_model(name, x, y, z, yaw, size, colour):
    geometry = f"<geometry><box><size>{size[0]} {size[1]} {size[2]}</size></box></geometry>"
    touch = (f'<sensor name="touch" type="contact"><always_on>1</always_on><update_rate>50</update_rate><contact>'
             f"<collision>collision</collision><topic>{TOUCH_TOPIC}</topic></contact></sensor>")
    return (f'<model name="{name}"><static>true</static><pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.5f}</pose><link name="link">'
            f'<collision name="collision">{geometry}</collision><visual name="visual">{geometry}'
            f"<material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse></material></visual>{touch}</link></model>\n")


def clutter_boxes(scene):
    """The floor boxes as (centre, size), for Gazebo and for MoveIt."""
    return [((x, y, CLUTTER_HEIGHT / 2), (sx, sy, CLUTTER_HEIGHT)) for x, y, sx, sy in scene.clutter]


def world_sdf(scene, room_sdf):
    """worlds/room.sdf without its test box and walls, plus this scene in colours that can be told apart."""
    head, tail = room_sdf.split('<model name="wall_front">')[0], "</world>\n</sdf>\n"
    grey, wood = "0.75 0.75 0.8", "0.65 0.45 0.25"
    size = "<size>20 20</size></plane></geometry></visual>"
    assert size in head
    head = head.replace(size, size.replace("</visual>", "<material><ambient>0.5 0.5 0.5 1</ambient>"
                                           "<diffuse>0.5 0.5 0.5 1</diffuse></material></visual>"))
    lights = '<light type="directional"'
    assert lights in head
    head = head.replace(lights, '<plugin filename="ignition-gazebo-contact-system" name="ignition::gazebo::systems::Contact"/>' + lights, 1)
    out = [head]
    for name, x, y, size in (("wall_front", 3.05, 0, (0.1, 6.2, 1.0)), ("wall_back", -3.05, 0, (0.1, 6.2, 1.0)),
                             ("wall_left", 0, 3.05, (6.0, 0.1, 1.0)), ("wall_right", 0, -3.05, (6.0, 0.1, 1.0))):
        out.append(_box_model(name, x, y, 0.5, 0, size, grey))
    x, y, yaw, length, width = scene.table
    out.append(_box_model("table_top", x, y, TABLE_TOP_Z - TABLE_THICK / 2, yaw, (length, width, TABLE_THICK), wood))
    leg = TABLE_TOP_Z - TABLE_THICK
    for i, (a, b) in enumerate(((1, 1), (1, -1), (-1, -1), (-1, 1))):
        u, v = a * (length / 2 - 0.04), b * (width / 2 - 0.04)
        out.append(_box_model(f"table_leg_{i}", x + u * math.cos(yaw) - v * math.sin(yaw),
                              y + u * math.sin(yaw) + v * math.cos(yaw), leg / 2, yaw, (0.05, 0.05, leg), wood))
    bx, by, byaw = scene.box
    out.append(_box_model("red_box", bx, by, TABLE_TOP_Z + BOX_HEIGHT / 2, byaw, (BOX_SIDE, BOX_SIDE, BOX_HEIGHT), "0.9 0.05 0.05"))
    for i, (centre, size) in enumerate(clutter_boxes(scene)):
        out.append(_box_model(f"clutter_{i}", *centre, 0, size, "0.2 0.4 0.7"))
    return "".join(out) + tail


def seen_from(scene, robot):
    """The scene as the parked robot (x, y, yaw) sees it, so a replay can start the robot at (0, 0) already parked."""
    c, s = math.cos(robot[2]), math.sin(robot[2])

    def move(x, y):
        dx, dy = x - robot[0], y - robot[1]
        return dx * c + dy * s, dy * c - dx * s

    table, box = scene.table, scene.box
    # ponytail: floor boxes keep their sides along x and y. All of them are far from the arm and nearly round.
    return Scene((*move(*table[:2]), table[2] - robot[2], *table[3:]), (*move(*box[:2]), box[2] - robot[2]),
                 tuple((*move(x, y), sx, sy) for x, y, sx, sy in scene.clutter))


class Touch(NamedTuple):
    thing: str       # table_top, red_box, ...
    part: str        # link and collision of the robot
    stage: str       # what the arm was doing
    first_s: float   # simulation time
    messages: int
    depth_mm: float  # deepest
    where: tuple     # world position at the deepest


def touches(lines, stages):
    """What touched what, per stage, from `ign topic -e --json-output` lines. stages: (start time, name), rising."""
    found = {}
    for line in lines:
        try:
            message = json.loads(line)
        except ValueError:
            continue
        stamp = message.get("header", {}).get("stamp", {})
        now = int(stamp.get("sec", 0)) + int(stamp.get("nsec", 0)) * 1e-9
        stage = next((name for start, name in reversed(stages) if start <= now), "driving")
        for contact in message.get("contact", []):
            names = [contact[k]["name"] for k in ("collision1", "collision2")]
            names.sort(key=lambda n: n.startswith("robot_sim"))
            key = names[0].split("::")[0], names[1].split("::", 1)[-1], stage
            deep, at = max(zip(contact.get("depth") or [0.0], contact.get("position") or [{}]), key=lambda pair: pair[0])
            old = found.get(key)
            where = tuple(round(at.get(a, 0.0), 3) for a in "xyz")
            if old is None:
                found[key] = Touch(*key, now, 1, deep * 1000, where)
            else:
                found[key] = old._replace(messages=old.messages + 1, **(dict(depth_mm=deep * 1000, where=where) if deep * 1000 > old.depth_mm else {}))
    return sorted(found.values(), key=lambda t: t.first_s)


def unwanted(found):
    """The touches that are a fault: everything but the fingers on the red box during the straight way in."""
    return [t for t in found if not (t.thing == "red_box" and t.stage.startswith("straight in"))]


def table_mask(scene, grid):
    """The furniture mask: every cell of this map that the table top can touch. The real one must come from 3D points."""
    x0, y0, yaw, length, width = scene.table
    c, s, reach = math.cos(yaw), math.sin(yaw), grid.resolution * math.sqrt(0.5)
    data = []
    for row in range(grid.height):
        for col in range(grid.width):
            dx = grid.origin_x + (col + 0.5) * grid.resolution - x0
            dy = grid.origin_y + (row + 0.5) * grid.resolution - y0
            inside = abs(dx * c + dy * s) <= length / 2 + reach and abs(dy * c - dx * s) <= width / 2 + reach
            data.append(100 if inside else 0)
    return grid._replace(data=data)


def choose(rule, scene, robot_xy, grid, cfg):
    """(pose, note) for one rule. All rules see the same map and mask.
    time: least expected time (rank_by_time).
    picker_both: the picker plus turned headings, and a 45 cm gap where nothing closer is safe (bench/parking_compare.py).
    picker: the best safe pose, else the best risky one. nearest: the closest pose that is free on a perfect stop."""
    if rule == "time":
        ranked, risky, _ = pp.rank_by_time(scene.box[:2], TABLE_TOP_Z + BOX_HEIGHT / 2, BOX_SIDE / 2, robot_xy, grid,
                                           table_mask(scene, grid), cfg, pp.time_settings_from_config(), real_robot=False)
        best = ranked or risky
        return (best[0].pose, "safe" if ranked else "risky") if best else (None, "no pose")
    if rule == "picker_both":
        import parking_compare as pc
        _, t, turn_weight = pc.settings()
        return pc.choose(rule, scene, TABLE_TOP_Z, grid, table_mask(scene, grid), cfg, t, turn_weight)[:2]
    if rule == "nearest":
        cfg = cfg._replace(stops=(), weights=(0.0, 0.0, 1.0))
    elif rule != "picker":
        raise ValueError(f"unknown rule {rule!r}")
    ranked, risky, _ = pp.pick_parking_poses(scene.box[:2], BOX_SIDE / 2, robot_xy, grid, table_mask(scene, grid), cfg,
                                             real_robot=False)
    if ranked:
        return ranked[0].pose, "safe" if rule == "picker" else "free"
    return (risky[0].pose, "risky") if risky else (None, "no pose")


def turned_from_square(heading, box_yaw):
    """How far this heading is from looking straight at a face of the box, 0 to 45 degrees."""
    off = math.degrees(heading - box_yaw) % 90
    return min(off, 90 - off)


def lift(tilt):
    """How far above the box's middle a tilted grasp must aim, so the palm stays 3 mm off the front of the box."""
    if tilt == 0:
        return 0.0
    c, s, half = math.cos(math.radians(tilt)), math.sin(math.radians(tilt)), BOX_SIDE / 2
    return BOX_HEIGHT / 2 - (PALM_BACK - 0.003 - half * c) / s


def grasps(centre, box_yaw, heading):
    """Link6 goals that grasp the box square to a face, easiest first: (tilt_deg, turn_deg, position, rotation, direction).

    centre, box_yaw and heading are in one frame, and so is everything returned. Rotation is three rows.
    Link6 z points along the approach and the fingers close along Link6 x (grasp_frame in the arm model).
    """
    found = []
    for quarter in range(4):
        yaw = box_yaw + quarter * math.pi / 2
        turn = math.degrees(math.remainder(yaw - heading, 2 * math.pi))
        if abs(turn) > 60:
            continue
        for tilt in (0, 30, 60, 90):
            t = math.radians(tilt)
            z = (math.cos(yaw) * math.cos(t), math.sin(yaw) * math.cos(t), -math.sin(t))
            for side in (1, -1):  # the gripper is the same turned by half a turn; +1 keeps the camera on top
                x = (-side * math.sin(yaw), side * math.cos(yaw), 0.0)
                y = (z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0])
                position = tuple(p - TIP_FROM_LINK6 * d for p, d in zip((*centre[:2], centre[2] + lift(tilt)), z))
                found.append((tilt, turn, position, tuple(zip(x, y, z)), z))
    return sorted(found, key=lambda g: (abs(g[1]) > 45, g[0], abs(g[1])))


def quaternion(rows):
    """(x, y, z, w) of a rotation given as three rows."""
    (a, b, c), (d, e, f), (g, h, i) = rows
    w = math.sqrt(max(0.0, 1 + a + e + i)) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + a - e - i)) / 2, h - f)
    y = math.copysign(math.sqrt(max(0.0, 1 - a + e - i)) / 2, c - g)
    z = math.copysign(math.sqrt(max(0.0, 1 - a - e + i)) / 2, d - b)
    return x, y, z, w
