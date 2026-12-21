"""Writes nav/robot_sim/worlds/hdb5.sdf: a Singapore HDB 5-room flat for the simulated robot (T0.25c). Stdlib only.

    python3 nav/robot_sim/scripts/flat_world.py nav/robot_sim/worlds/hdb5.sdf

The layout below is in layout coordinates (x 0 to 13, y 0 to 9, metres). Every point is shifted by ORIGIN so that
the spawn point (the living room) is the world origin. Primitives only (boxes and cylinders), so the LiDAR sees
exactly the collision geometry. Output is deterministic. The world is named "room" because
nav/robot_sim/config/bridge.yaml bridges /world/room/... topics.
"""
from pathlib import Path
import sys

ORIGIN = (4.0, 2.0)            # layout point that becomes the world origin (the robot spawn)
WALL_HEIGHT = 2.6
EXTERIOR = 0.2                 # exterior wall thickness, centred on the rectangle x 0..13, y 0..9
INTERIOR = 0.1                 # interior wall thickness, centred on each line
WIDTH, DEPTH = 13.0, 9.0
DOOR = 0.80                    # real HDB interior door clear width

# (axis, position, from, to, gaps). axis "y": wall runs along x at y = position. axis "x": runs along y at x = position.
WALL_LINES = [
    ("y", 4.5, 0.0, 11.0, [(0.5, 3.0)]),                      # living room opening to the corridor (2.5 m)
    ("x", 7.0, 0.0, 4.5, [(2.0, 2.8)]),                       # kitchen door
    ("x", 11.0, 0.0, 5.6, [(1.0, 1.8), (4.65, 5.45)]),        # yard door, household shelter door
    ("y", 3.0, 11.0, 13.0, []),                               # yard / shelter
    ("y", 5.6, 0.0, 13.0, [(2.3, 3.1), (4.0, 4.8), (7.0, 7.8), (9.0, 9.8)]),  # bedroom 2, bedroom 3, bathroom, master doors
    ("x", 3.4, 5.6, 9.0, []),                                 # bedroom 2 / bedroom 3
    ("x", 6.6, 5.6, 9.0, []),                                 # bedroom 3 / bathroom
    ("x", 8.2, 5.6, 9.0, []),                                 # bathroom / master
    ("x", 11.4, 7.4, 9.0, [(7.6, 8.4)]),                      # master ensuite door
    ("y", 7.4, 11.4, 13.0, []),                               # ensuite south wall
]

# (name, type, cx, cy, sx, sy, h). Footprint of chairs is 0.45 x 0.45, of cylinders the bounding square of radius sx.
# Cylinders: sx is the radius, sy is unused (equal to sx).
FURNITURE = [
    ("living_sofa", "box", 0.6, 2.0, 0.9, 2.0, 0.8),
    ("living_coffee_table", "table", 1.75, 2.0, 0.5, 1.0, 0.45),
    ("living_tv_console", "box", 3.0, 2.0, 0.4, 1.6, 0.55),
    ("living_plant", "cylinder", 0.35, 0.35, 0.2, 0.2, 0.9),
    ("living_bookshelf", "box", 6.75, 3.8, 0.3, 1.0, 1.8),
    ("dining_table", "table", 5.5, 2.0, 1.5, 0.9, 0.75),
    ("dining_chair_1", "chair", 5.1, 1.1, 0.45, 0.45, 0.9),
    ("dining_chair_2", "chair", 5.9, 1.1, 0.45, 0.45, 0.9),
    ("dining_chair_3", "chair", 5.1, 2.9, 0.45, 0.45, 0.9),
    ("dining_chair_4", "chair", 5.9, 2.9, 0.45, 0.45, 0.9),
    ("kitchen_counter_south", "box", 9.0, 0.4, 3.8, 0.6, 0.9),
    ("kitchen_counter_east", "box", 10.6, 3.3, 0.6, 2.2, 0.9),
    ("kitchen_fridge", "box", 7.45, 4.05, 0.7, 0.7, 1.8),
    ("kitchen_table", "table", 8.6, 2.6, 0.8, 0.8, 0.75),
    ("kitchen_chair", "chair", 8.6, 3.35, 0.45, 0.45, 0.9),
    ("kitchen_bin", "cylinder", 7.3, 0.95, 0.15, 0.15, 0.6),
    ("yard_washing_machine", "box", 12.55, 0.45, 0.6, 0.6, 0.85),
    ("shelter_shelf", "box", 12.65, 3.6, 0.4, 1.0, 1.8),
    ("br2_bed", "box", 0.65, 7.9, 1.0, 1.9, 0.5),
    ("br2_wardrobe", "box", 2.6, 8.6, 1.2, 0.55, 2.0),
    ("br2_desk", "table", 0.45, 6.3, 0.6, 1.1, 0.75),
    ("br2_chair", "chair", 1.0, 6.3, 0.45, 0.45, 0.9),
    ("br3_bed", "box", 5.7, 7.85, 1.5, 2.0, 0.5),
    ("br3_wardrobe", "box", 4.0, 8.6, 1.0, 0.55, 2.0),
    ("bath_toilet", "box", 7.4, 8.55, 0.4, 0.6, 0.4),
    ("bath_vanity", "box", 6.9, 7.3, 0.4, 0.8, 0.85),
    ("master_bed", "box", 10.2, 7.85, 1.8, 2.0, 0.5),
    ("master_wardrobe", "box", 12.6, 6.5, 0.55, 1.6, 2.0),
    ("master_dressing_table", "table", 8.55, 7.5, 0.5, 1.0, 0.75),
    ("master_chair", "chair", 9.05, 7.5, 0.45, 0.45, 0.9),
    ("ensuite_toilet", "box", 12.6, 8.55, 0.6, 0.4, 0.4),
]

# One free point per room (layout coordinates). The ensuite is not required to be reachable.
PROBES = {
    "living": (4.0, 2.0), "kitchen": (9.0, 1.6), "yard": (11.9, 1.6), "shelter": (11.8, 4.9),
    "corridor": (6.0, 5.05), "bedroom2": (2.2, 7.5), "bedroom3": (4.2, 7.2), "bathroom": (7.5, 6.5),
    "master": (9.4, 6.2),
}
NAV2_GOAL_LAYOUT = (4.2, 7.2)  # bedroom 3; the Nav2 test goal is this minus ORIGIN

WORLDS = Path(__file__).resolve().parents[1] / "worlds"
COLORS = {"wall": (0.85, 0.83, 0.78), "box": (0.55, 0.4, 0.28), "table": (0.7, 0.55, 0.35),
          "chair": (0.45, 0.3, 0.2), "cylinder": (0.25, 0.5, 0.25)}


def wall_segments() -> list:
    """Every wall as (name, cx, cy, sx, sy) in layout coordinates, height WALL_HEIGHT. Exterior first, then interior."""
    walls = [("south", WIDTH / 2, 0.0, WIDTH + EXTERIOR, EXTERIOR), ("north", WIDTH / 2, DEPTH, WIDTH + EXTERIOR, EXTERIOR),
             ("west", 0.0, DEPTH / 2, EXTERIOR, DEPTH), ("east", WIDTH, DEPTH / 2, EXTERIOR, DEPTH)]
    for axis, pos, start, end, gaps in WALL_LINES:
        edges = [start] + [g for gap in gaps for g in gap] + [end]
        for a, b in zip(edges[0::2], edges[1::2]):
            mid, length = (a + b) / 2, b - a
            walls.append((None, mid, pos, length, INTERIOR) if axis == "y" else (None, pos, mid, INTERIOR, length))
    return [(f"wall_{i + 1}", *w[1:]) for i, w in enumerate(walls)]


def num(value: float) -> str:
    text = f"{round(value, 4):g}"
    return "0" if text == "-0" else text


def part(name: str, pose: tuple, shape: str, size: tuple, color: tuple) -> str:
    """One collision and one matching visual. shape is box (size x y z) or cylinder (radius, length)."""
    p = " ".join(num(v) for v in pose) + " 0 0 0"
    geo = (f"<box><size>{' '.join(num(v) for v in size)}</size></box>" if shape == "box"
           else f"<cylinder><radius>{num(size[0])}</radius><length>{num(size[1])}</length></cylinder>")
    mat = f"<material><ambient>{' '.join(map(num, color))} 1</ambient><diffuse>{' '.join(map(num, color))} 1</diffuse></material>"
    return (f'        <collision name="c_{name}"><pose>{p}</pose><geometry>{geo}</geometry></collision>\n'
            f'        <visual name="v_{name}"><pose>{p}</pose><geometry>{geo}</geometry>{mat}</visual>\n')


def parts_for(kind: str, sx: float, sy: float, h: float) -> list:
    """(name, pose xyz, shape, size) of every part of a furniture model. The FIRST one is the whole floor outline."""
    if kind == "box":
        return [("body", (0, 0, h / 2), "box", (sx, sy, h))]
    if kind == "cylinder":
        return [("body", (0, 0, h / 2), "cylinder", (sx, h))]
    if kind == "table":
        leg = (0.05, 0.05, h - 0.04)
        out = [("top", (0, 0, h - 0.02), "box", (sx, sy, 0.04))]
        for i, (dx, dy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
            out.append((f"leg{i}", (dx * (sx / 2 - 0.025), dy * (sy / 2 - 0.025), leg[2] / 2), "box", leg))
        return out
    out = [("seat", (0, 0, 0.43), "box", (0.45, 0.45, 0.04))]  # chair
    for i, (dx, dy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        out.append((f"leg{i}", (dx * 0.205, dy * 0.205, 0.205), "box", (0.04, 0.04, 0.41)))
    out.append(("back", (0, 0.205, 0.675), "box", (0.45, 0.04, 0.45)))
    return out


def model(name: str, cx: float, cy: float, kind: str, parts: list) -> str:
    body = "".join(part(n, pose, shape, size, COLORS[kind]) for n, pose, shape, size in parts)
    return (f'    <model name="{name}">\n      <static>true</static>\n'
            f'      <pose>{num(cx - ORIGIN[0])} {num(cy - ORIGIN[1])} 0 0 0 0</pose>\n'
            f'      <link name="link">\n{body}      </link>\n    </model>\n')


def build() -> str:
    room = (WORLDS / "room.sdf").read_text().splitlines(keepends=True)
    start = next(i for i, line in enumerate(room) if line.startswith("<sdf"))
    end = next(i for i, line in enumerate(room) if 'model name="wall_front"' in line)
    header = "".join(room[start:end]).rstrip("\n") + "\n\n"
    out = ['<?xml version="1.0"?>\n<!-- Generated by nav/robot_sim/scripts/flat_world.py (T0.25c). Do not edit by hand: change the script and rerun it.\n'
           '     A 13 x 9 m HDB 5-room flat. The spawn (the living room) is the world origin. Doors are 0.80 m wide. -->\n', header]
    for name, cx, cy, sx, sy in wall_segments():
        out.append(model(name, cx, cy, "wall", [("body", (0, 0, WALL_HEIGHT / 2), "box", (sx, sy, WALL_HEIGHT))]))
    for name, kind, cx, cy, sx, sy, h in FURNITURE:
        out.append(model(name, cx, cy, kind, parts_for(kind, sx, sy, h)))
    out.append("  </world>\n</sdf>\n")
    return "".join(out)


if __name__ == "__main__":
    Path(sys.argv[1]).write_text(build())
