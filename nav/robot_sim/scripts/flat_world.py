"""Writes nav/robot_sim/worlds/hdb5.sdf: a Singapore HDB 5-room flat for the simulated robot (T0.25c). Stdlib only.

    python3 nav/robot_sim/scripts/flat_world.py nav/robot_sim/worlds/hdb5.sdf

The layout below is in layout coordinates (x 0 to 13, y 0 to 9, metres). Every point is shifted by ORIGIN so that
the spawn point (the living room) is the world origin. Primitives only (boxes and cylinders), so the LiDAR sees
exactly the collision geometry. Also writes the PNG textures (textures/ beside the world) so the simulated camera
sees gradients; wall visuals are cut into panels because Gazebo stretches one image over each box face. Output is deterministic. The world is named "room" because
nav/robot_sim/config/bridge.yaml bridges /world/room/... topics.
"""
import math
from pathlib import Path
import random
import struct
import sys
import zlib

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
MAX_PANEL = 1.3                # longest wall visual panel
WALL_TEXTURES = 5
FLOOR_TILE = 3.0               # one floor texture covers 3 x 3 m (5 x 5 tiles of 0.6 m)
SOFT = ("living_sofa", "br2_bed", "br3_bed", "master_bed")
WOODEN = ("living_tv_console", "living_bookshelf", "br2_wardrobe", "br3_wardrobe", "master_wardrobe")


# ---- textures: (width, height, RGB bytes), row 0 is the top of a box side face --------------------------------------

def noise(rng, width: int, height: int, cell_x: int, cell_y: int) -> list:
    """Smoothly interpolated random grid in -1..1, row by row. Only + - * on floats, so every machine agrees."""
    cols = width // cell_x + 2
    grid = [[rng.uniform(-1, 1) for _ in range(cols)] for _ in range(height // cell_y + 2)]
    ease = lambda t: t * t * (3 - 2 * t)
    xs = [(x // cell_x, ease((x % cell_x) / cell_x)) for x in range(width)]
    out = []
    for y in range(height):
        j, ty = y // cell_y, ease((y % cell_y) / cell_y)
        row = [a + (b - a) * ty for a, b in zip(grid[j], grid[j + 1])]
        out += [row[i] + (row[i + 1] - row[i]) * tx for i, tx in xs]
    return out


def canvas(rng, width: int, height: int, base: tuple, octaves: list) -> bytearray:
    """base colour plus brightness mottling; octaves are (cell x, cell y, amplitude)."""
    shade = [0.0] * (width * height)
    for cell_x, cell_y, amp in octaves:
        shade = [s + amp * n for s, n in zip(shade, noise(rng, width, height, cell_x, cell_y))]
    # steps of 4 grey levels keep the PNGs small
    colours = {v: bytes(max(0, min(255, c + v)) for c in base) for v in range(-128, 129, 4)}
    return bytearray(b"".join(colours[max(-128, min(128, 4 * round(s / 4)))] for s in shade))


def rect(img: bytearray, width: int, x: int, y: int, w: int, h: int, colour: tuple) -> None:
    row = bytes(colour) * w
    for j in range(y, y + h):
        img[(j * width + x) * 3:(j * width + x + w) * 3] = row


def framed(img, width, x, y, w, h, border, edge, fill) -> None:
    rect(img, width, x, y, w, h, edge)
    rect(img, width, x + border, y + border, w - 2 * border, h - 2 * border, fill)


def picture(rng, img, width, x, y, w, h) -> None:
    """A framed picture or poster: white mount and overlapping colour blocks."""
    framed(img, width, x, y, w, h, 9, (55, 40, 30), (228, 224, 214))
    for _ in range(14):
        bw, bh = rng.randrange(w // 8, w // 2), rng.randrange(h // 8, h // 2)
        bx, by = rng.randrange(x + 24, x + w - 24 - bw), rng.randrange(y + 14, y + h - 14 - bh)
        rect(img, width, bx, by, bw, bh, tuple(rng.randrange(40, 200) for _ in range(3)))


def wall_texture(variant: int) -> tuple:
    """One wall panel, about 1.3 m wide and 2.6 m tall: a pixel is 2.5 mm across and 5 mm down."""
    rng = random.Random(100 + variant)
    n = 512
    base = [(208, 201, 186), (196, 204, 200), (212, 198, 184), (200, 200, 208), (204, 206, 190)][variant]
    img = canvas(rng, n, n, base, [(128, 64, 14), (32, 16, 8), (8, 4, 6), (2, 2, 4)])
    rect(img, n, 0, n - 20, n, 20, (112, 88, 66))                       # skirting board, 10 cm
    plate = lambda x, y: (framed(img, n, x, y, 34, 17, 2, (90, 90, 90), (236, 236, 232)),
                          rect(img, n, x + 8, y + 5, 7, 7, (60, 60, 60)), rect(img, n, x + 20, y + 5, 7, 7, (60, 60, 60)))
    if variant == 0:
        plate(90, 440)
        plate(380, 440)
    elif variant == 1:
        picture(rng, img, n, 100, 250, 300, 110)
        plate(440, 270)
    elif variant == 2:
        picture(rng, img, n, 40, 300, 180, 130)
        picture(rng, img, n, 290, 220, 170, 160)
    elif variant == 3:
        framed(img, n, 150, 270, 200, 120, 5, (70, 70, 75), (232, 230, 224))    # calendar
        for i in range(7):
            for j in range(4):
                rect(img, n, 164 + 25 * i, 300 + 20 * j, 14, 10, (50, 50, 60) if (i + 3 * j) % 5 else (170, 50, 40))
        rect(img, n, 164, 280, 172, 12, (40, 80, 140))
        plate(60, 295)
    else:
        framed(img, n, 80, 230, 340, 180, 10, (120, 90, 55), (168, 130, 88))    # notice board
        for i in range(8):
            x, y = 100 + 76 * (i % 4) + rng.randrange(12), 248 + 72 * (i // 4) + rng.randrange(12)
            rect(img, n, x, y, 52, 46, [(235, 232, 220), (222, 200, 90), (130, 180, 200), (210, 130, 130)][rng.randrange(4)])
            for line in range(3):
                rect(img, n, x + 6, y + 10 + 11 * line, rng.randrange(20, 40), 4, (60, 60, 70))
    return n, n, bytes(img)


def floor_texture() -> tuple:
    """5 x 5 tiles of 0.6 m, each with its own tone, with grout lines."""
    rng = random.Random(200)
    n = 1024
    img = canvas(rng, n, n, (162, 146, 126), [(64, 64, 9), (16, 16, 7), (4, 4, 5)])
    edges = [i * n // 5 for i in range(6)]
    for y0, y1 in zip(edges, edges[1:]):
        for x0, x1 in zip(edges, edges[1:]):
            tone = 4 * rng.randrange(-6, 7)
            table = bytes(max(0, min(255, v + tone)) for v in range(256))
            for y in range(y0, y1):
                a, b = (y * n + x0) * 3, (y * n + x1) * 3
                img[a:b] = img[a:b].translate(table)
    for e in edges[:-1]:
        rect(img, n, e, 0, 5, n, (88, 80, 72))
        rect(img, n, 0, e, n, 5, (88, 80, 72))
    return n, n, bytes(img)


def wood_texture() -> tuple:
    rng = random.Random(300)
    n = 512
    img = canvas(rng, n, n, (150, 105, 66), [(256, 24, 18), (128, 6, 16), (64, 2, 9), (8, 8, 4)])
    for x in range(0, n, 128):
        rect(img, n, x, 0, 3, n, (80, 52, 32))                          # plank joints
    return n, n, bytes(img)


def fabric_texture() -> tuple:
    rng = random.Random(400)
    n = 512
    img = canvas(rng, n, n, (96, 112, 142), [(128, 128, 14), (32, 32, 10), (4, 4, 14)])
    for y in range(40, n, 128):
        rect(img, n, 0, y, n, 14, (178, 170, 150))                      # stripes
    for x in range(60, n, 256):
        rect(img, n, x, 0, 6, n, (60, 66, 90))
    return n, n, bytes(img)


def cabinet_texture() -> tuple:
    """A generic light cabinet or appliance front: a drawer over two doors, with handles."""
    rng = random.Random(500)
    n = 512
    img = canvas(rng, n, n, (188, 184, 176), [(128, 128, 10), (16, 16, 6), (2, 2, 3)])
    for x, y, w, h in ((16, 16, 480, 112), (16, 144, 232, 352), (264, 144, 232, 352)):
        rect(img, n, x, y, w, 6, (100, 96, 90))
        rect(img, n, x, y + h - 6, w, 6, (100, 96, 90))
        rect(img, n, x, y, 6, h, (100, 96, 90))
        rect(img, n, x + w - 6, y, 6, h, (100, 96, 90))
    for x, y, w, h in ((206, 60, 100, 16), (218, 270, 14, 90), (280, 270, 14, 90)):
        rect(img, n, x, y, w, h, (52, 52, 56))
    return n, n, bytes(img)


def textures() -> dict:
    """File name -> (width, height, RGB bytes) of every texture the world refers to."""
    out = {f"wall{i}.png": wall_texture(i) for i in range(WALL_TEXTURES)}
    out.update({"floor.png": floor_texture(), "wood.png": wood_texture(), "fabric.png": fabric_texture(),
                "cabinet.png": cabinet_texture()})
    return out


def png(width: int, height: int, rgb: bytes) -> bytes:
    """8-bit RGB PNG, every row with filter 1 (difference to the pixel on the left)."""
    stride = width * 3
    rows = bytearray()
    for y in range(height):
        row = rgb[y * stride:(y + 1) * stride]
        rows += b"\x01" + row[:3] + bytes((a - b) & 255 for a, b in zip(row[3:], row))
    chunk = lambda kind, body: struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(bytes(rows), 9)) + chunk(b"IEND", b""))


def material(texture: str, folder: str = "textures") -> str:
    return ("<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><pbr><metal>"
            f"<albedo_map>{folder}/{texture}</albedo_map><metalness>0</metalness><roughness>0.9</roughness>"
            "</metal></pbr></material>")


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


def num(value: float, digits: int = 4) -> str:
    text = f"{round(value, digits):.10g}"
    return "0" if text == "-0" else text


def element(tag: str, name: str, pose: tuple, shape: str, size: tuple, extra: str = "") -> str:
    """One <collision> or <visual>. shape is box (size x y z) or cylinder (radius, length)."""
    p = " ".join(num(v, 7) for v in pose) + " 0 0 0"
    geo = (f"<box><size>{' '.join(num(v, 6) for v in size)}</size></box>" if shape == "box"
           else f"<cylinder><radius>{num(size[0])}</radius><length>{num(size[1])}</length></cylinder>")
    return f'        <{tag} name="{name}"><pose>{p}</pose><geometry>{geo}</geometry>{extra}</{tag}>\n'


def panels(sx: float, sy: float) -> list:
    """(centre x, centre y, size x, size y) of equal panels that exactly tile a wall along its long side."""
    length = max(sx, sy)
    count = math.ceil(length / MAX_PANEL - 1e-9)
    edges = [round(length * i / count - length / 2, 6) for i in range(count + 1)]
    spans = [((a + b) / 2, b - a) for a, b in zip(edges, edges[1:])]
    return [(c, 0, d, sy) if sx >= sy else (0, c, sx, d) for c, d in spans]


SHELF_THICK = 0.03  # board thickness of a "wallshelf", m (ASSUMED, a common board)


def parts_for(kind: str, sx: float, sy: float, h: float) -> list:
    """(name, pose xyz, shape, size) of every part of a furniture model. The FIRST one is the whole floor outline."""
    if kind == "box":
        return [("body", (0, 0, h / 2), "box", (sx, sy, h))]
    if kind == "cylinder":
        return [("body", (0, 0, h / 2), "cylinder", (sx, h))]
    if kind == "wallshelf":  # T12.7: a board on the wall, h is its underside. Nothing under it
        return [("body", (0, 0, h + SHELF_THICK / 2), "box", (sx, sy, SHELF_THICK))]
    if kind == "table":
        leg = (0.05, 0.05, h - 0.04)
        out = [("top", (0, 0, h - 0.02), "box", (sx, sy, 0.04))]
        for i, (dx, dy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
            out.append((f"leg{i}", (dx * (sx / 2 - 0.025), dy * (sy / 2 - 0.025), leg[2] / 2), "box", leg))
        return out
    if kind == "fan":  # sx is the base radius: base, thin pole, head no wider than the base
        return [("base", (0, 0, 0.02), "cylinder", (sx, 0.04)), ("pole", (0, 0, h / 2), "cylinder", (0.02, h - 0.04)),
                ("head", (0, 0, h), "cylinder", (sx * 0.9, 0.12))]
    out = [("seat", (0, 0, 0.43), "box", (0.45, 0.45, 0.04))]  # chair
    for i, (dx, dy) in enumerate([(1, 1), (1, -1), (-1, 1), (-1, -1)]):
        out.append((f"leg{i}", (dx * 0.205, dy * 0.205, 0.205), "box", (0.04, 0.04, 0.41)))
    out.append(("back", (0, 0.205, 0.675), "box", (0.45, 0.04, 0.45)))
    return out


def model(name: str, cx: float, cy: float, body: str, origin: tuple = ORIGIN) -> str:
    return (f'    <model name="{name}">\n      <static>true</static>\n'
            f'      <pose>{num(cx - origin[0])} {num(cy - origin[1])} 0 0 0 0</pose>\n'
            f'      <link name="link">\n{body}      </link>\n    </model>\n')


def texture_for(name: str, kind: str, soft=SOFT, wooden=WOODEN) -> str:
    if name in soft or kind == "cylinder":
        return "fabric.png"
    if kind in ("table", "chair") or name in wooden:
        return "wood.png"
    return "cabinet.png"


def floor_visuals(x0: float, y0: float, width: float, depth: float, origin: tuple, folder: str) -> str:
    """Flat 3 x 3 m planes at z = 0 that cover the home from its corner (x0, y0), each one floor texture."""
    out = []
    for i in range(math.ceil(width / FLOOR_TILE)):
        for j in range(math.ceil(depth / FLOOR_TILE)):
            x = x0 + FLOOR_TILE * (i + 0.5) - origin[0]
            y = y0 + FLOOR_TILE * (j + 0.5) - origin[1]
            out.append(f'        <visual name="floor_{i}_{j}"><pose>{num(x)} {num(y)} 0 0 0 0</pose><geometry><plane>'
                       f'<normal>0 0 1</normal><size>{num(FLOOR_TILE)} {num(FLOOR_TILE)}</size></plane></geometry>'
                       f'{material("floor.png", folder)}</visual>\n')
    return "".join(out)


def flat() -> dict:
    """The HDB 5-room flat above as a layout for build()."""
    return {
        "comment": "<!-- Generated by nav/robot_sim/scripts/flat_world.py (T0.25c). Do not edit by hand: change the script and rerun it.\n"
                   "     A 13 x 9 m HDB 5-room flat. The spawn (the living room) is the world origin. Doors are 0.80 m wide. -->\n",
        "origin": ORIGIN, "floor": (-EXTERIOR / 2, -EXTERIOR / 2, WIDTH + EXTERIOR, DEPTH + EXTERIOR),
        "walls": wall_segments(), "furniture": FURNITURE, "soft": SOFT, "wooden": WOODEN, "textures": "textures",
    }


def build(layout: dict | None = None) -> str:
    """The SDF of one home. layout: see flat(); the default is that flat (hdb5.sdf). homes.py passes others."""
    layout = layout or flat()
    origin, folder = layout["origin"], layout["textures"]
    room = (WORLDS / "room.sdf").read_text().splitlines(keepends=True)
    start = next(i for i, line in enumerate(room) if line.startswith("<sdf"))
    end = next(i for i, line in enumerate(room) if 'model name="wall_front"' in line)
    header = "".join(room[start:end]).rstrip("\n") + "\n\n"
    # textured floor and more ambient light, in this world only (room.sdf stays as it is)
    plain = '        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>20 20</size></plane></geometry></visual>\n'
    light = '    <light type="directional" name="sun">'
    assert plain in header and light in header, "room.sdf changed: update the floor and light edits"
    header = header.replace(plain, floor_visuals(*layout["floor"], origin, folder)).replace(
        light, "    <scene><ambient>0.75 0.75 0.75 1</ambient></scene>\n\n" + light)
    out = ['<?xml version="1.0"?>\n' + layout["comment"], header]
    panel_number = 0
    for name, cx, cy, sx, sy in layout["walls"]:
        z = WALL_HEIGHT / 2
        body = element("collision", "c_body", (0, 0, z), "box", (sx, sy, WALL_HEIGHT))
        for i, (px, py, dx, dy) in enumerate(panels(sx, sy)):
            body += element("visual", f"v_body_{i}", (px, py, z), "box", (dx, dy, WALL_HEIGHT),
                            material(f"wall{panel_number % WALL_TEXTURES}.png", folder))
            panel_number += 1
        out.append(model(name, cx, cy, body, origin))
    for name, kind, cx, cy, sx, sy, h in layout["furniture"]:
        skin = material(texture_for(name, kind, layout["soft"], layout["wooden"]), folder)
        drawn = layout.get("drawn", {}).get(name)
        if drawn:  # its own visuals (a mesh, a sofa). The collision is the box around them.
            wide = (2 * sx, 2 * sx) if kind in ("cylinder", "fan") else (sx, sy)  # those are given by radius
            body = element("collision", "c_body", (0, 0, h / 2), "box", (*wide, h)) + drawn(skin)
        else:
            body = "".join(element("collision", f"c_{n}", pose, shape, size) + element("visual", f"v_{n}", pose, shape, size, skin)
                           for n, pose, shape, size in parts_for(kind, sx, sy, h))
        out.append(model(name, cx, cy, body, origin))
    out.append("  </world>\n</sdf>\n")
    return "".join(out)


if __name__ == "__main__":
    target = Path(sys.argv[1])
    target.write_text(build())
    (target.parent / "textures").mkdir(exist_ok=True)
    for file_name, image in textures().items():
        (target.parent / "textures" / file_name).write_bytes(png(*image))
