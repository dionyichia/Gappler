"""T12.7: made-up homes with shelves on the walls between 0.75 and 1.12 m, to test the scan height. Stdlib only.

    python3 nav/robot_sim/scripts/tall_homes.py          write worlds/homes_tall/

The floor plans are drawn by a seeded random generator, not traced from real drawings: every one of the 20 traced
homes (homes.py) had already been used for a result. Furniture is placed by homes.place, so no spot is chosen by hand.
Every range below is ASSUMED to be normal for a flat unless a source is named. UNSEEN TEST HOMES: do not edit them
after a drive, and do not reuse them to choose another setting.
"""
import json
from pathlib import Path
import random

import homes
import flat_world as flat

NAMES = [f"tall_{c}" for c in "abcdef"]       # 6 homes: RULE in docs/bench-runs
FOLDER = flat.WORLDS / "homes_tall"
WALL = 10                                     # pixels; 1 pixel = 1 cm
SHELF_Z = (0.75, 1.12)                        # underside, m: above what a 0.5 scan sees (0.70), below the posts (1.145)
SHELF_DEPTH = (0.20, 0.35)                    # m, how far it sticks out of the wall
SHELF_LENGTH = (0.6, 1.2)                     # m
ROOM_WIDTH = {"main_bedroom": (3.0, 3.6), "bedroom_2": (2.6, 3.2), "bathroom": (1.8, 2.4),
              "living": (3.2, 4.0), "kitchen": (2.4, 3.0), "bedroom_3": (2.6, 3.2)}
DEPTH = (2.8, 3.4)                            # room depth, m
CORRIDOR = (1.0, 1.3)                         # m; the HDB plans of homes.py have corridors of about 1 m
DOOR = (0.75, 0.95)                           # m, inside the 0.64 to 1.43 of the traced homes
ROWS = (("main_bedroom", "bedroom_2", "bathroom"), ("living", "kitchen", "bedroom_3"))
# (kind, long side, short side, height), m. homes.place puts the long side along the wall, so it must be first
THINGS = {"main_bedroom": [("bed", 2.0, 1.6, 0.5), ("wardrobe", 1.5, 0.55, 2.0), ("nightstand", 0.45, 0.45, 0.55)],
          "bedroom_2": [("bed", 1.9, 1.0, 0.5), ("wardrobe", 1.2, 0.55, 2.0), ("desk", 1.0, 0.5, 0.75)],
          "bedroom_3": [("bed", 1.9, 1.0, 0.5), ("desk", 1.0, 0.5, 0.75), ("bin", 0.14, 0.14, 0.6)],
          "bathroom": [("toilet", 0.65, 0.4, 0.8), ("basin", 0.5, 0.4, 0.85)],
          "living": [("sofa", 1.9, 0.85, 0.8), ("console", 1.4, 0.4, 0.5), ("dining", 1.2, 0.75, 0.75), ("plant", 0.18, 0.18, 0.9)],
          "kitchen": [("counter", 1.8, 0.6, 0.9), ("fridge", 0.7, 0.65, 1.8)]}
# One entry per board tried. A board that finds no free wall is left out. Two per room: with one, only 8 of 30 paper
# routes met a board and the test would have seen little (changed once, before any drive and before the marks).
SHELVES = ["main_bedroom", "bedroom_2", "bedroom_3", "bathroom", "kitchen"] * 2 + ["living"] * 3 + ["corridor"] * 3


def build_home(name: str) -> dict:
    """One home in the form of homes.HOMES. The corridor runs east to west between two rows of three rooms."""
    rng = random.Random(f"T12.7:{name}")
    cm = lambda lo_hi: round(rng.uniform(*lo_hi) * 100)
    rows = [rng.sample(row, len(row)) for row in ROWS]
    widths = [[cm(ROOM_WIDTH[r]) for r in row] for row in rows]
    total = sum(widths[0])
    widths[1] = [round(w * total / sum(widths[1])) for w in widths[1]]
    widths[1][-1] = total - sum(widths[1][:-1])
    top, corridor, bottom = cm(DEPTH), cm(CORRIDOR), cm(DEPTH)
    wall_x = total + 4 * WALL
    y_top, y_c0 = WALL, WALL + top
    y_c1, y_bottom = y_c0 + WALL + corridor, y_c0 + WALL + corridor + WALL
    height = y_bottom + bottom + WALL
    walls = [(0, 0, wall_x, WALL), (0, height - WALL, wall_x, height), (0, 0, WALL, height), (wall_x - WALL, 0, wall_x, height)]
    rooms, doors = {"corridor": (WALL, y_c0 + WALL, wall_x - WALL, y_c1)}, []
    for row, sizes, y0, y1, wall_y in ((rows[0], widths[0], y_top, y_c0, y_c0), (rows[1], widths[1], y_bottom, height - WALL, y_c1)):
        x = WALL
        for i, (room, w) in enumerate(zip(row, sizes)):
            rooms[room] = (x, y0, x + w, y1)
            if room != "living":  # the living room is open to the corridor
                door = cm(DOOR)
                left = x + rng.randint(15, w - door - 15)
                doors.append((room, "x", (left, wall_y, left + door, wall_y + WALL)))
                walls += [(x, wall_y, left, wall_y + WALL), (left + door, wall_y, x + w, wall_y + WALL)]
            x += w
            if i < 2:
                walls.append((x, y0 - WALL, x + WALL, y1 + WALL))
                x += WALL
    x0, y0, x1, y1 = rooms["living"]
    loose, sizes = {}, {}
    for room, things in THINGS.items():
        for kind, sx, sy, h in things:
            loose[f"{kind}@{room}"] = room
            sizes[f"{kind}@{room}"] = ({"desk": "table", "dining": "table", "plant": "cylinder", "bin": "cylinder"}.get(kind, "box"), sx, sy, h)
    for i, room in enumerate(SHELVES):  # last, so shelves take what wall is left
        key = f"shelf{i + 1}@{room}"
        loose[key] = room
        sizes[key] = ("wallshelf", round(rng.uniform(*SHELF_LENGTH), 2), round(rng.uniform(*SHELF_DEPTH), 2),
                      round(rng.uniform(*SHELF_Z), 2))
    home = {"title": f"Made-up flat {name} (T12.7)", "px_per_m": 100.0, "start": ((x0 + x1) // 2, (y0 + y1) // 2),
            "walls": walls, "doors": doors, "rooms": rooms, "furniture": [], "models": {}, "loose": loose,
            "goal_rooms": ["main_bedroom", "bedroom_2", "bedroom_3", "kitchen", "bathroom"]}
    homes.LOOSE.update(sizes)
    homes.place(name, home)
    parts = []
    for part, kind, at, size, h in home["furniture"]:  # homes.place names "<room>_<kind>@<room>"
        base, room = part.split("@")[0][len(part.split("@")[1]) + 1:], part.split("@")[1]
        short = f"{room}_{base}"
        if base in homes.MODELS:
            home["models"][short] = (homes.MODELS[base], None)
        parts.append((short, kind, at, size, h))
    home["furniture"] = parts
    return home


def register() -> None:
    """Adds the homes to homes.HOMES and points homes.py at their folder, so layout, goals and paper paths work."""
    homes.HOMES.clear()
    homes.HOMES.update({name: build_home(name) for name in NAMES})
    homes.FOLDER = FOLDER


def outputs() -> dict:
    register()
    worlds = {FOLDER / f"{n}.sdf": flat.build(homes.layout(n)).replace("homes.py (T0.25n)", "tall_homes.py (T12.7)") for n in NAMES}
    if any(not p.exists() or p.read_text() != t for p, t in worlds.items()):
        return worlds
    points = homes.goals()
    return {**worlds, FOLDER / "goals.json": json.dumps(points, indent=1) + "\n",
            **{FOLDER / f"{n}.svg": homes.picture(n, points["homes"][n]) for n in NAMES}}


if __name__ == "__main__":
    FOLDER.mkdir(exist_ok=True)
    for _ in range(2):  # the SDFs first: goals and pictures read them
        for path, text in outputs().items():
            path.write_text(text)
    print("\n".join(homes.report(n) for n in NAMES))
