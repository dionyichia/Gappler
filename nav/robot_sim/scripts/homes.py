"""Writes the Singapore homes in worlds/homes/: one SDF and picture each, and goals.json (T0.25n). Stdlib only.

    python3 nav/robot_sim/scripts/homes.py            write the files
    python3 nav/robot_sim/scripts/homes.py report     print which rooms the robot outline can reach

Every coordinate is a pixel measured on a real floor plan (x to the right, y down), so it can be checked against
the source. "px_per_m" turns it into metres and "start" becomes the world origin. The plan images are not in the
repo (copyright); the links are in worlds/homes/README.md. Where a number is not from the plan it is assumed.

These are UNSEEN TEST HOMES. Do not change a door, corridor or gap to suit or trip the robot, and do not drive in
one before the pass mark is frozen. See worlds/homes/README.md.
"""
import json
import math
from pathlib import Path
import random
import sys

import flat_world as flat
import mesh
from home_plans import PLANS

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "bench"))
from sim_footprint import world_shapes  # noqa: E402

FOLDER = flat.WORLDS / "homes"
CHAIR = 0.45  # chair footprint, fixed by flat_world.parts_for
FURNITURE = json.loads((Path(__file__).resolve().parents[1] / "config/furniture.json").read_text())
VARIANTS = json.loads((Path(__file__).resolve().parents[1] / "config/home_variants.json").read_text())
# The side of each downloaded model that stands against the wall (the headboard, a chair's back), seen on a preview.
# None: either way round; it is turned so its long side matches the footprint's.
MODEL_BACK = {"Bed_01": "+y", "ChairA_01": "+x", "ChairD_01": "-x", "NightStand_01": "+y", "Wardrobe_01": "+y",
              "TVCabinet_01": "-x", "Refrigerator_01": "+y", "Toilet": "-x", "ShoeRack_01": "+y", "CoffeeTable_01": None,
              "KitchenTable_01": None, "ReadingDesk_01": None, "Trash_01": None,
              "Sofa": "+y", "SofaB_01": "-x", "NormalBed": "-x", "WoodenChair": "-x", "VisitorChair": "+y",
              "OfficeChairGrey": "+y", "BalconyTable_01": None}
ANGLE = {"+x": 0, "+y": 90, "-x": 180, "-y": 270, "E": 0, "N": 90, "W": 180, "S": 270}


def placing(model: str, back: str | None, sx: float, sy: float, h: float) -> tuple:
    """(yaw in degrees, scale xyz, offset xyz) that fit the model into a footprint sx by sy, h high."""
    low, high = FURNITURE["bounds"][model]["low"], FURNITURE["bounds"][model]["high"]
    size = [b - a for a, b in zip(low, high)]
    if back and MODEL_BACK[model]:
        yaw = (ANGLE[back] - ANGLE[MODEL_BACK[model]]) % 360
    else:
        yaw = 0 if (size[0] > size[1]) == (sx > sy) else 90
    across = (sy, sx) if yaw % 180 else (sx, sy)
    scale = (across[0] / size[0], across[1] / size[1], h / size[2])
    mx, my = (scale[i] * (low[i] + high[i]) / 2 for i in (0, 1))
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    return yaw, scale, (-(c * mx - s * my), -(s * mx + c * my), -scale[2] * low[2])


def mesh_visual(model: str, back: str | None, sx: float, sy: float, h: float) -> str:
    yaw, scale, at = placing(model, back, sx, sy, h)
    pose = " ".join(flat.num(v) for v in (*at, 0, 0, math.radians(yaw)))
    return (f'        <visual name="v_body"><pose>{pose}</pose><geometry><mesh><uri>../models/{model}/'
            f'{FURNITURE["bounds"][model]["mesh"]}</uri><scale>{" ".join(flat.num(v) for v in scale)}</scale></mesh></geometry></visual>\n')


def seen(name, kind, x0, y0, x1, y1, h):
    """Furniture whose outline is traced from the plan. h (height, m) is assumed: plans give none."""
    return (name, kind, (x0, y0, x1, y1), None, h)


def added(name, kind, x, y, sx, sy, h):
    """A normal household thing the plan does not draw: centre in pixels, size in metres. Place and size assumed."""
    return (name, kind, (x, y), (sx, sy), h)


def chairs(prefix, centres):
    return [added(f"{prefix}_chair_{i + 1}", "chair", x, y, CHAIR, CHAIR, 0.9) for i, (x, y) in enumerate(centres)]


# walls: solid rectangles (x0, y0, x1, y1). doors: (name, axis the opening runs along, rectangle of the opening).
# rooms: name -> rectangle. goal_rooms: the five rooms of GOAL_RULE, in its order.
HOMES = {
    # HDB 4-room BTO, Qanvast image 581059. No stated area for this drawing. 77 px/m gives 93 m2 (assumed: the
    # typical 4-room size). Cross-checks: a bed is 158 px = 2.05 m, a bedroom door 69 px = 0.90 m.
    "hdb_4room": {
        "title": "HDB 4-room BTO flat", "px_per_m": 77.0, "start": (930, 660),
        "walls": [
            (118, 97, 829, 109), (118, 109, 139, 428), (118, 428, 276, 443), (262, 443, 276, 593),
            (356, 109, 362, 353), (331, 270, 356, 355), (572, 109, 603, 353),
            (356, 353, 493, 360), (563, 353, 612, 360), (683, 353, 829, 360),
            (814, 109, 829, 353), (829, 195, 1093, 207), (1062, 207, 1093, 715), (822, 715, 1093, 742),
            (468, 360, 475, 366), (468, 436, 475, 443),
            (276, 443, 346, 450), (415, 443, 522, 450), (594, 443, 617, 450),
            (617, 443, 716, 462), (769, 443, 829, 462), (617, 462, 652, 575), (810, 462, 829, 575), (617, 575, 829, 603),
            (452, 450, 459, 585), (262, 585, 617, 593), (448, 593, 460, 767), (448, 767, 845, 785),
            (562, 593, 569, 645), (562, 730, 569, 767), (569, 593, 617, 603),
            (829, 527, 845, 640), (822, 715, 845, 767),
        ],
        "doors": [
            ("main_bedroom", "y", (468, 366, 475, 436)), ("bedroom_2", "x", (493, 353, 563, 360)),
            ("bedroom_3", "x", (612, 353, 683, 360)), ("main_bathroom", "x", (346, 443, 415, 450)),
            ("bathroom", "x", (522, 443, 594, 450)), ("shelter", "x", (716, 443, 769, 462)),
            ("yard", "y", (562, 645, 569, 730)),
        ],
        "rooms": {
            "main_bedroom": (139, 109, 356, 428), "bedroom_2": (362, 109, 572, 353), "bedroom_3": (603, 109, 814, 353),
            "living_dining": (829, 207, 1062, 715), "corridor": (475, 360, 829, 443), "kitchen": (569, 603, 822, 767),
            "yard": (460, 593, 562, 767), "bathroom": (459, 450, 617, 585), "main_bathroom": (276, 450, 452, 585),
            "shelter": (652, 462, 810, 575),
        },
        "goal_rooms": ["main_bedroom", "bedroom_3", "kitchen", "bathroom", "yard"],
        "models": {
            "main_bed": ("Bed_01", "W"), "br2_bed": ("Bed_01", "W"), "br3_bed": ("Bed_01", "E"),
            "main_nightstand_1": ("NightStand_01", "W"), "main_nightstand_2": ("NightStand_01", "W"),
            "br2_nightstand": ("NightStand_01", "W"), "br3_nightstand": ("NightStand_01", "E"),
            "main_wardrobe": ("Wardrobe_01", "S"), "br2_wardrobe": ("Wardrobe_01", "S"), "br3_wardrobe": ("Wardrobe_01", "S"),
            "br2_desk": ("ReadingDesk_01", None), "living_coffee_table": ("CoffeeTable_01", None),
            "living_tv_console": ("TVCabinet_01", "W"), "living_armchair": ("ChairA_01", "S"), "living_sofa": ("Sofa", "E"),
            "dining_table": ("KitchenTable_01", None),
            "dining_chair_1": ("ChairD_01", "N"), "dining_chair_2": ("ChairD_01", "N"), "dining_chair_3": ("ChairD_01", "N"),
            "dining_chair_4": ("ChairD_01", "S"), "dining_chair_5": ("ChairD_01", "S"), "dining_chair_6": ("ChairD_01", "S"),
            "kitchen_fridge": ("Refrigerator_01", "S"), "main_bath_toilet": ("Toilet", "E"), "bath_toilet": ("Toilet", "W"),
            "entry_shoe_rack": ("ShoeRack_01", "S"), "yard_bin": ("Trash_01", None),
        },
        "furniture": [
            seen("main_bed", "box", 139, 142, 297, 292, 1.0), seen("main_nightstand_1", "box", 139, 109, 172, 142, 0.5),
            seen("main_nightstand_2", "box", 139, 293, 172, 326, 0.5), seen("main_wardrobe", "box", 139, 383, 251, 428, 2.0),
            seen("br2_bed", "box", 362, 153, 520, 282, 1.0), seen("br2_nightstand", "box", 362, 120, 395, 153, 0.5),
            seen("br2_wardrobe", "box", 362, 307, 475, 353, 2.0),
            seen("br3_bed", "box", 656, 143, 814, 270, 1.0), seen("br3_nightstand", "box", 780, 109, 814, 143, 0.5),
            seen("br3_wardrobe", "box", 701, 307, 814, 353, 2.0),
            seen("living_sofa", "box", 996, 213, 1055, 385, 0.8), seen("living_coffee_table", "table", 925, 255, 968, 345, 0.45),
            seen("living_tv_console", "box", 830, 232, 862, 345, 0.5), seen("living_armchair", "box", 925, 390, 992, 455, 0.9),
            seen("living_side_table", "table", 995, 390, 1032, 428, 0.55), seen("dining_table", "table", 928, 513, 1062, 580, 0.75),
            *chairs("dining", [(955, 494), (999, 494), (1040, 494), (955, 598), (999, 598), (1040, 598)]),
            seen("kitchen_counter_north", "box", 569, 603, 802, 648, 0.9),
            seen("kitchen_counter_south", "box", 569, 722, 765, 767, 0.9),
            seen("kitchen_fridge", "box", 765, 708, 822, 767, 1.8), seen("yard_washing_machine", "box", 460, 722, 508, 767, 0.85),
            seen("main_bath_basin", "box", 420, 475, 452, 520, 0.85), seen("main_bath_toilet", "box", 405, 537, 450, 565, 0.8),
            seen("bath_toilet", "box", 459, 475, 510, 500, 0.8), seen("bath_basin", "box", 562, 555, 600, 583, 0.85),
            seen("shelter_shelf", "box", 652, 462, 682, 575, 1.8),
            added("br2_desk", "table", 552, 160, 0.5, 1.0, 0.75),
            added("entry_shoe_rack", "box", 1010, 702, 0.9, 0.3, 0.5), added("entry_slippers", "box", 955, 700, 0.3, 0.25, 0.06),
            added("living_plant", "cylinder", 880, 222, 0.15, 0.15, 0.9), added("living_fan", "fan", 870, 400, 0.22, 0.22, 1.2),
            added("living_toy_box", "box", 1030, 660, 0.3, 0.3, 0.12), added("yard_bin", "cylinder", 475, 610, 0.14, 0.14, 0.6),
            added("main_laundry_rack", "table", 290, 342, 0.9, 0.45, 1.0),
        ],
    },
    # Provence Residence type C1a. 883 sq ft = 82 m2 (Stacked Homes lists the development's last 3-bedroom at that
    # size; that it is type C1a is assumed). 52.8 px/m. Cross-check: a bed is 96 px = 1.82 m. The balcony (closed
    # sliding door) and the air-con ledge are outside.
    "condo_3bed": {
        "title": "Condo 3-bedroom, Provence Residence C1a", "px_per_m": 52.8, "start": (700, 610),
        "walls": [
            (439, 313, 576, 322), (576, 318, 726, 325), (726, 313, 871, 322), (439, 322, 448, 465),
            (576, 322, 582, 412), (719, 322, 725, 440), (862, 322, 871, 595),
            (439, 465, 582, 470), (439, 470, 448, 563), (576, 470, 582, 568), (439, 563, 498, 569), (545, 563, 576, 569),
            (719, 492, 729, 595), (780, 492, 862, 498), (719, 590, 871, 595),
            (862, 595, 871, 677), (771, 668, 862, 677),
            (439, 569, 448, 700), (576, 625, 582, 700), (439, 695, 576, 700),
            (582, 647, 678, 652),
            (724, 660, 771, 667), (757, 667, 771, 700), (771, 677, 821, 703), (724, 700, 821, 716),
            (808, 716, 821, 831), (724, 716, 737, 742), (724, 787, 737, 831), (737, 817, 808, 831),
            (576, 700, 582, 765), (576, 759, 669, 769), (576, 769, 602, 831),
            (663, 805, 669, 831), (602, 820, 663, 831), (669, 820, 724, 831),
        ],
        "doors": [
            ("bedroom_2", "y", (576, 412, 582, 465)), ("master_bedroom", "y", (719, 440, 725, 492)),
            ("bath_2", "x", (498, 563, 545, 569)), ("master_bath", "x", (729, 492, 780, 498)),
            ("bedroom_3", "y", (576, 569, 582, 625)), ("wc", "y", (663, 769, 669, 805)),
            ("shelter", "y", (724, 742, 737, 787)),
        ],
        "rooms": {
            "master_bedroom": (725, 322, 862, 492), "bedroom_2": (448, 322, 576, 465), "bedroom_3": (448, 569, 576, 695),
            "living": (582, 325, 719, 480), "dining": (582, 480, 719, 647), "kitchen": (582, 652, 724, 759),
            "yard": (669, 759, 724, 820), "bath_2": (448, 470, 576, 563), "master_bath": (729, 498, 862, 590),
            "wc": (602, 769, 663, 820), "entry": (725, 595, 862, 660), "shelter": (737, 716, 808, 817),
        },
        "goal_rooms": ["master_bedroom", "bedroom_3", "kitchen", "bath_2", "yard"],
        "models": {
            "master_bed": ("Bed_01", "E"),
            "br2_bed": ("Bed_01", "W"),
            "br3_bed": ("NormalBed", "S"),
            "master_nightstand": ("NightStand_01", "E"),
            "master_wardrobe": ("Wardrobe_01", "S"),
            "br2_wardrobe": ("Wardrobe_01", "S"),
            "br3_wardrobe": ("Wardrobe_01", "E"),
            "br2_desk": ("ReadingDesk_01", None),
            "living_sofa": ("Sofa", "E"),
            "living_armchair": ("SofaB_01", "S"),
            "living_coffee_table": ("CoffeeTable_01", None),
            "living_tv_console": ("TVCabinet_01", "W"),
            "dining_table": ("KitchenTable_01", None),
            "dining_chair_1": ("WoodenChair", "N"),
            "dining_chair_2": ("WoodenChair", "N"),
            "dining_chair_3": ("WoodenChair", "N"),
            "dining_chair_4": ("WoodenChair", "S"),
            "dining_chair_5": ("WoodenChair", "S"),
            "dining_chair_6": ("WoodenChair", "S"),
            "kitchen_fridge": ("Refrigerator_01", "E"),
            "bath2_toilet": ("Toilet", "W"),
            "master_bath_toilet": ("Toilet", "S"),
            "wc_toilet": ("Toilet", "W"),
            "entry_shoe_rack": ("ShoeRack_01", "N"),
            "kitchen_bin": ("Trash_01", None),
        },
        "furniture": [
            seen("master_bed", "box", 765, 328, 862, 422, 1.0), seen("master_nightstand", "box", 847, 422, 862, 437, 0.5),
            seen("master_wardrobe", "box", 785, 465, 862, 492, 2.0),
            seen("br2_bed", "box", 450, 328, 546, 405, 1.0), seen("br2_wardrobe", "box", 448, 437, 510, 465, 2.0),
            seen("br3_bed", "box", 465, 598, 523, 695, 0.7), seen("br3_wardrobe", "box", 549, 634, 576, 695, 2.0),
            seen("living_sofa", "box", 683, 333, 719, 420, 0.8), seen("living_coffee_table", "table", 635, 351, 661, 402, 0.45),
            seen("living_armchair", "box", 630, 417, 666, 453, 0.9), seen("living_tv_console", "box", 582, 340, 596, 405, 0.5),
            seen("dining_table", "table", 582, 508, 671, 543, 0.75),
            *chairs("dining", [(597, 496), (626, 496), (656, 496), (597, 555), (626, 555), (656, 555)]),
            seen("kitchen_hob_counter", "box", 582, 652, 678, 683, 0.9),
            seen("kitchen_sink_counter", "box", 582, 728, 667, 759, 0.9),
            seen("kitchen_fridge", "box", 727, 668, 757, 700, 1.8), seen("yard_washing_machine", "box", 693, 789, 723, 819, 0.85),
            seen("bath2_basin", "box", 550, 520, 576, 560, 0.85), seen("bath2_toilet", "box", 478, 533, 508, 556, 0.8),
            seen("master_bath_basin", "box", 733, 565, 765, 588, 0.85),
            seen("master_bath_toilet", "box", 779, 552, 797, 578, 0.8),
            seen("wc_toilet", "box", 602, 780, 634, 799, 0.8), seen("wc_basin", "box", 646, 805, 663, 820, 0.85),
            added("br2_desk", "table", 562, 357, 0.5, 1.0, 0.75),
            added("entry_shoe_rack", "box", 800, 603, 0.9, 0.3, 0.5), added("entry_slippers", "box", 845, 655, 0.3, 0.25, 0.06),
            added("living_plant", "cylinder", 610, 334, 0.15, 0.15, 0.9), added("living_fan", "fan", 650, 339, 0.22, 0.22, 1.2),
            added("br2_toy_box", "box", 470, 425, 0.3, 0.3, 0.12), added("kitchen_bin", "cylinder", 590, 715, 0.14, 0.14, 0.6),
            added("kitchen_step_stool", "table", 600, 697, 0.3, 0.3, 0.25),
            added("master_laundry_rack", "table", 742, 362, 0.5, 1.0, 1.0),
        ],
    },
    # Belgravia Green inter-terrace type T1, 1st storey, a DRAFT plan with no stated size. 140 px/m (assumed): a stair
    # tread is 35 px = 0.25 m. Cross-checks: the 8-seat dining table is 340 px = 2.43 m, the back door 126 px = 0.90 m.
    # Pixels are those of a 4x enlargement of the image. Stairs and lift are solid.
    "terrace_ground": {
        "title": "Inter-terrace house, ground floor, Belgravia Green T1", "px_per_m": 140.0, "start": (700, 1400),
        "walls": [
            (148, 205, 178, 2090), (948, 205, 978, 2090),
            (440, 205, 948, 220), (178, 320, 440, 332), (428, 220, 440, 320), (878, 220, 948, 290),
            (320, 463, 333, 1078), (333, 578, 550, 590), (540, 590, 552, 712), (540, 832, 552, 855),
            (333, 835, 540, 855), (178, 1215, 565, 1232),
            (178, 1761, 710, 1778), (845, 1761, 948, 1778), (178, 2075, 948, 2090),
        ],
        "doors": [("powder_room", "y", (540, 712, 552, 832)), ("patio", "x", (710, 1761, 845, 1778))],
        "rooms": {
            "kitchen": (440, 320, 865, 578), "dining": (552, 590, 948, 1232), "living": (178, 1232, 948, 1761),
            "powder_room": (333, 590, 540, 835), "patio": (178, 1778, 948, 2075),
        },
        "goal_rooms": ["dining", "living", "kitchen", "powder_room", "patio"],
        "models": {
            "kitchen_fridge": ("Refrigerator_01", "N"),
            "powder_toilet": ("Toilet", "S"),
            "dining_table": ("KitchenTable_01", None),
            "dining_chair_1": ("VisitorChair", "W"),
            "dining_chair_2": ("VisitorChair", "W"),
            "dining_chair_3": ("VisitorChair", "W"),
            "dining_chair_4": ("VisitorChair", "W"),
            "dining_chair_5": ("VisitorChair", "E"),
            "dining_chair_6": ("VisitorChair", "E"),
            "dining_chair_7": ("VisitorChair", "E"),
            "dining_chair_8": ("VisitorChair", "E"),
            "living_sofa": ("Sofa", "W"),
            "living_armchair_1": ("SofaB_01", "N"),
            "living_armchair_2": ("SofaB_01", "N"),
            "living_coffee_table": ("BalconyTable_01", None),
            "living_tv_console": ("TVCabinet_01", "E"),
            "entry_shoe_rack": ("ShoeRack_01", "S"),
            "kitchen_bin": ("Trash_01", None),
        },
        "furniture": [
            seen("stairs_upper_flight", "box", 178, 583, 320, 1078, 1.0),
            seen("stairs_lower_flight", "box", 178, 1078, 335, 1215, 1.0), seen("stairs_landing", "box", 335, 1078, 552, 1215, 0.4),
            seen("home_lift", "box", 335, 855, 548, 1078, 2.6),
            seen("kitchen_washing_machine", "box", 444, 220, 533, 320, 0.85),
            seen("kitchen_sink_counter", "box", 533, 220, 765, 320, 0.9), seen("kitchen_tall_unit", "box", 765, 220, 865, 320, 2.0),
            seen("kitchen_hob_counter", "box", 865, 290, 948, 580, 0.9), seen("kitchen_peninsula", "box", 690, 478, 865, 580, 0.9),
            seen("kitchen_side_counter", "box", 333, 475, 417, 578, 0.9), seen("kitchen_fridge", "box", 417, 465, 543, 578, 1.8),
            seen("powder_basin", "box", 335, 592, 395, 708, 0.85), seen("powder_toilet", "box", 447, 740, 503, 832, 0.8),
            seen("dining_table", "table", 722, 740, 850, 1080, 0.75),
            *chairs("dining", [(x, y) for x in (689, 883) for y in (780, 865, 950, 1035)]),
            seen("living_armchair_1", "box", 318, 1243, 433, 1350, 0.9), seen("living_armchair_2", "box", 447, 1243, 562, 1350, 0.9),
            seen("living_sofa", "box", 185, 1363, 305, 1680, 0.8), seen("living_coffee_table", "table", 362, 1406, 493, 1601, 0.45),
            seen("living_tv_console", "box", 920, 1406, 948, 1587, 0.5),
            added("living_plant", "cylinder", 915, 1720, 0.2, 0.2, 0.9), added("living_fan", "fan", 250, 1300, 0.22, 0.22, 1.2),
            added("living_toy_box", "box", 600, 1600, 0.3, 0.3, 0.12), added("entry_shoe_rack", "box", 600, 1739, 0.9, 0.3, 0.5),
            added("entry_slippers", "box", 505, 1739, 0.3, 0.25, 0.06), added("kitchen_bin", "cylinder", 410, 360, 0.15, 0.15, 0.6),
            added("kitchen_step_stool", "table", 600, 345, 0.3, 0.3, 0.25), added("kitchen_bar_stool", "table", 760, 610, 0.35, 0.35, 0.65),
            added("patio_laundry_rack", "table", 300, 1900, 1.2, 0.5, 1.0),
            added("patio_plant_1", "cylinder", 890, 1850, 0.2, 0.2, 0.9), added("patio_plant_2", "cylinder", 890, 2000, 0.2, 0.2, 0.9),
        ],
    },
}

# ---- the compact plans of home_plans.py --------------------------------------------------------------------------------

TYPES = {"bed": ("box", 1.0), "nightstand": ("box", 0.55), "wardrobe": ("box", 2.0), "sofa": ("box", 0.8),
         "armchair": ("box", 0.9), "coffee": ("table", 0.45), "console": ("box", 0.5), "dining": ("table", 0.75),
         "desk": ("table", 0.75), "counter": ("box", 0.9), "fridge": ("box", 1.8), "washer": ("box", 0.85),
         "basin": ("box", 0.85), "toilet": ("box", 0.8), "shelf": ("box", 1.8)}  # heights assumed: plans give none
# small things: (kind, sx, sy, height). For a cylinder or fan, sx is the radius. All assumed.
LOOSE = {"fan": ("fan", 0.22, 0.22, 1.2), "plant": ("cylinder", 0.18, 0.18, 0.9), "bin": ("cylinder", 0.14, 0.14, 0.6),
         "toy_box": ("box", 0.3, 0.3, 0.12), "slippers": ("box", 0.3, 0.25, 0.06), "shoe_rack": ("box", 0.9, 0.3, 0.5),
         "laundry_rack": ("table", 0.9, 0.45, 1.0), "step_stool": ("table", 0.3, 0.3, 0.25)}
MODELS = {"bed": "Bed_01", "nightstand": "NightStand_01", "wardrobe": "Wardrobe_01", "sofa": "Sofa",
          "armchair": "SofaB_01", "coffee": "CoffeeTable_01", "console": "TVCabinet_01", "dining": "KitchenTable_01",
          "desk": "ReadingDesk_01", "fridge": "Refrigerator_01", "toilet": "Toilet", "shoe_rack": "ShoeRack_01",
          "bin": "Trash_01"}
CHAIR_STYLES = ["ChairD_01", "WoodenChair", "VisitorChair", "ChairA_01"]  # taken in turn, so homes differ
SINGLE_BED_M = 1.25  # narrower than this is a single bed (Singapore super single is 1.07 m, a queen 1.52 m)


def footprint(kind: str, sx: float, sy: float) -> tuple:
    """Width and depth on the floor. A cylinder or a fan is given by its radius."""
    return (2 * sx, 2 * sx) if kind in ("cylinder", "fan") else (sx, sy)


def covered_area(rects: list) -> float:
    """Area of the union of pixel rectangles."""
    xs, ys = sorted({v for r in rects for v in r[0::2]}), sorted({v for r in rects for v in r[1::2]})
    return sum((x1 - x0) * (y1 - y0) for x0, x1 in zip(xs, xs[1:]) for y0, y1 in zip(ys, ys[1:])
               if any(r[0] <= x0 and x1 <= r[2] and r[1] <= y0 and y1 <= r[3] for r in rects))


def place(name: str, home: dict) -> None:
    """Puts each loose thing against a wall of its room: a free spot taken at random with a fixed seed, clear of
    door swings and of the start. A room's open side (a kitchen entrance) is not a wall, so nothing goes there.
    Nothing about the robot's settings is used."""
    rng = random.Random(f"{name}:place")
    scale = home["px_per_m"]
    taken = list(home["walls"]) + [f[2] for f in home["furniture"] if f[3] is None]
    for _, _, (x, y), (sx, sy), _ in [f for f in home["furniture"] if f[3] is not None]:
        taken.append((x - sx * scale / 2, y - sy * scale / 2, x + sx * scale / 2, y + sy * scale / 2))
    for _, axis, (x0, y0, x1, y1) in home["doors"]:
        w = x1 - x0 if axis == "x" else y1 - y0
        by = 0.3 * scale  # assumed: nobody stands a thing against the door frame
        taken.append((x0 - by, y0 - w, x1 + by, y1 + w) if axis == "x" else (x0 - w, y0 - by, x1 + w, y1 + by))
    sx0, sy0 = home["start"]
    keep = 0.32 * scale  # the start stays free for the outline to turn
    taken.append((sx0 - keep, sy0 - keep, sx0 + keep, sy0 + keep))
    free = lambda r: not any(min(r[2], t[2]) - max(r[0], t[0]) > 0 and min(r[3], t[3]) - max(r[1], t[1]) > 0 for t in taken)
    way = 0.6 * scale  # assumed: people keep a walkway this wide clear in front of a thing
    near = 8  # pixels, about 0.1 m: how far a traced room edge may sit from the traced wall face

    def walled(r, side):  # is there a wall along this side of the spot?
        axis = 0 if side in "NS" else 1
        edge = {"N": r[1], "S": r[3], "W": r[0], "E": r[2]}[side]
        face = {"N": 3, "S": 1, "W": 2, "E": 0}[side]
        return any(abs(w[face] - edge) <= near and w[axis] <= r[axis] and r[axis + 2] <= w[axis + 2] for w in home["walls"])

    for what, room in home.pop("loose").items():
        kind, sx, sy, h = LOOSE[what]
        a, b = footprint(kind, sx, sy)
        x0, y0, x1, y1 = home["rooms"][room]
        spots = []
        long, short = max(a, b) * scale + 1, min(a, b) * scale + 1  # 1 px of air
        for side in "NSWE":  # the long side lies along the wall
            w, d = (long, short) if side in "NS" else (short, long)
            xs = range(int(x0), int(x1 - w) + 1, 3) if side in "NS" else [x0 if side == "W" else x1 - w]
            ys = range(int(y0), int(y1 - d) + 1, 3) if side in "WE" else [y0 if side == "N" else y1 - d]
            for x, y in ((x, y) for x in xs for y in ys):
                dx, dy = {"N": (0, way), "S": (0, -way), "W": (way, 0), "E": (-way, 0)}[side]
                front = (x + min(dx, 0), y + min(dy, 0), x + w + max(dx, 0), y + d + max(dy, 0))
                if walled((x, y, x + w, y + d), side) and free(front):
                    spots.append((x, y, x + w, y + d, side in "WE"))
        if not spots:
            continue  # a room with no free wall simply does not get it
        x0, y0, x1, y1, turned = rng.choice(spots)
        taken.append((x0, y0, x1, y1))
        if turned and a != b:
            sx, sy = sy, sx
        home["furniture"].append((f"{room}_{what}", kind, ((x0 + x1) / 2, (y0 + y1) / 2), (sx, sy), h))
        if what in MODELS:
            home["models"][f"{room}_{what}"] = (MODELS[what], None)


def from_plan(name: str, plan: dict, number: int) -> dict:
    rects = list(plan["walls"]) + list(plan["rooms"].values())
    home = {k: plan[k] for k in ("title", "start", "walls", "doors", "rooms", "goal_rooms")}
    home["px_per_m"] = plan.get("px_per_m") or math.sqrt(covered_area(rects + plan.get("outside", [])) / plan["area_m2"])
    home["furniture"], home["models"], home["loose"] = [], {}, dict(plan["loose"])
    count = {}
    for kind_of, x0, y0, x1, y1, back in plan["items"]:
        count[kind_of] = count.get(kind_of, 0) + 1
        part = f"{kind_of}_{count[kind_of]}"
        kind, h = TYPES[kind_of]
        model = MODELS.get(kind_of)
        if kind_of == "bed" and min(x1 - x0, y1 - y0) / home["px_per_m"] < SINGLE_BED_M:
            model, h = "NormalBed", 0.7
        home["furniture"].append(seen(part, kind, x0, y0, x1, y1, h))
        if model:
            home["models"][part] = (model, back)
    style = CHAIR_STYLES[number % len(CHAIR_STYLES)]
    for i, (x, y, back) in enumerate(plan["chairs"]):
        home["furniture"] += [added(f"dining_chair_{i + 1}", "chair", x, y, CHAIR, CHAIR, 0.9)]
        home["models"][f"dining_chair_{i + 1}"] = (style, back)
    place(name, home)
    return home


for number, (plan_name, plan_) in enumerate(PLANS.items()):
    HOMES[plan_name] = from_plan(plan_name, plan_, number)


SOFT_WORDS, WOOD_WORDS = ("sofa", "bed", "armchair"), ("wardrobe", "console", "nightstand")


def extent(home) -> tuple:
    """(x0, y0, x1, y1) pixels around all walls."""
    xs0, ys0, xs1, ys1 = zip(*home["walls"])
    return min(xs0), min(ys0), max(xs1), max(ys1)


def world_box(home, rect) -> tuple:
    """A pixel rectangle in world metres (x0, y0, x1, y1): start at the origin, y up."""
    scale, (sx, sy) = home["px_per_m"], home["start"]
    x0, y0, x1, y1 = rect
    return (x0 - sx) / scale, (sy - y1) / scale, (x1 - sx) / scale, (sy - y0) / scale


def drawn(home: dict, furniture: list) -> dict:
    """Furniture name -> function(material) giving its visuals, for those a plain box does not draw."""
    out = {}
    for part, kind, _, _, sx, sy, h in furniture:
        if part in home.get("models", {}):
            model, back = home["models"][part]
            out[part] = lambda skin, a=(model, back, *footprint(kind, sx, sy), h): mesh_visual(*a)
    return out


def layout(name: str) -> dict:
    home = HOMES[name]
    walls = []
    for i, rect in enumerate(home["walls"]):
        x0, y0, x1, y1 = world_box(home, rect)
        walls.append((f"wall_{i + 1}", (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0))
    furniture = []
    for part, kind, place, size, h in home["furniture"]:
        if size is None:
            x0, y0, x1, y1 = world_box(home, place)
            cx, cy, sx, sy = (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0
        else:
            cx, cy = world_box(home, (*place, *place))[:2]
            sx, sy = size
        if kind == "cylinder" and size is None:
            sx = sy = min(sx, sy) / 2
        furniture.append((part, kind, cx, cy, sx, sy, h))
    names = [f[0] for f in furniture]
    x0, y0, x1, y1 = world_box(home, extent(home))
    return {
        "comment": "<!-- Generated by nav/robot_sim/scripts/homes.py (T0.25n). Do not edit by hand: change the script and rerun it.\n"
                   f"     {home['title']}. The living room start is the world origin. An UNSEEN TEST HOME: see README.md. -->\n",
        "origin": (0.0, 0.0), "floor": (x0, y0, x1 - x0, y1 - y0), "walls": walls, "furniture": furniture,
        "soft": [n for n in names if any(w in n for w in SOFT_WORDS) and "nightstand" not in n],
        "wooden": [n for n in names if any(w in n for w in WOOD_WORDS)],
        "drawn": drawn(home, furniture),
        "textures": "../textures",  # one copy of the textures, shared with the other worlds
    }


# ---- goals and reachability ------------------------------------------------------------------------------------------

GOAL_RULE = (
    "Written before the points were computed. Five rooms per home, in this order: (1) the main bedroom, (2) the other "
    "bedroom farthest from the start, (3) the kitchen, (4) the common bathroom, (5) the home's outdoor space (service "
    "yard or patio). A floor without bedrooms uses the dining and living rooms for 1 and 2. A home that lacks 2 or 5 "
    "takes the living room, then the household shelter, and an upper floor uses its hall and second bathroom. In each room the goal is "
    "the point of a 0.05 m grid farthest from every wall and piece of furniture; ties go to the point nearest the "
    "room's centre. No robot size, heading or setting is used."
)
GRID = 0.05                              # the SLAM and Nav2 map cell
REAR, FRONT, HALF = 0.26, 0.23, 0.19     # robot outline from robot_base_link, m (T0.25n brief)
HEADINGS = 16                            # 22.5 degrees apart


def shapes_of(name: str) -> list:
    """(x0, y0, x1, y1) of every wall and furniture item, read back from the built SDF."""
    out = []
    for corners in world_shapes(FOLDER / f"{name}.sdf").values():
        xs, ys = zip(*corners)
        out.append((min(xs), min(ys), max(xs), max(ys)))
    return out


def clearest_point(rect: tuple, shapes: list) -> tuple:
    """The grid point of the rectangle farthest from every shape."""
    x0, y0, x1, y1 = rect
    mid = ((x0 + x1) / 2, (y0 + y1) / 2)
    near = [s for s in shapes if s[0] < x1 + 3 and s[2] > x0 - 3 and s[1] < y1 + 3 and s[3] > y0 - 3]

    def score(p):
        gap = min(math.hypot(max(s[0] - p[0], 0, p[0] - s[2]), max(s[1] - p[1], 0, p[1] - s[3])) for s in near)
        return round(gap, 3), -math.dist(p, mid)

    points = [(i * GRID, j * GRID) for i in range(math.ceil(x0 / GRID), math.floor(x1 / GRID) + 1)
              for j in range(math.ceil(y0 / GRID), math.floor(y1 / GRID) + 1)]
    return max(points, key=score)


def goals() -> dict:
    out = {}
    for name, home in HOMES.items():
        shapes = shapes_of(name)
        points = [(room, clearest_point(world_box(home, home["rooms"][room]), shapes)) for room in home["goal_rooms"]]
        out[name] = [{"room": room, "x_m": round(x, 2), "y_m": round(y, 2)} for room, (x, y) in points]
    return {"rule": GOAL_RULE, "homes": out}


def blocked_cells(shapes: list, yaw: float) -> set:
    """Grid cells where the robot outline at this heading touches something (separating axis test)."""
    c, s = math.cos(yaw), math.sin(yaw)
    corners = [(c * u - s * v, s * u + c * v) for u, v in ((-REAR, -HALF), (FRONT, -HALF), (FRONT, HALF), (-REAR, HALF))]
    out = set()
    for x0, y0, x1, y1 in shapes:
        box = ((x0, y0), (x1, y0), (x1, y1), (x0, y1))
        axes = []
        for ax, ay in ((1, 0), (0, 1), (c, s), (-s, c)):
            a = [ax * x + ay * y for x, y in corners]
            b = [ax * x + ay * y for x, y in box]
            axes.append((ax, ay, min(b) - max(a), max(b) - min(a)))  # centre projections that overlap
        lo_x, hi_x = axes[0][2], axes[0][3]
        lo_y, hi_y = axes[1][2], axes[1][3]
        for i in range(math.floor(lo_x / GRID), math.ceil(hi_x / GRID) + 1):
            for j in range(math.floor(lo_y / GRID), math.ceil(hi_y / GRID) + 1):
                if all(lo < ax * i * GRID + ay * j * GRID < hi for ax, ay, lo, hi in axes):
                    out.add((i, j))
    return out


def reachable(name: str) -> set:
    """Grid cells the outline can reach from the start. It may turn and slide sideways, which a differential drive
    cannot, so this is an upper bound: a room missing here is surely out of reach."""
    home, shapes = HOMES[name], shapes_of(name)
    x0, y0, x1, y1 = world_box(home, extent(home))
    blocked = [blocked_cells(shapes, 2 * math.pi * k / HEADINGS) for k in range(HEADINGS)]
    first = (0, 0, 0)
    seen_states, stack = {first}, [first]
    while stack:
        i, j, k = stack.pop()
        for n in ((i + 1, j, k), (i - 1, j, k), (i, j + 1, k), (i, j - 1, k), (i, j, (k + 1) % HEADINGS), (i, j, (k - 1) % HEADINGS)):
            if n not in seen_states and x0 <= n[0] * GRID <= x1 and y0 <= n[1] * GRID <= y1 and n[:2] not in blocked[n[2]]:
                seen_states.add(n)
                stack.append(n)
    return {(i, j) for i, j, _ in seen_states}


def report(name: str) -> str:
    home, cells = HOMES[name], reachable(name)
    yes, no = [], []
    for room, rect in home["rooms"].items():
        x0, y0, x1, y1 = world_box(home, rect)
        hit = any(x0 <= i * GRID <= x1 and y0 <= j * GRID <= y1 for i, j in cells)
        (yes if hit else no).append(room)
    lost = [g["room"] for g in goals()["homes"][name]
            if (round(g["x_m"] / GRID), round(g["y_m"] / GRID)) not in cells]
    widths = ", ".join(f"{d} {((r[2] - r[0]) if a == 'x' else (r[3] - r[1])) / home['px_per_m']:.2f}" for d, a, r in home["doors"])
    return (f"{name}\n  door widths, m: {widths}\n  rooms entered: {', '.join(yes)}\n"
            f"  rooms NOT entered: {', '.join(no) or 'none'}\n  goals NOT reached: {', '.join(lost) or 'none'}")


# ---- picture ----------------------------------------------------------------------------------------------------------

def picture(name: str, goal_list: list) -> str:
    """Top view as SVG, drawn from the built SDF, with room names and door widths."""
    home, k = HOMES[name], 90  # picture pixels per metre
    x0, y0, x1, y1 = world_box(home, extent(home))
    X = lambda x: f"{(x - x0) * k + 20:.1f}"
    Y = lambda y: f"{(y1 - y) * k + 50:.1f}"
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{(x1 - x0) * k + 40:.0f}" height="{(y1 - y0) * k + 70:.0f}" '
           'font-family="sans-serif" font-size="12" text-anchor="middle">',
           '<rect width="100%" height="100%" fill="#fff"/>',
           f'<text x="20" y="28" text-anchor="start" font-size="16">{home["title"]} ({name}). '
           'Red: door width, m. Green: start. Blue: goals.</text>']
    for part, corners in world_shapes(FOLDER / f"{name}.sdf").items():
        xs, ys = zip(*corners)
        wall = part.startswith("wall_")
        label = "" if wall else f"<title>{part}</title>"
        stroke = "" if wall else ' stroke="#7a6440"'  # outside the f-string: Python 3.10 allows no backslash inside one
        out.append(f'<rect x="{X(min(xs))}" y="{Y(max(ys))}" width="{(max(xs) - min(xs)) * k:.1f}" '
                   f'height="{(max(ys) - min(ys)) * k:.1f}" fill="{"#333" if wall else "#d8c3a0"}"'
                   f'{stroke}>{label}</rect>')
        if not wall and (max(xs) - min(xs)) * k > 30 and (max(ys) - min(ys)) * k > 18:
            word = part.split("_")[-1] if not part[-1].isdigit() else part.split("_")[-2]
            out.append(f'<text x="{X((min(xs) + max(xs)) / 2)}" y="{Y((min(ys) + max(ys)) / 2)}" font-size="9" fill="#54432a">{word}</text>')
    for room, rect in home["rooms"].items():
        a, b, c, d = world_box(home, rect)
        out.append(f'<text x="{X((a + c) / 2)}" y="{Y((b + d) / 2)}" font-weight="bold">{room.replace("_", " ")}</text>')
    for _, axis, rect in home["doors"]:
        a, b, c, d = world_box(home, rect)
        width = (c - a) if axis == "x" else (d - b)
        out.append(f'<line x1="{X(a if axis == "x" else (a + c) / 2)}" y1="{Y((b + d) / 2 if axis == "x" else b)}" '
                   f'x2="{X(c if axis == "x" else (a + c) / 2)}" y2="{Y((b + d) / 2 if axis == "x" else d)}" stroke="#d00" stroke-width="3"/>'
                   f'<text x="{X((a + c) / 2)}" y="{Y((b + d) / 2)}" dy="-4" fill="#d00">{width:.2f}</text>')
    out.append(f'<circle cx="{X(0)}" cy="{Y(0)}" r="8" fill="#2a2"/>')
    for n, g in enumerate(goal_list, 1):
        out.append(f'<circle cx="{X(g["x_m"])}" cy="{Y(g["y_m"])}" r="9" fill="#26c"/>'
                   f'<text x="{X(g["x_m"])}" y="{Y(g["y_m"])}" dy="4" fill="#fff">{n}</text>')
    return "\n".join(out) + "\n</svg>\n"


# ---- arrangements that change between runs ----------------------------------------------------------------------------

def reach_of(part: str) -> float | None:
    """How far this thing may move between runs, m. None: it is fixed (beds, wardrobes, counters and so on)."""
    return next((v["reach_m"] for k, v in VARIANTS.items() if k != "why" and any(w in part for w in v["words"])), None)


def swing(home: dict, axis: str, rect: tuple) -> tuple:
    """The floor a door leaf sweeps: the opening widened by its own width on both sides."""
    x0, y0, x1, y1 = world_box(home, rect)
    width = x1 - x0 if axis == "x" else y1 - y0
    return (x0, y0 - width, x1, y1 + width) if axis == "x" else (x0 - width, y0, x1 + width, y1)


def arrangement(name: str, seed: int) -> dict:
    """The home's layout with its loose things moved, the same every time for one seed. A moved thing stays in its
    room, overlaps nothing, blocks no door, and leaves the start and the goals clear. No robot setting is used."""
    home, plan, rng = HOMES[name], layout(name), random.Random(f"{name}:{seed}")
    box = lambda cx, cy, sx, sy: (cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2)
    outline = lambda f, x=None, y=None: box(f[2] if x is None else x, f[3] if y is None else y, *footprint(f[1], f[4], f[5]))
    overlaps = lambda a, b: min(a[2], b[2]) - max(a[0], b[0]) > 1e-3 and min(a[3], b[3]) - max(a[1], b[1]) > 1e-3
    gap = lambda p, b: math.hypot(max(b[0] - p[0], 0, p[0] - b[2]), max(b[1] - p[1], 0, p[1] - b[3]))
    walls = [box(*w[1:]) for w in plan["walls"]]
    swings = [swing(home, axis, rect) for _, axis, rect in home["doors"]]
    rooms = [world_box(home, r) for r in home["rooms"].values()]
    keep = [((0.0, 0.0), 0.32)] + [((g["x_m"], g["y_m"]), HALF) for g in  # 0.32 m: the outline's far corner
                                   json.loads((FOLDER / "goals.json").read_text())["homes"][name]]
    furniture = list(plan["furniture"])
    for i, (part, kind, cx, cy, sx, sy, h) in enumerate(furniture):
        reach = reach_of(part)
        if reach is None:
            continue
        room = next((r for r in rooms if r[0] <= cx <= r[2] and r[1] <= cy <= r[3]), None)
        others = walls + swings + [outline(f) for j, f in enumerate(furniture) if j != i]
        for _ in range(100):  # a thing with no free place nearby stays where it was
            far, turn = reach * math.sqrt(rng.random()), rng.uniform(0, 2 * math.pi)
            x, y = round(cx + far * math.cos(turn), 3), round(cy + far * math.sin(turn), 3)
            here = outline(furniture[i], x, y)
            if (room and room[0] <= x <= room[2] and room[1] <= y <= room[3] and math.dist((x, y), (cx, cy)) <= reach
                    and not any(overlaps(here, o) for o in others) and all(gap(p, here) >= d for p, d in keep)):
                furniture[i] = (part, kind, x, y, sx, sy, h)
                break
    return {**plan, "furniture": furniture,
            "comment": plan["comment"].replace(" -->", f" Arrangement seed {seed}: loose things moved. -->")}


def outputs() -> dict:
    """Path -> text of every generated file. The SDFs must be written first: goals and pictures read them."""
    worlds = {FOLDER / f"{n}.sdf": flat.build(layout(n)) for n in HOMES}
    for path, text in worlds.items():
        if not path.exists() or path.read_text() != text:
            return worlds
    points = goals()
    return {**worlds, FOLDER / "goals.json": json.dumps(points, indent=1) + "\n",
            **{FOLDER / f"{n}.svg": picture(n, points["homes"][n]) for n in HOMES}}


COLOURS = {"wall": (205, 200, 190), "bed": (130, 150, 190), "sofa": (110, 150, 130), "chair": (190, 130, 80),
           "table": (175, 125, 85), "wardrobe": (160, 115, 80), "toilet": (225, 235, 240), "fridge": (150, 165, 180)}
CUT = 1.0  # walls are drawn this high in the 3D view, so the rooms can be seen


def view(name: str) -> str:
    """A 3D picture of one home, walls cut at CUT. Needs the downloaded models."""
    home, plan = HOMES[name], layout(name)
    parts = []
    for _, cx, cy, sx, sy in plan["walls"]:
        parts.append((mesh.box((cx, cy, CUT / 2), (sx, sy, CUT)), COLOURS["wall"]))
    for part, kind, cx, cy, sx, sy, h in plan["furniture"]:
        colour = next((c for word, c in COLOURS.items() if word in part), (200, 170, 130))
        if part in home.get("models", {}):
            model, back = home["models"][part]
            yaw, scale, at = placing(model, back, *footprint(kind, sx, sy), h)
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            tris = mesh.triangles(flat.WORLDS / "models" / model / FURNITURE["bounds"][model]["mesh"])

            def move(p):
                x, y, z = (v * k for v, k in zip(p, scale))
                return (cx + at[0] + c * x - s * y, cy + at[1] + s * x + c * y, at[2] + z)
            parts.append(([tuple(map(move, t)) for t in tris], colour))
        else:
            for _, (x, y, z), shape, size in flat.parts_for(kind, sx, sy, h):
                extent_ = size if shape == "box" else (2 * size[0], 2 * size[0], size[1])
                parts.append((mesh.box((cx + x, cy + y, z), extent_), colour))
    return mesh.iso_svg(parts, 120, f"{home['title']} (walls cut at {CUT:.0f} m)")


if __name__ == "__main__":
    if sys.argv[1:] == ["report"]:
        print("\n".join(report(n) for n in HOMES))
    elif sys.argv[1:2] == ["variant"]:  # homes.py variant hdb_4room 7, then world:=homes/hdb_4room_seed7
        out = FOLDER / f"{sys.argv[2]}_seed{int(sys.argv[3])}.sdf"
        out.write_text(flat.build(arrangement(sys.argv[2], int(sys.argv[3]))))
        print(out)
    elif sys.argv[1:2] == ["view"]:  # homes.py view hdb_4room out.svg
        Path(sys.argv[3]).write_text(view(sys.argv[2]))
    else:
        FOLDER.mkdir(exist_ok=True)
        for n in HOMES:
            (FOLDER / f"{n}.sdf").write_text(flat.build(layout(n)))
        for path, text in outputs().items():
            path.write_text(text)
