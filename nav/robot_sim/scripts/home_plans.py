"""Traced floor plans of the homes beyond the first three (T0.25n). homes.py turns them into worlds.

Every number in a plan is a pixel on the source image at the size named there (x right, y down). The scale comes
from the stated floor area: it is chosen so the traced walls and rooms cover that area. So a plan needs only:
  walls      solid rectangles
  doors      (name, "x" or "y": the axis the opening runs along, rectangle of the opening)
  rooms      name -> rectangle
  items      large things the plan draws: (type, x0, y0, x1, y1) plus the side that is against the wall (N E S W)
  chairs     (x, y, side of the chair's back)
  loose      small things the plan does not draw: type -> room. Their spot is computed (homes.place), not chosen.
  goal_rooms the five rooms of homes.GOAL_RULE
"""

PLANS = {
    # ---- HDB flats: Qanvast article, 2100 px wide images, screenshot pixels (1211 wide) ------------------------------
    "hdb_2room_a": {
        "title": "HDB 2-room Flexi (type I), Waterfront @ Northshore", "image": "581038/8be71368d7", "area_m2": 38,
        "start": (725, 560),
        "walls": [
            (428, 193, 668, 218), (428, 218, 448, 440), (644, 218, 668, 293), (662, 293, 668, 367),
            (668, 251, 908, 275), (898, 275, 908, 512), (428, 432, 686, 440), (505, 440, 515, 590), (515, 575, 668, 590),
            (660, 440, 686, 505), (782, 512, 913, 532), (782, 640, 913, 660), (893, 532, 913, 640), (782, 532, 802, 572),
            (782, 625, 802, 640), (301, 583, 505, 597), (301, 597, 325, 732), (325, 722, 668, 732), (325, 680, 390, 722),
            (628, 675, 678, 722), (668, 680, 782, 700), (772, 660, 806, 680),
        ],
        "doors": [("bedroom", "y", (657, 367, 668, 432)), ("bathroom", "y", (660, 505, 668, 575)),
                  ("shelter", "y", (782, 572, 802, 625))],
        "rooms": {"bedroom": (448, 218, 657, 432), "living": (668, 275, 898, 512), "entry": (668, 505, 782, 680),
                  "bathroom": (515, 440, 660, 575), "kitchen": (325, 597, 668, 722), "shelter": (802, 532, 893, 640)},
        "goal_rooms": ["bedroom", "living", "kitchen", "bathroom", "shelter"],
        "items": [("bed", 448, 218, 610, 348, "W"), ("wardrobe", 448, 385, 541, 432, "S"), ("console", 668, 275, 702, 367, "W"),
                  ("coffee", 759, 309, 805, 367, None), ("sofa", 830, 279, 892, 400, "E"), ("dining", 796, 444, 855, 512, None),
                  ("fridge", 570, 663, 628, 722, "S"), ("counter", 395, 680, 570, 722, None), ("washer", 327, 628, 375, 678, None),
                  ("toilet", 515, 455, 563, 482, "W"), ("basin", 515, 518, 543, 555, None)],
        "chairs": [(778, 478, "W"), (874, 478, "E")],
        "loose": {"fan": "living", "bin": "kitchen", "slippers": "entry", "shoe_rack": "entry", "laundry_rack": "living"},
    },
    "hdb_2room_b": {
        "title": "HDB 2-room Flexi (type II), Waterfront @ Northshore", "image": "581039/c99485737c", "area_m2": 47,
        "start": (721, 560),
        "walls": [
            (472, 204, 668, 230), (472, 230, 489, 450), (668, 204, 673, 355), (673, 204, 884, 230), (864, 230, 884, 522),
            (489, 443, 673, 450), (536, 450, 545, 577), (545, 570, 690, 577), (673, 517, 690, 570), (770, 522, 883, 539),
            (770, 662, 883, 680), (865, 539, 883, 662), (770, 539, 787, 585), (770, 630, 787, 662), (331, 565, 536, 577),
            (331, 577, 352, 712), (352, 703, 646, 712), (352, 673, 410, 703), (646, 673, 673, 712), (673, 675, 770, 697),
            (763, 673, 790, 675),
        ],
        "doors": [("bedroom", "y", (668, 355, 673, 443)), ("bathroom", "y", (667, 450, 673, 517)),
                  ("shelter", "y", (770, 585, 787, 630))],
        "rooms": {"bedroom": (489, 230, 668, 443), "living": (673, 230, 864, 522), "entry": (673, 517, 770, 675),
                  "bathroom": (545, 450, 667, 570), "kitchen": (352, 577, 673, 703), "shelter": (787, 539, 865, 662)},
        "goal_rooms": ["bedroom", "living", "kitchen", "bathroom", "shelter"],
        "items": [("bed", 489, 259, 626, 370, "W"), ("nightstand", 489, 230, 520, 258, "W"),
                  ("wardrobe", 489, 404, 590, 443, "S"), ("sofa", 673, 243, 732, 348, "W"), ("coffee", 764, 270, 803, 320, None),
                  ("console", 834, 230, 864, 360, "E"), ("dining", 779, 430, 864, 488, None),
                  ("fridge", 598, 643, 646, 694, "S"), ("counter", 417, 657, 598, 703, None), ("washer", 352, 622, 394, 666, None),
                  ("toilet", 545, 528, 586, 553, "W"), ("basin", 545, 462, 570, 495, None)],
        "chairs": [(805, 413, "N"), (843, 413, "N"), (805, 505, "S"), (843, 505, "S")],
        "loose": {"fan": "living", "plant": "living", "bin": "kitchen", "slippers": "entry", "shoe_rack": "entry",
                  "laundry_rack": "living"},
    },
    "hdb_3room_a": {
        "title": "HDB 3-room, Pine Vista", "image": "581054/c7bb326929", "area_m2": 69,
        "start": (452, 500),
        "walls": [
            (243, 230, 509, 241), (243, 241, 262, 385), (247, 385, 259, 515), (243, 515, 389, 536), (243, 536, 263, 650),
            (243, 650, 389, 670), (368, 536, 389, 546), (368, 608, 389, 650), (509, 146, 531, 370), (531, 146, 950, 158),
            (723, 158, 733, 375), (928, 158, 950, 590), (531, 368, 652, 375), (733, 375, 742, 380), (733, 448, 742, 461),
            (742, 455, 808, 461), (880, 455, 928, 461), (634, 455, 657, 590), (708, 455, 733, 461), (788, 461, 796, 590),
            (634, 590, 950, 598), (490, 586, 516, 670), (389, 647, 490, 670), (509, 670, 516, 768), (509, 768, 742, 790),
            (732, 598, 742, 768), (634, 598, 645, 650), (634, 727, 645, 768),
        ],
        "doors": [("bedroom_2", "x", (652, 368, 723, 375)), ("main_bedroom", "y", (733, 380, 742, 448)),
                  ("bathroom", "x", (657, 455, 708, 461)), ("main_bathroom", "x", (808, 455, 880, 461)),
                  ("shelter", "y", (368, 546, 389, 608)), ("yard", "y", (634, 650, 645, 727))],
        "rooms": {"living": (262, 241, 509, 515), "entry": (389, 515, 509, 647), "corridor": (509, 375, 733, 455),
                  "main_bedroom": (733, 158, 928, 455), "bedroom_2": (531, 158, 723, 368), "kitchen": (516, 461, 634, 768),
                  "yard": (645, 598, 732, 768), "bathroom": (657, 461, 788, 590), "main_bathroom": (796, 461, 928, 590),
                  "shelter": (263, 536, 368, 650)},
        "goal_rooms": ["main_bedroom", "bedroom_2", "kitchen", "bathroom", "yard"],
        "items": [("bed", 778, 188, 928, 310, "E"), ("nightstand", 895, 158, 928, 188, "E"),
                  ("wardrobe", 885, 346, 928, 455, "E"), ("bed", 531, 175, 682, 297, "W"), ("wardrobe", 531, 325, 624, 368, "S"),
                  ("sofa", 262, 241, 328, 396, "W"), ("coffee", 357, 278, 400, 365, None), ("console", 476, 268, 509, 375, "E"),
                  ("dining", 270, 433, 363, 478, None), ("counter", 516, 461, 634, 497, None),
                  ("fridge", 516, 585, 570, 642, "W"), ("counter", 516, 662, 558, 727, None),
                  ("counter", 516, 727, 634, 768, None), ("washer", 688, 722, 732, 768, None),
                  ("toilet", 742, 488, 788, 515, "E"), ("basin", 657, 530, 684, 570, None),
                  ("toilet", 882, 488, 928, 515, "E"), ("basin", 900, 534, 928, 575, None)],
        "chairs": [(296, 415, "N"), (338, 415, "N"), (296, 496, "S"), (338, 496, "S")],
        "loose": {"fan": "living", "plant": "living", "toy_box": "living", "bin": "kitchen", "slippers": "entry",
                  "shoe_rack": "entry", "laundry_rack": "main_bedroom", "step_stool": "kitchen"},
    },
}
