"""Boxes of the open frame on the deck of the simulated Gappler base (T0.25a).

Stdlib only, so bench L0 tests import it without ROS. Each box is
(x0, x1, y0, y1, z0, z1, mass_kg) in metres from robot_base_link: x forward (arm side),
z up from the floor. robot_sim.launch.py passes each box to the xacro as one string.
"""


def frame_boxes(frame: dict, posts: dict, chassis: dict, arm_z: float) -> dict[str, tuple[float, ...]]:
    """Every frame part as a box. arm_z is geometry.arm_mount z: the top plate's top face."""
    deck = chassis["collision_top_z_m"]
    size = frame["extrusion_m"]
    half = size / 2
    top = frame["top_plate"]
    under_top = arm_z - top["thickness_m"]
    boxes = {}

    def beam(name, *box):
        length = max(box[1] - box[0], box[3] - box[2], box[5] - box[4])
        boxes[name] = (*box, length * frame["beam_kg_per_m"])

    def upright(name, x, y, z0, z1, width=size):
        beam(name, x - width / 2, x + width / 2, y - width / 2, y + width / 2, z0, z1)

    front_x, rear_x = frame["cage_post"]["x_m"]
    rails = frame["rails"]
    rail_rear = -chassis["length_m"] / 2 - rails["rear_overhang_m"]
    middle = frame["middle_plate"]
    under_middle = middle["top_z_m"] - middle["thickness_m"]
    for side, sign in (("left", 1), ("right", -1)):
        y = sign * frame["beam_y_m"]
        upright(f"cage_post_front_{side}", front_x, y, deck, under_top)
        upright(f"cage_post_rear_{side}", rear_x, y, deck, under_top)
        upright(f"rear_post_{side}", frame["rear_post"]["x_m"], y, deck, arm_z - size)
        beam(f"middle_beam_{side}", rear_x + half, front_x - half, y - half, y + half, under_middle - size, under_middle)
        beam(f"rail_top_{side}", rail_rear, rear_x - half, y - half, y + half, arm_z - size, arm_z)
        y = sign * rails["bottom_y_m"]
        beam(f"rail_bottom_{side}", rail_rear, rails["bottom_front_x_m"], y - half, y + half, deck, deck + size)
        upright(f"post_{side}", posts["x_m"], y, deck + size, posts["top_z_m"], posts["size_m"])
    upright("arm_post", frame["arm_post"]["x_m"], frame["arm_post"]["y_m"], deck, under_top)

    inner = rails["bottom_y_m"] - posts["size_m"] / 2
    beam("cross_beam", posts["x_m"] - half, posts["x_m"] + half, -inner, inner, arm_z, arm_z + size)
    reach, y = frame["deck_beams"]["half_length_m"], frame["deck_beams"]["centre_y_m"]
    beam("deck_beam_front", front_x - half, front_x + half, -reach, reach, deck, deck + size)
    beam("deck_beam_rear", rear_x - half, rear_x + half, -reach, reach, deck, deck + size)
    beam("deck_beam_centre", rear_x + half, front_x - half, y - half, y + half, deck, deck + size)

    for name, plate, z0, z1 in (("middle_plate", middle, under_middle, middle["top_z_m"]),
                                ("top_plate", top, under_top, arm_z)):
        boxes[name] = (*plate["x_m"], -plate["half_width_m"], plate["half_width_m"], z0, z1, plate["mass_kg"])
    for name in ("battery_box", "computer_box"):
        part = frame[name]
        boxes[name] = (*part["x_m"], *part["y_m"], *part["z_m"], part["mass_kg"])
    return boxes


def body_boxes(frame: dict, posts: dict, chassis: dict, arm_z: float) -> list[float]:
    """Every frame part and the chassis as x0 x1 y0 y1 z0 z1, one after another: the shape the LiDAR self-filter removes."""
    x, y = chassis["length_m"] / 2, chassis["width_m"] / 2
    boxes = [(-x, x, -y, y, chassis["collision_bottom_z_m"], chassis["collision_top_z_m"])]
    boxes += [box[:6] for box in frame_boxes(frame, posts, chassis, arm_z).values()]
    return [float(value) for box in boxes for value in box]


def distance_to_box(point: tuple[float, float, float], box: tuple[float, ...]) -> float:
    """Shortest distance from a point to a box; 0 when the point is inside."""
    gaps = [max(low - p, 0.0, p - high) for p, low, high in zip(point, box[0:6:2], box[1:6:2])]
    return sum(gap * gap for gap in gaps) ** 0.5