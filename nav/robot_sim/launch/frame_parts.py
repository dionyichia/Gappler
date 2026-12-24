"""Boxes of the open frame on the deck of the simulated Gappler base (T0.25a).

Stdlib only, so bench L0 tests import it without ROS. Each box is
(x0, x1, y0, y1, z0, z1, mass_kg) in metres from robot_base_link: x forward (arm side),
z up from the floor. robot_sim.launch.py passes each box to the xacro as one string.
"""


def frame_boxes(frame: dict, posts: dict, chassis: dict, arm_z: float) -> dict[str, tuple[float, ...]]:
    """Every frame part as a box. arm_z is geometry.arm_mount z: the top plate's top face."""
    deck = chassis["collision_top_z_m"]
    half = frame["extrusion_m"] / 2
    top = frame["top_plate"]
    top_bottom = arm_z - top["thickness_m"]
    boxes = {}

    cage = frame["cage_post"]
    for x_name, x in zip(("front", "rear"), cage["x_m"]):
        for y_name, y in (("left", cage["y_m"]), ("right", -cage["y_m"])):
            boxes[f"cage_post_{x_name}_{y_name}"] = (
                x - half, x + half, y - half, y + half, deck, top_bottom, cage["mass_kg"])

    middle = frame["middle_plate"]
    boxes["middle_plate"] = (*middle["x_m"], -middle["half_width_m"], middle["half_width_m"],
                             middle["top_z_m"] - middle["thickness_m"], middle["top_z_m"], middle["mass_kg"])
    boxes["top_plate"] = (*top["x_m"], -top["half_width_m"], top["half_width_m"],
                          top_bottom, arm_z, top["mass_kg"])
    for name in ("battery_box", "computer_box"):
        part = frame[name]
        boxes[name] = (*part["x_m"], *part["y_m"], *part["z_m"], part["mass_kg"])

    # Side rails at deck and top-plate height, from behind the chassis (the measured overhang) to the cage.
    rails = frame["rails"]
    rear = -chassis["length_m"] / 2 - rails["rear_overhang_m"]
    for side, y in (("left", rails["y_m"]), ("right", -rails["y_m"])):
        y0, y1 = y - half, y + half
        boxes[f"rail_bottom_{side}"] = (rear, rails["front_x_m"], y0, y1, deck, deck + 2 * half, rails["mass_kg"])
        boxes[f"rail_top_{side}"] = (rear, rails["front_x_m"], y0, y1, arm_z - 2 * half, arm_z, rails["mass_kg"])
        # Tall post standing on the bottom rail.
        size = posts["size_m"]
        boxes[f"post_{side}"] = (posts["x_m"] - size / 2, posts["x_m"] + size / 2, y - size / 2, y + size / 2,
                                 deck + 2 * half, posts["top_z_m"], posts["mass_kg"])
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