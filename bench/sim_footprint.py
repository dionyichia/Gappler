"""Distance between the simulated robot's outline and the boxes of a sim world (T0.25a). Stdlib only."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def box(x: float, y: float, width: float, depth: float, yaw: float = 0.0) -> list:
    """Corners of a rectangle centred at (x, y), turned by yaw."""
    c, s = math.cos(yaw), math.sin(yaw)
    return [(x + c * u - s * v, y + s * u + c * v)
            for u, v in ((-width / 2, -depth / 2), (width / 2, -depth / 2), (width / 2, depth / 2), (-width / 2, depth / 2))]


def world_shapes(world: Path) -> dict:
    """Every box and upright cylinder of an SDF world as the corners of its floor outline."""
    shapes = {}
    for model in ET.parse(world).getroot().iter("model"):
        size = model.find(".//collision/geometry/box/size")
        radius = model.find(".//collision/geometry/cylinder/radius")
        if size is None and radius is None:
            continue
        x, y, _, roll, pitch, yaw = map(float, model.findtext("pose").split())
        assert roll == pitch == 0, f"{model.get('name')} is tipped over, which this check does not handle"
        if size is not None:
            width, depth, _ = map(float, size.text.split())
            shapes[model.get("name")] = box(x, y, width, depth, yaw)
        else:
            # 48 sides drawn around the circle, so the outline is never smaller than the pillar.
            r = float(radius.text) / math.cos(math.pi / 48)
            shapes[model.get("name")] = [(x + r * math.cos(i * math.pi / 24), y + r * math.sin(i * math.pi / 24))
                                         for i in range(48)]
    return shapes


def edges(corners: list):
    return ((corners[i - 1], corners[i]) for i in range(len(corners)))


def clearance(robot: tuple, pose: tuple, shape: list) -> float:
    """Gap between the robot rectangle (rear x, front x, half width) at pose (x, y, yaw) and a convex shape; 0 if they overlap."""
    rear, front, half = robot
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    a = [(x + c * u - s * v, y + s * u + c * v) for u, v in ((rear, -half), (front, -half), (front, half), (rear, half))]
    # Two convex shapes are apart exactly when their shadows separate along the normal of one of their edges.
    for corners in (a, shape):
        apart = False
        for (x0, y0), (x1, y1) in edges(corners):
            ax, ay = y1 - y0, x0 - x1
            p = [ax * px + ay * py for px, py in a]
            q = [ax * px + ay * py for px, py in shape]
            if max(p) < min(q) or max(q) < min(p):
                apart = True
                break
        if apart:
            break
    else:
        return 0.0
    # Apart: the shortest gap runs from a corner of one to an edge of the other.
    def to_edge(point, start, end):
        dx, dy = end[0] - start[0], end[1] - start[1]
        t = max(0.0, min(1.0, ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / (dx * dx + dy * dy)))
        return math.hypot(point[0] - start[0] - t * dx, point[1] - start[1] - t * dy)

    return min(to_edge(point, start, end)
               for corners, other in ((a, shape), (shape, a)) for point in corners for start, end in edges(other))


def judge_world(world: str, error, known: dict) -> tuple:
    """Verdict for one world's result: (word, ok). error is the failure message, or None when the checks passed.

    A world listed in `known` may fail only by a collision (an expected failure, XFAIL). If it then passes the
    test fails (XPASS), so the list is emptied when the settings are fixed rather than hiding the fix.
    """
    if error is None:
        return ("XPASS", False) if world in known else ("PASS", True)
    if world in known and error.startswith("the robot hit"):
        return ("XFAIL", True)
    return ("FAIL", False)
