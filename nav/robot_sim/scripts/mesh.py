"""Triangles of the furniture meshes (COLLADA and OBJ), in metres with z up. Stdlib only."""
from pathlib import Path
import xml.etree.ElementTree as ET

NS = "{http://www.collada.org/2005/11/COLLADASchema}"
IDENTITY = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]


def times(a: list, b: list) -> list:
    return [sum(a[4 * r + k] * b[4 * k + c] for k in range(4)) for r in range(4) for c in range(4)]


def obj(path: Path) -> list:
    points, out = [], []
    for line in path.read_text().splitlines():
        word, *rest = line.split() or [""]
        if word == "v":
            points.append(tuple(map(float, rest[:3])))
        elif word == "f":
            face = [points[int(v.split("/")[0]) - 1] for v in rest]
            out += [(face[0], face[i], face[i + 1]) for i in range(1, len(face) - 1)]
    return out


def dae(path: Path) -> list:
    root = ET.parse(path).getroot()
    unit = float(root.find(f"{NS}asset/{NS}unit").get("meter"))
    assert root.findtext(f"{NS}asset/{NS}up_axis") == "Z_UP", f"{path} is not z up"
    meshes = {}
    for geometry in root.iter(f"{NS}geometry"):
        mesh = geometry.find(f"{NS}mesh")
        sources = {}
        for source in mesh.findall(f"{NS}source"):
            values = [float(v) for v in source.findtext(f"{NS}float_array", "").split()]
            sources[source.get("id")] = [tuple(values[i:i + 3]) for i in range(0, len(values) - 2, 3)]
        verts = mesh.find(f"{NS}vertices")
        points = sources[verts.find(f"{NS}input[@semantic='POSITION']").get("source")[1:]]
        triangles = []
        for block in mesh:
            kind = block.tag[len(NS):]
            if kind not in ("triangles", "polylist"):
                continue
            inputs = block.findall(f"{NS}input")
            step = 1 + max(int(i.get("offset")) for i in inputs)
            at = next(int(i.get("offset")) for i in inputs if i.get("semantic") == "VERTEX")
            index = [int(v) for v in block.findtext(f"{NS}p").split()][at::step]
            counts = ([3] * (len(index) // 3) if kind == "triangles"
                      else [int(v) for v in block.findtext(f"{NS}vcount").split()])
            start = 0
            for n in counts:
                face = [points[i] for i in index[start:start + n]]
                triangles += [(face[0], face[i], face[i + 1]) for i in range(1, n - 1)]
                start += n
        meshes[geometry.get("id")] = triangles
    out = []

    def walk(node, parent):
        here = parent
        for child in node:
            if child.tag == f"{NS}matrix":
                here = times(here, [float(v) for v in child.text.split()])
            assert child.tag not in (f"{NS}translate", f"{NS}rotate", f"{NS}scale"), f"{path}: unhandled transform"
        move = lambda p: tuple(unit * (here[4 * r] * p[0] + here[4 * r + 1] * p[1] + here[4 * r + 2] * p[2] + here[4 * r + 3])
                               for r in range(3))
        for child in node.findall(f"{NS}instance_geometry"):
            out.extend(tuple(map(move, t)) for t in meshes[child.get("url")[1:]])
        for child in node.findall(f"{NS}node"):
            walk(child, here)

    for scene in root.iter(f"{NS}visual_scene"):
        for node in scene.findall(f"{NS}node"):
            walk(node, IDENTITY)
    return out


def triangles(path: Path) -> list:
    return obj(path) if path.suffix == ".obj" else dae(path)


def bounds(tris: list) -> tuple:
    """(lowest xyz, highest xyz)."""
    axes = list(zip(*(p for t in tris for p in t)))
    return tuple(map(min, axes)), tuple(map(max, axes))


def box(centre: tuple, size: tuple) -> list:
    """The 12 triangles of a box."""
    corner = lambda i: tuple(c + (d / 2 if i >> k & 1 else -d / 2) for k, (c, d) in enumerate(zip(centre, size)))
    quads = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    return [t for a, b, c, d in quads for t in ((corner(a), corner(b), corner(c)), (corner(a), corner(c), corner(d)))]


def split(t: tuple, longest: float) -> list:
    """The triangle cut in halves until no edge is longer, so that far-to-near drawing sorts large faces correctly."""
    edge = lambda i: sum((a - b) ** 2 for a, b in zip(t[i], t[(i + 1) % 3]))
    i = max(range(3), key=edge)
    if edge(i) <= longest ** 2:
        return [t]
    a, b, c = t[i], t[(i + 1) % 3], t[(i + 2) % 3]
    mid = tuple((x + y) / 2 for x, y in zip(a, b))
    return split((a, mid, c), longest) + split((mid, b, c), longest)


def iso_svg(parts: list, px_per_m: float = 90, title: str = "") -> str:
    """A 3D view as SVG. parts: (triangles, (r, g, b)). Looks from the south-east, above; far faces are drawn first."""
    cx, cy, rise = 0.5 ** 0.5, 0.5 ** 0.5, 0.62  # turned 45 degrees; rise: how much of depth shows as height
    lift = (1 - rise ** 2) ** 0.5
    faces = []
    for tris, colour in parts:
        for t in (piece for whole in tris for piece in split(whole, 0.25)):
            turned = [(cx * x + cy * y, -cy * x + cx * y, z) for x, y, z in t]
            flat = [(u * px_per_m, -(v * rise + z * lift) * px_per_m) for u, v, z in turned]
            a, b, c = turned
            n = [(b[i - 2] - a[i - 2]) * (c[i - 1] - a[i - 1]) - (b[i - 1] - a[i - 1]) * (c[i - 2] - a[i - 2]) for i in range(3)]
            size = sum(k * k for k in n) ** 0.5
            if not size:
                continue
            shade = 0.55 + 0.45 * abs(0.3 * n[0] - 0.4 * n[1] + 0.87 * n[2]) / size
            depth = sum(v * lift - z * rise for _, v, z in turned) / 3
            faces.append((depth, flat, tuple(min(255, int(k * shade)) for k in colour)))
    faces.sort(key=lambda f: -f[0])
    xs, ys = [p[0] for f in faces for p in f[1]], [p[1] for f in faces for p in f[1]]
    x0, y0, w, h = min(xs) - 20, min(ys) - 40, max(xs) - min(xs) + 40, max(ys) - min(ys) + 60
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{w:.0f}" height="{h:.0f}" viewBox="{x0:.0f} {y0:.0f} {w:.0f} {h:.0f}">',
           f'<rect x="{x0:.0f}" y="{y0:.0f}" width="{w:.0f}" height="{h:.0f}" fill="#fff"/>',
           f'<text x="{x0 + 10:.0f}" y="{y0 + 22:.0f}" font-family="sans-serif" font-size="16">{title}</text>']
    for _, flat, colour in faces:
        points = " ".join(f"{x:.1f},{y:.1f}" for x, y in flat)
        fill = "#%02x%02x%02x" % colour
        out.append(f'<polygon points="{points}" fill="{fill}" stroke="{fill}" stroke-width="0.5"/>')
    return "\n".join(out) + "\n</svg>\n"
