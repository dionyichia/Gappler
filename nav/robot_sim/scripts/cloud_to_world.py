#!/usr/bin/env python3
"""Build a 3D Gazebo world from a FAST-LIVO2 point cloud (T0.25c). Stdlib only.

Developer tool, run on the Mac (not installed by CMake):
    python3 nav/robot_sim/scripts/cloud_to_world.py <cloud_frame.json> <cloud.pcd> <out_dir>
Writes <out_dir>/lab.sdf and <out_dir>/lab.stl, and prints the recommended spawn point.
"""
import json
import math
import struct
import sys
from pathlib import Path

VOXEL_M = 0.10  # matches the 0.1 m accuracy the replica must meet
MIN_POINTS = 3  # drops stray single returns: glass, people walking past
Z_MIN_M = 0.10  # below this is floor; the flat ground plane replaces it, so the robot does not drive over bumpy cubes
Z_MAX_M = 3.20  # the ceiling is at about 2.65 m; above 3.2 m are reflections through windows
COLLISION_BAND_M = (0.10, 1.20)  # the robot's own height range, posts up to 1.1 m
GROUND_SIZE = 80  # metres, square; covers the lab with margin
WORLD_NAME = "room"  # Gazebo world name, not the file name: config/bridge.yaml bridges /world/room/... topics (ground truth, joint states), so every world is named room (as pillars.sdf and doorway.sdf are)
SCRIPT = "nav/robot_sim/scripts/cloud_to_world.py"
SOURCE_DIR = "nav/robot_sim/maps_source/lab3d/"
WORLD_DIR = "nav/robot_sim/worlds"
STL_HEADER = b"cloud_to_world.py voxel mesh"  # fixed text, no timestamps, so the bytes are reproducible
SPAWN_RADIUS_M = 3.0  # search area around the odom origin for the spawn point
SPAWN_STEP_M = 0.05  # search grid, and the rounding of the spawn point


def read_pcd(path):
    """List of (x, y, z) from a binary PCD with exactly FIELDS x y z, SIZE 4 4 4, TYPE F F F."""
    data = Path(path).read_bytes()
    marker = b"DATA binary\n"
    end = data.find(marker)
    if end < 0:
        raise ValueError(f"{path}: only DATA binary is supported")
    keys = {}
    for line in data[:end].decode("ascii").splitlines():
        if line and not line.startswith("#"):
            key, _, value = line.partition(" ")
            keys[key] = value.strip()
    for key, want in (("FIELDS", "x y z"), ("SIZE", "4 4 4"), ("TYPE", "F F F")):
        if keys.get(key) != want:
            raise ValueError(f"{path}: {key} must be {want!r}, got {keys.get(key)!r}")
    body = data[end + len(marker):]
    n = len(body) // 12
    if n != int(keys["POINTS"]) or len(body) != 12 * n:
        raise ValueError(f"{path}: header says {keys['POINTS']} points, body holds {len(body) / 12}")
    return list(struct.iter_unpack("<3f", body))


def rotation_matrix(q):
    """3x3 rotation matrix (rows) of a unit quaternion (x, y, z, w)."""
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def load_voxels(frame_json, pcd):
    """Set of (ix, iy, iz) voxels holding at least MIN_POINTS cloud points, in the odom frame."""
    frame = json.loads(Path(frame_json).read_text())["camera_init_to_odom"]
    t, R = frame["xyz"], rotation_matrix(frame["quat_xyzw"])
    counts = {}
    for p in read_pcd(pcd):
        d = [p[i] - t[i] for i in range(3)]
        o = [R[0][j] * d[0] + R[1][j] * d[1] + R[2][j] * d[2] for j in range(3)]  # Rt (p - t)
        if Z_MIN_M < o[2] < Z_MAX_M:
            key = tuple(math.floor(c / VOXEL_M) for c in o)
            counts[key] = counts.get(key, 0) + 1
    return {k for k, n in counts.items() if n >= MIN_POINTS}


def _faces():
    """(direction vector, 4 unit-cube corners counter-clockwise seen from outside) for the 6 faces."""
    out = []
    for d, (u, v) in enumerate(((1, 2), (2, 0), (0, 1))):  # (u, v, d) is a cyclic axis triple, u x v = d
        for sign in (1, -1):
            def corner(a, b, c=(sign > 0)):
                p = [0, 0, 0]
                p[u], p[v], p[d] = a, b, int(c)
                return tuple(p)
            quad = [corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1)]
            normal = [0, 0, 0]
            normal[d] = sign
            out.append((tuple(normal), quad if sign > 0 else quad[::-1]))
    return out


def stl_bytes(voxels):
    """(binary STL bytes, triangle count): each voxel face without a kept neighbour is 2 triangles."""
    faces, body, count = _faces(), [], 0
    for v in sorted(voxels):
        for normal, quad in faces:
            if (v[0] + normal[0], v[1] + normal[1], v[2] + normal[2]) in voxels:
                continue
            pts = [[(v[i] + c[i]) * VOXEL_M for i in range(3)] for c in quad]
            for tri in ((pts[0], pts[1], pts[2]), (pts[0], pts[2], pts[3])):
                body.append(struct.pack("<12fH", *normal, *tri[0], *tri[1], *tri[2], 0))
                count += 1
    return STL_HEADER.ljust(80, b" ") + struct.pack("<I", count) + b"".join(body), count


def band_cells(voxels):
    """Set of (ix, iy) whose column holds a voxel with its z centre in COLLISION_BAND_M."""
    lo, hi = COLLISION_BAND_M
    return {(ix, iy) for ix, iy, iz in voxels if lo <= (iz + 0.5) * VOXEL_M <= hi}


def merge_boxes(cells):
    """Greedy rectangles (row0, row1, col0, col1), inclusive. Row runs, then equal runs stacked downwards."""
    runs = {}  # row -> list of (col0, col1)
    for r, c in sorted(cells):
        row = runs.setdefault(r, [])
        if row and row[-1][1] == c - 1:
            row[-1] = (row[-1][0], c)
        else:
            row.append((c, c))
    done, open_ = [], {}  # open_: (col0, col1) -> row0
    prev = None
    for r in sorted(runs):
        if prev is not None and r != prev + 1:  # empty row in between closes everything
            done += [(r0, prev, *k) for k, r0 in open_.items()]
            open_ = {}
        this = set(runs[r])
        for k in [k for k in open_ if k not in this]:
            done.append((open_.pop(k), prev, *k))
        for k in runs[r]:
            open_.setdefault(k, r)
        prev = r
    done += [(r0, prev, *k) for k, r0 in open_.items()]
    return sorted(done, key=lambda b: (b[0], b[2]))


def collision_rects(cells):
    """Rectangles (iy0, iy1, ix0, ix1) over the (ix, iy) cells: row = iy, column = ix."""
    return merge_boxes({(iy, ix) for ix, iy in cells})


def clearance(cells, x, y):
    """Distance in metres from (x, y) to the nearest cell centre (inf if there are none)."""
    return min((math.hypot((ix + 0.5) * VOXEL_M - x, (iy + 0.5) * VOXEL_M - y) for ix, iy in cells),
               default=math.inf)


def recommended_spawn(cells, radius_m=SPAWN_RADIUS_M, step_m=SPAWN_STEP_M):
    """(x, y, clearance): the grid point within radius_m of the origin farthest from every cell centre.

    Ties go to the point nearest the origin. Returns (0.0, 0.0, inf) when there are no cells.
    """
    if not cells:
        return 0.0, 0.0, math.inf
    centres = [((ix + 0.5) * VOXEL_M, (iy + 0.5) * VOXEL_M) for ix, iy in sorted(cells)]
    n = int(radius_m / step_m + 1e-9)
    grid = sorted(((i * step_m, j * step_m) for i in range(-n, n + 1) for j in range(-n, n + 1)
                   if math.hypot(i * step_m, j * step_m) <= radius_m + 1e-9),
                  key=lambda p: (math.hypot(*p), p))
    best, best_xy = -1.0, (0.0, 0.0)
    for x, y in grid:
        c = math.inf
        for cx, cy in centres:  # stop as soon as this point cannot beat the best so far
            c = min(c, math.hypot(cx - x, cy - y))
            if c <= best:
                break
        else:
            best, best_xy = c, (round(x, 3), round(y, 3))
    return best_xy[0], best_xy[1], best


HEADER = """<?xml version="1.0"?>
<!--
  Generated by {script} from {source}
  Do not edit by hand. Regenerate: python3 {script} {source}cloud_frame.json {source}cloud_registered.pcd {worlds}
  Voxel {voxel:.2f} m, z kept in ({zmin:.2f}, {zmax:.2f}) m, at least {minpts} points per voxel.
  Visual: lab.stl, {voxels} voxels, {triangles} triangles (what the simulated LiDAR sees).
  Collision: {boxes} boxes, from the voxels with z centre in [{band0:.2f}, {band1:.2f}] m, each from the floor to {band1:.2f} m.
-->
<sdf version="1.8">
  <world name="{name}">
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="ignition-gazebo-imu-system" name="ignition::gazebo::systems::Imu"/>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>{g} {g}</size></plane></geometry></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>{g} {g}</size></plane></geometry></visual>
      </link>
    </model>

    <model name="lab_walls">
      <static>true</static>
      <link name="link">
        <visual name="mesh"><geometry><mesh><uri>lab.stl</uri></mesh></geometry></visual>
"""


def world_sdf(rects, voxel_count, triangles, name=WORLD_NAME):
    top = COLLISION_BAND_M[1]
    out = [HEADER.format(script=SCRIPT, source=SOURCE_DIR, worlds=WORLD_DIR, voxel=VOXEL_M, zmin=Z_MIN_M,
                         zmax=Z_MAX_M, minpts=MIN_POINTS, voxels=voxel_count, triangles=triangles,
                         boxes=len(rects), band0=COLLISION_BAND_M[0], band1=top, name=name, g=GROUND_SIZE)]
    for i, (r0, r1, c0, c1) in enumerate(rects):  # row = iy, column = ix
        x, y = (c0 + c1 + 1) / 2 * VOXEL_M, (r0 + r1 + 1) / 2 * VOXEL_M
        sx, sy = (c1 - c0 + 1) * VOXEL_M, (r1 - r0 + 1) * VOXEL_M
        out.append(f'        <collision name="wall_{i:04d}"><pose>{x:.3f} {y:.3f} {top / 2:.3f} 0 0 0</pose>'
                   f'<geometry><box><size>{sx:.3f} {sy:.3f} {top:.3f}</size></box></geometry></collision>\n')
    out.append("      </link>\n    </model>\n  </world>\n</sdf>\n")
    return "".join(out)


def generate(frame_json, pcd, out_dir):
    """Write lab.sdf and lab.stl into out_dir. Returns counts and the band cells."""
    voxels = load_voxels(frame_json, pcd)
    stl, triangles = stl_bytes(voxels)
    cells = band_cells(voxels)
    rects = collision_rects(cells)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    (out / "lab.stl").write_bytes(stl)
    (out / "lab.sdf").write_text(world_sdf(rects, len(voxels), triangles))
    return {"voxels": len(voxels), "triangles": triangles, "boxes": len(rects), "cells": cells}


def main(argv):
    if len(argv) != 4:
        sys.exit(f"usage: {argv[0]} <cloud_frame.json> <cloud.pcd> <out_dir>")
    stats = generate(*argv[1:])
    x, y, c = recommended_spawn(stats["cells"])
    print(f"{stats['voxels']} voxels, {stats['triangles']} triangles, {stats['boxes']} collision boxes -> {argv[3]}")
    print(f"clearance at (0, 0): {clearance(stats['cells'], 0.0, 0.0):.3f} m")
    print(f"recommended spawn: x_m {x:.2f}, y_m {y:.2f}, yaw_rad 0.0 (clearance {c:.3f} m)")


if __name__ == "__main__":
    main(sys.argv)
