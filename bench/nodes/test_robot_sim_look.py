"""L4 (box only): shared/object_position.py on the Gazebo wrist camera (T12.3). Domain 131, simulation only.

The arm goes to the look pose and stays there. The robot never drives. For each case the surface and the object are put in
front of the robot, one picture is taken, and locate() is scored against the true positions.

Marks, written before the first run:
  1  all 54 cases are measured
  2  the front is at most 3 cm off in every case (T12.3 plan)
  3  the height of the top is at most 3 cm off in every case (no requirement of its own yet, so the same number)
The outline comes from the object's colour. score_look_sam3.py repeats the scoring on the saved pictures with SAM 3's outlines.
Not covered: noise and holes of a real depth camera, the real arm's bending, a camera that is mounted slightly turned."""
import math
import os
import subprocess
import sys

try:
    import numpy as np
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_arm import REPO, move_to, run  # exits 3 if the arm build is missing
from test_robot_sim_grasp import matrix
from test_robot_sim_wrist_camera import FRAME, WristProbe, fresh_depth

sys.path[:0] = [str(REPO / "bench"), str(REPO / "shared")]
from object_position import locate  # noqa: E402
from test_object_position import ALLOWED, EDGE, truth  # noqa: E402

LOG = REPO / "log/robot_sim_look.log"
OUT = REPO / "log/look"
LOOK_POSE = [math.radians(v) for v in (0, -60, 70, 0, 110, 90)]  # the look pose of the T12.3 plan
SIZE, TALL = 0.06, 0.10       # the red box and can in worlds/wrist_look.sdf
SURFACE_DEPTH, SURFACE_THICK = 0.45, 0.03  # same file
EDGE_BEFORE_OBJECT = 0.05     # the object stands this far behind the surface's front edge. ASSUMED, near the edge as people leave things
SHELF_OPENING = 0.35          # board to board. ASSUMED, a common shelf
# Lowest and highest surface of the April demo (Sherman, 2026-12-25), and a shelf board between them.
SURFACES = {"table": 0.65, "shelf": 0.80, "counter": 0.90}
OBJECTS = {"box": ("red_box", 0.0), "turned box": ("red_box", math.radians(45)), "can": ("red_can", 0.0)}
CASES = [(surface, gap, left, thing) for surface in SURFACES for gap in (0.35, 0.42)  # the parking picker's nearest and farthest
         for left in (-0.12, 0.0, 0.12) for thing in OBJECTS]
AWAY = (-3.0, 0.0, 1.0)       # behind the robot


class LookProbe(WristProbe):
    def __init__(self):
        super().__init__()
        self.models, self.info = {}, None
        self.node.create_subscription(CameraInfo, "/camera/camera/color/camera_info", lambda m: setattr(self, "info", m),
                                      qos_profile_sensor_data)

    def _on_truth(self, msg):
        super()._on_truth(msg)
        for t in msg.transforms:
            self.models[t.child_frame_id] = t.transform

    def put(self, name, x, y, z, yaw=0.0):
        """Move one model and wait until the simulator reports it there."""
        request = (f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
                   f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')
        for _ in range(3):  # one reply in about 260 was lost on 2026-12-25. Asking twice for the same place does no harm
            done = subprocess.run(["ign", "service", "-s", "/world/room/set_pose", "--reqtype", "ignition.msgs.Pose", "--reptype",
                                   "ignition.msgs.Boolean", "--timeout", "5000", "--req", request], capture_output=True, text=True,
                                  env=dict(os.environ, IGN_PARTITION=f"gappler_sim_{os.environ['ROS_DOMAIN_ID']}"))
            if "data: true" in done.stdout:
                break
        else:
            raise AssertionError(f"set_pose {name}: {done.stdout} {done.stderr}")

        def there():
            t = self.models.get(name)
            # The turn too: on 2026-12-25 two pictures were taken before the box had turned, and showed errors that were not there.
            return (t and math.dist((t.translation.x, t.translation.y, t.translation.z), (x, y, z)) < 0.001
                    and abs(abs(t.rotation.z * math.sin(yaw / 2) + t.rotation.w * math.cos(yaw / 2)) - 1) < 1e-5)
        self.wait_until(there, 30, f"{name} to be moved")


def colour_picture(probe):
    msg = probe.colour[-1]
    return np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)


def red_outline(image):
    r, g, b = (image[..., i].astype(int) for i in range(3))
    return (r > 40) & (r > 3 * g) & (r > 3 * b)


def score(seen, real):
    """(front error, top error) in metres. Infinite when nothing was measured."""
    if seen is None:
        return math.inf, math.inf
    return math.dist((seen.ahead, seen.left), real[:2]), abs(seen.top - real[2])


def verdict(rows, what):
    front, top = (np.array([row[i] for row in rows]) for i in (1, 2))
    measured = np.isfinite(front)
    for name, f, t in rows:
        print(f"  {name:34} front {f * 100:5.2f} cm   top {t * 100:5.2f} cm")
    print(f"{what}: measured {measured.sum()} of {len(rows)}, front worst {front.max() * 100:.2f} median {np.median(front) * 100:.2f} cm, "
          f"top worst {top.max() * 100:.2f} cm", flush=True)
    assert measured.all(), "mark 1: some cases were not measured"
    assert front.max() <= ALLOWED, "mark 2: the front is too far off"
    assert top.max() <= ALLOWED, "mark 3: the top is too far off"
    print(f"PASS {what}", flush=True)


def test_object_position(probe):
    move_to(probe, LOOK_POSE)
    probe.wait_until(lambda: probe.info is not None and probe.colour and "red_can" in probe.models, 60, "the wrist camera and the models")
    OUT.mkdir(parents=True, exist_ok=True)
    arm_x = probe.tf.lookup_transform("robot_base_link", "base_link", Time()).transform.translation.x
    rows = []
    for number, (surface, gap, left, thing) in enumerate(CASES):
        height, (model, turn) = SURFACES[surface], OBJECTS[thing]
        x = arm_x + EDGE + gap + SIZE / 2
        middle = x - SIZE / 2 - EDGE_BEFORE_OBJECT + SURFACE_DEPTH / 2
        probe.put("surface", middle, 0.0, height - SURFACE_THICK / 2)
        shelf = surface == "shelf"
        probe.put("shelf_upper", *((middle, 0.0, height + SHELF_OPENING + SURFACE_THICK / 2) if shelf else AWAY))
        probe.put("shelf_back", *((middle + SURFACE_DEPTH / 2, 0.0, height + SHELF_OPENING / 2) if shelf else AWAY))
        for other in ("red_box", "red_can"):
            probe.put(other, *((x, left, height + TALL / 2, turn) if other == model else AWAY))
        depth = fresh_depth(probe) * 0.001
        image = colour_picture(probe)
        camera = matrix(probe.tf.lookup_transform("robot_base_link", FRAME, Time()).transform)
        # The true object seen from the true robot, which may have settled a little off the origin or tilted.
        thing_there = np.linalg.inv(matrix(probe.truth)) @ matrix(probe.models[model])
        px, py, pz = thing_there[:3, 3]
        yaw = math.atan2(thing_there[1, 0], thing_there[0, 0])
        real = (*truth(px - arm_x - EDGE - SIZE / 2, py, yaw, model == "red_can"), pz + TALL / 2)
        name = f"{surface}, gap {gap * 100:.0f}, left {left * 100:+.0f}, {thing}"
        np.savez_compressed(OUT / f"{number:02}.npz", name=name, thing=thing, image=image, depth=depth.astype(np.float32),
                            k=np.array(probe.info.k), camera=camera, arm_x=arm_x, real=real)
        if number % 6 == 0:
            (OUT / f"{number:02}.ppm").write_bytes(b"P6 640 480 255\n" + image.tobytes())
        rows.append((name, *score(locate(red_outline(image), depth, probe.info.k, camera, arm_x), real)))
    verdict(rows, "test_object_position, outline by colour")


if __name__ == "__main__":
    run(LookProbe, LOG, [test_object_position], world="wrist_look")
