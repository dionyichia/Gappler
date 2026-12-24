"""L4 (box only, GPU): real SAM 3 and AnyGrasp 3 on the Gazebo wrist images (T0.25j).

Run by ./bench/robot_sim.sh perception. Simulation only, no state machine: this test publishes
/pipeline_state the way it does, as test_anygrasp_replay.py. Scored against the box's true pose.
  e  SAM 3 finds the box with the prompt "box", at the grasp client's own min_score
  f  AnyGrasp publishes grasps on it
"""
import os
from pathlib import Path
import subprocess
import sys
import time

try:
    import numpy as np
    from grasp_interfaces.msg import GraspCandidateArray
    from moveit_msgs.msg import CollisionObject
    from segmentation_interfaces.srv import Segment
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from test_robot_sim_grasp import FRAME, HOME, REPO, SIZE, TOPICS, GraspProbe, config, matrix, run
from test_robot_sim_arm import move_to
from test_robot_sim_drive import stop_process

LOG = REPO / "log/robot_sim_perception.log"
CLIENT = config("grasp", "grasp_segmentation_client")
LOAD_WALL_S = 240.0   # both models loading
EXECUTING_SIM_S = 30.0
NEAR_M = 0.05         # a grasp point this close to the true box counts as on it
SIM_TIME = ["--ros-args", "-p", "use_sim_time:=true"]


def box_outlines(probe):
    """name -> pixel rectangle in the wrist picture, for each box on the table. The arm must stand still."""
    probe.wait_until(lambda: probe.info is not None and "second_box" in probe.models, 30, "camera_info and both boxes")
    return {name: box_outline(probe, matrix(probe.models[name])) for name in ("grasp_box", "second_box")}


def box_outline(probe, box=None):
    """The pixel rectangle around the true box's 8 corners."""
    to_camera = np.linalg.inv(probe.world_from(FRAME)) @ (probe.box() if box is None else box)
    k = probe.info.k
    pixels = []
    for corner in np.array(np.meshgrid(*[[-1, 1]] * 3)).T.reshape(-1, 3) * SIZE / 2:
        x, y, z, _ = to_camera @ [*corner, 1.0]
        pixels.append((k[0] * x / z + k[2], k[4] * y / z + k[5]))
    pixels = np.array(pixels)
    return pixels.min(axis=0), pixels.max(axis=0)


def mask_array(msg):
    return np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width) > 0


def gpu_mib():
    out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                         capture_output=True, text=True).stdout.split()
    return int(out[0]) if out else 0


def cpu_temp_c():
    temps = []
    for zone in Path("/sys/class/thermal").glob("thermal_zone*"):
        try:
            if (zone / "type").read_text().strip() == "x86_pkg_temp":
                temps.append(int((zone / "temp").read_text()) / 1000)
        except OSError:
            pass
    return max(temps, default=float("nan"))


class Perception:
    def __init__(self, probe, anygrasp=True, glasses=False):
        self.anygrasp, self.glasses = anygrasp, glasses
        self.processes, self.peak_gpu, self.peak_cpu, self.probe = [], 0, 0.0, probe
        self.log = (REPO / "log/robot_sim_perception_nodes.log").open("w")

    def start(self, command, **kwargs):
        process = subprocess.Popen([str(c) for c in command], stdout=self.log, stderr=subprocess.STDOUT,
                                   start_new_session=True, **kwargs)
        self.processes.append(process)
        return process

    def sample(self):
        self.peak_gpu = max(self.peak_gpu, gpu_mib())
        self.peak_cpu = max(self.peak_cpu, cpu_temp_c())

    def start_all(self):
        python = REPO / ".venv/bin/python"
        sam_path = f"{REPO / 'aria/aria_app'}{os.pathsep}{os.environ.get('PYTHONPATH', '')}"
        self.start([python, REPO / "shared_services/segmentation/segmentation_service.py", *SIM_TIME],
                   env=dict(os.environ, PYTHONPATH=sam_path))
        self.start([python, REPO / "grasp/grasp_segmentation_client/grasp_segmentation_client.py", *SIM_TIME])
        if self.glasses:
            self.start([python, REPO / "aria/aria_app/services/aria_segmentation_client/aria_segmentation_client.py", *SIM_TIME],
                       env=dict(os.environ, PYTHONPATH=sam_path))
        if not self.anygrasp:
            return
        self.start([REPO / "grasp/anygrasp_venv/.venv/bin/python", "anygrasp_detection_node.py",
                    "--checkpoint_path", "log/checkpoint_detection.tar", *SIM_TIME],
                   cwd=REPO / "grasp/anygrasp_node")

    def wait_ready(self, masks=(True,)):
        """Until both models are loaded and, given a list that collects masks, the first mask is in it."""
        node = self.probe.node
        segment = node.create_client(Segment, config()["services"]["segmentation_segment"])
        candidates = config("grasp", "anygrasp_detection_node")["topics"]["grasp_candidates"]
        end = time.monotonic() + LOAD_WALL_S
        while not (segment.service_is_ready() and (node.count_publishers(candidates) or not self.anygrasp) and masks):
            assert time.monotonic() < end, "models not ready, or no mask yet: log/robot_sim_perception_nodes.log"
            dead = [str(p.args[1]) for p in self.processes if p.poll() is not None]
            assert not dead, f"a node died: {dead}, see log/robot_sim_perception_nodes.log"
            self.probe.spin_sim(0.5)
            self.sample()

    def stop(self):
        for process in reversed(self.processes):
            stop_process(process)
        self.log.close()


def test_sam_and_anygrasp(probe):
    move_to(probe, HOME)
    probe.spin_sim(3.0)
    masks, sets, targets = [], [], []
    node = probe.node
    node.create_subscription(Image, TOPICS["wrist_camera_object_mask"], masks.append, 10)
    topics = config("grasp", "anygrasp_detection_node")["topics"]
    node.create_subscription(GraspCandidateArray, topics["grasp_candidates"], sets.append, 10)
    node.create_subscription(CollisionObject, topics["grasp_target_object"], targets.append, 10)
    state = node.create_publisher(String, topics["pipeline_state"], 10)
    segment = node.create_client(Segment, config()["services"]["segmentation_segment"])
    probe.wait_until(lambda: probe.info is not None, 30, "camera_info")

    perception = Perception(probe)
    perception.sample()
    print(f"GPU before the models (Gazebo running): {perception.peak_gpu} MiB", flush=True)
    try:
        perception.start_all()
        perception.wait_ready(masks)

        # ---- e: SAM 3, asked directly so the score is visible ----
        rgb, depth = probe.fresh("colour"), probe.fresh("depth")
        request = Segment.Request(image=rgb, depth=depth, camera_info=probe.info, prompt="box",
                                  min_score=CLIENT["min_score"], max_detections=CLIENT["max_detections"])
        response = probe.call(segment, request, "segment")
        low, high = box_outline(probe)
        found = []
        for d in response.detections:
            mask = mask_array(d.mask)
            v, u = np.nonzero(mask)
            inside = float(np.mean((u >= low[0] - 3) & (u <= high[0] + 3) & (v >= low[1] - 3) & (v <= high[1] + 3)))
            found.append((float(d.score), int(mask.sum()), inside))
        print("SAM 3 detections (score, mask pixels, share inside the true box outline):",
              [(round(s, 3), n, round(i, 2)) for s, n, i in found],
              f"box outline {np.round(low).tolist()} to {np.round(high).tolist()}", flush=True)
        np.savez_compressed(REPO / "log/robot_sim_perception_frame.npz",
                            rgb=np.frombuffer(bytes(rgb.data), np.uint8).reshape(rgb.height, rgb.width, 3),
                            masks=np.array([mask_array(d.mask) for d in response.detections]))
        assert found and max(found)[2] >= 0.9, "SAM 3 did not find the box at the client's min_score"
        print(f"PASS e SAM 3 finds the box: score {max(found)[0]:.3f} (min_score {CLIENT['min_score']}), "
              f"{max(found)[2]:.0%} of the mask inside the true outline", flush=True)

        # ---- f: AnyGrasp ----
        sets.clear()
        targets.clear()
        start = probe.sim_time
        while probe.sim_time - start < EXECUTING_SIM_S:
            state.publish(String(data="EXECUTING"))
            probe.spin_sim(0.5)
            perception.sample()
        state.publish(String(data="IDLE"))
        probe.spin_sim(2.0)

        camera, box = probe.world_from(FRAME), probe.box()

        def off_box(pose):
            """Distance from a grasp point (camera frame) to the true box's surface or inside, metres."""
            world = camera @ [pose.position.x, pose.position.y, pose.position.z, 1.0]
            local = np.linalg.inv(box) @ world
            return float(np.linalg.norm(np.maximum(np.abs(local[:3]) - SIZE / 2, 0))), \
                float(np.linalg.norm(world[:3] - box[:3, 3]))

        # every candidate and the true box, both in the camera frame, to check offline where the palm would go
        np.savez_compressed(REPO / "log/robot_sim_perception_grasps.npz", box=np.linalg.inv(camera) @ box, grasps=np.array(
            [[i, g.pose.position.x, g.pose.position.y, g.pose.position.z, g.pose.orientation.x, g.pose.orientation.y,
              g.pose.orientation.z, g.pose.orientation.w, g.width, g.score] for i, m in enumerate(sets) for g in m.grasps]))

        counts = [len(m.grasps) for m in sets]
        everything = [off_box(g.pose) + (g.score,) for m in sets for g in m.grasps]
        firsts = [off_box(m.grasps[0].pose) + (m.grasps[0].score,) for m in sets if m.grasps]
        if targets:
            t = targets[-1]
            base = probe.world_from("base_link")
            centre = base @ [t.pose.position.x, t.pose.position.y, t.pose.position.z, 1.0]
            print(f"target box: centre {np.round(centre[:3], 3).tolist()} size "
                  f"{np.round(t.primitives[0].dimensions, 3).tolist()} m (padded). true centre "
                  f"{np.round(box[:3, 3], 3).tolist()} size {SIZE.tolist()}", flush=True)
        print(f"GPU peak with Gazebo, SAM 3, CLIP and AnyGrasp: {perception.peak_gpu} MiB (all processes on the "
              f"card). CPU package peak {perception.peak_cpu:.0f} C", flush=True)
        assert sets, "no grasp candidates in EXECUTING: log/robot_sim_perception_nodes.log"
        on_box = sum(e[0] <= NEAR_M for e in everything)
        print(f"AnyGrasp: {len(sets)} candidate sets in {EXECUTING_SIM_S:.0f} sim s, grasps per set "
              f"{min(counts)} to {max(counts)}, scores {min(e[2] for e in everything):.3f} to "
              f"{max(e[2] for e in everything):.3f}, {on_box}/{len(everything)} within {NEAR_M} m of the box. "
              f"Top grasp: {np.median([f[0] for f in firsts]):.3f} m from the box, "
              f"{np.median([f[1] for f in firsts]):.3f} m from its centre (medians), score "
              f"{np.median([f[2] for f in firsts]):.3f}", flush=True)
        assert max(f[0] for f in firsts) <= NEAR_M, "a top grasp is not on the box"
        print("PASS f AnyGrasp grasps the box", flush=True)
    finally:
        perception.stop()


if __name__ == "__main__":
    run(GraspProbe, LOG, [test_sam_and_anygrasp], world="grasp")
