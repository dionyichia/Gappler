"""L4 (box only, GPU): the hand-over to the grasp pipeline, from simulated glasses (T0.25l). No state machine, no AnyGrasp.

Run by ./bench/robot_sim.sh glasses. A brown and a blue box stand on the table. For each one the simulated user looks at
it and says "box". The real aria_segmentation_client, SAM 3 and grasp_segmentation_client run on the simulated images.
  a  the glasses client sends one Target with a picture of the object, then one grasp request
  b  the wrist camera then follows the box that was looked at, not the other one (true poses)
  c  the stop word clears the target
"""
from collections import Counter
import sys
import time

try:
    import numpy as np
    from geometry_msgs.msg import PointStamped
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import SetParameters
    from segmentation_interfaces.msg import Target
    from std_msgs.msg import Empty, String
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

from sim_grasp_options import box_at
from test_robot_sim_arm import move_to
from test_robot_sim_grasp import HOME, REPO, TOPICS, GraspProbe, config, run
from test_robot_sim_perception import Perception, box_outlines

LOG = REPO / "log/robot_sim_glasses.log"
BOXES = {"brown": "grasp_box", "blue": "second_box"}  # as launched with glasses:=brown
LOOK_WALL_S = 5.0    # the client votes with gaze from 1.5 to 2.5 s before the word
FOLLOW_SIM_S = 6.0
MIN_CENTROIDS = 5
STOP = config("aria", "audio_streaming_pipeline")["stop_keyword"]


def wait_wall(probe, seconds):
    end = time.monotonic() + seconds
    probe.wait_until(lambda: time.monotonic() >= end, seconds + 5, "")


def test_the_wrist_follows_the_box_looked_at(probe):
    node = probe.node
    targets, requests, centroids = [], [], []
    node.create_subscription(Target, TOPICS["grasp_target"], targets.append, 10)
    node.create_subscription(Empty, TOPICS["manipulator_grasp_request"], requests.append, 10)
    node.create_subscription(PointStamped, TOPICS["object_centroid_2d"], centroids.append, 10)
    say = node.create_publisher(String, TOPICS["audio_transcription_prompt"], 10)
    look = node.create_client(SetParameters, "/sim_glasses/set_parameters")
    move_to(probe, HOME)
    perception = Perception(probe, anygrasp=False, glasses=True)
    try:
        perception.start_all()
        perception.wait_ready()
        probe.wait_until(lambda: say.get_subscription_count() > 0, 60, "the glasses client")
        outlines = box_outlines(probe)
        print("boxes in the wrist picture:", {n: np.round(o).astype(int).tolist() for n, o in outlines.items()}, flush=True)
        wrong = []
        for colour, model in BOXES.items():
            value = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=model)
            answer = probe.call(look, SetParameters.Request(parameters=[Parameter(name="look_at", value=value)]), "look_at")
            assert answer.results[0].successful, answer.results[0].reason
            wait_wall(probe, LOOK_WALL_S)
            targets.clear(), requests.clear()
            say.publish(String(data="box"))
            probe.wait_until(lambda: requests, 60, f"a grasp request for the {colour} box (log/robot_sim_perception_nodes.log)")
            probe.spin_sim(2.0)   # the grasp client reads the new target
            sent = [t for t in targets if t.prompt]
            assert len(sent) == 1 and len(requests) == 1, f"{len(sent)} targets, {len(requests)} requests for one word"
            picture = sent[0].reference
            assert picture.width > 0, "the target has no picture of the object"
            pixels = np.frombuffer(bytes(picture.data), np.uint8).reshape(picture.height, picture.width, 3)
            np.savez_compressed(REPO / f"log/robot_sim_glasses_{colour}.npz", reference=pixels)
            print(f"PASS a {colour}: one target {sent[0].prompt!r} with a {picture.width}x{picture.height} picture, "
                  "one grasp request", flush=True)
            centroids.clear()
            probe.spin_sim(FOLLOW_SIM_S)
            on = Counter(box_at((c.point.x, c.point.y), outlines) for c in centroids)
            good = on[model] == len(centroids) >= MIN_CENTROIDS
            print(f"{'PASS' if good else 'FAIL'} b {colour}: wrist centroids per box {dict(on)}, expected only {model}", flush=True)
            if not good:
                wrong.append(colour)
        say.publish(String(data=STOP))
        probe.spin_sim(3.0)
        centroids.clear()
        probe.spin_sim(3.0)
        assert not centroids, f"{len(centroids)} centroids after the stop word"
        print("PASS c the stop word clears the target", flush=True)
        assert not wrong, f"the wrist camera did not follow the box looked at: {wrong}"
    finally:
        perception.stop()


if __name__ == "__main__":
    try:
        run(GraspProbe, LOG, [test_the_wrist_follows_the_box_looked_at], world="grasp", extra=["glasses:=brown"])
    except AssertionError as error:
        print(f"FAIL: {error}", flush=True)
        sys.exit(1)
