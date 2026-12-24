"""L4 (box only, GPU): the grasp code of this checkout on the Gazebo arm (T0.25j).

Run only by ./bench/robot_sim.sh state-machine, behind its guards (exception in CLAUDE.md, safety).
Starts SAM 3, the grasp client, AnyGrasp and grasp_state_machine on sim time, sends one
grasp request, and passes only if the box's true pose rises with the gripper. With --glasses the word "box" is said
instead, and the glasses program sends the request. --hands-on leaves out the
state machine and keeps the rest running. Options: sim_grasp_options.py. The stand-in does not test grip force or slip.
"""
import math
import os
from pathlib import Path
import select
import shutil
import signal
import subprocess
import sys
import time

try:
    from action_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import PointStamped
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import Empty, String
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

if os.environ.get("GAPPLER_SIM_STATE_MACHINE_OK") != "yes":
    print("REFUSED: run through ./bench/robot_sim.sh state-machine")
    sys.exit(1)

from rclpy.qos import DurabilityPolicy, QoSProfile

from sim_grasp_options import MoveMeter, box_at, params_yaml, parse, result
from test_robot_sim_arm import move_to
from test_robot_sim_grasp import HOME, REPO, TOPICS, GraspProbe, config, run
from test_robot_sim_perception import Perception, box_outlines

LOG = REPO / "log/robot_sim_state_machine.log"
NODE_LOG = REPO / "log/robot_sim_perception_nodes.log"
RISE_M = 0.05
WALL_S = 600.0  # one grasp request, real seconds
OPTIONS = parse(sys.argv[1:])
FOLDER = Path(os.environ.get("SIM_GRASP_FOLDER") or REPO / "log/sim_grasp/latest")
PARAMS = FOLDER / "params.yaml"


def params_argument():
    """The options as one more parameter file for the state machine's launch, none for the committed settings."""
    FOLDER.mkdir(parents=True, exist_ok=True)
    PARAMS.write_text(params_yaml(OPTIONS))
    return [f"params_file:={PARAMS}"] if PARAMS.read_text() else []


def test_box_is_picked_up(probe):
    node = probe.node
    states, meter, asked = [], MoveMeter(), False

    def on_joints(m):
        if asked:
            meter.joints(states[-1] if states else "startup",
                         {n: math.degrees(p) for n, p in zip(m.name, m.position) if n.startswith("joint")})

    grasp_topics = config("grasp", "grasp_state_machine")["topics"]
    node.create_subscription(String, grasp_topics["pipeline_state"],
                             lambda m: states.append(m.data) if states[-1:] != [m.data] else None, 10)
    node.create_subscription(JointState, "/joint_states", on_joints, 50)
    node.create_subscription(GoalStatusArray, "/rm_group_controller/follow_joint_trajectory/_action/status",
                             lambda m, seen=set(): [(seen.add(i), meter.new_move()) for i in
                                                    {bytes(s.goal_info.goal_id.uuid) for s in m.status_list} - seen],
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    request = node.create_publisher(Empty, TOPICS["manipulator_grasp_request"], 10)
    say = node.create_publisher(String, TOPICS["audio_transcription_prompt"], 10)
    centroids = []
    node.create_subscription(PointStamped, TOPICS["object_centroid_2d"], centroids.append, 10)
    outlines = {}
    perception = Perception(probe, glasses=bool(OPTIONS.glasses))
    ended, start_z, rise = "stopped before the grasp request", probe.box()[2, 3], 0.0
    try:
        perception.start_all()
        perception.wait_ready()  # no mask yet: the arm does not look at the box before it has homed
        start_z = probe.box()[2, 3]
        perception.start(["ros2", "launch", "grasp_state_machine", "grasp_state_machine.launch.py",
                          "use_sim_time:=true", *params_argument()])
        ended = "the arm never reached its start pose"
        # it adds the safety walls, homes, then says IDLE for the first time
        probe.wait_until(lambda: request.get_subscription_count() > 0 and "IDLE" in states, 180,
                         "the state machine to finish homing")
        probe.spin_sim(3.0)  # the gripper stand-in and the camera settle
        if OPTIONS.glasses:
            outlines = box_outlines(probe)  # the arm stands still at its start pose
            probe.wait_until(lambda: say.get_subscription_count() > 0, 60, "the glasses client")
            centroids.clear()
            say.publish(String(data="box"))
        else:
            request.publish(Empty())
        asked = True
        ended = f"still busy after {WALL_S:.0f} s"

        def finished():
            if probe.box()[2, 3] - start_z >= RISE_M:
                return "lifted"
            if len(states) > 1 and states[-1] == "IDLE":
                return "gave up"
            log = NODE_LOG.read_text(errors="replace")
            if "Holding the object" in log:
                return "the gripper closed but the box stayed on the table"
            if "Grasp request lapsed" in log:
                return "no target seen"
            if OPTIONS.glasses and "no Target sent" in log:
                return "the glasses program picked nothing"
            return ""

        next_look, found = 0.0, ""

        def done():
            nonlocal next_look, found
            if time.monotonic() >= next_look:
                next_look, found = time.monotonic() + 0.5, finished()
            return found

        probe.wait_until(done, WALL_S, "the grasp to finish")
        ended = found
        probe.spin_sim(10.0 if found == "lifted" else 2.0)
        rise = probe.box()[2, 3] - start_z
        if found == "lifted" and rise < RISE_M:
            ended = "lifted, then dropped"
        assert ended == "lifted", ended
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # a second Ctrl-C must not leave nodes behind
        perception.stop()
        text = result(lifted_m=rise, lifted=ended == "lifted", ended=ended, states=states,
                      node_log=NODE_LOG.read_text(errors="replace"), largest=meter.largest, folder=FOLDER,
                      looked_at=OPTIONS.glasses,
                      # the first one after the word: later the arm has moved and the outlines no longer hold
                      picked=(box_at((centroids[0].point.x, centroids[0].point.y), outlines) or "neither")
                      if outlines and centroids else None)
        FOLDER.mkdir(parents=True, exist_ok=True)
        (FOLDER / "result.txt").write_text(text + "\n")
        print(text, flush=True)


def put_box_back(probe, pose):
    probe.node.get_logger().info("putting the box back on the table")
    probe.detach.publish(Empty())  # let go first, or the box would drag the wrist along
    probe.spin_sim(1.0)
    x, y, z = pose[:3, 3]
    done = subprocess.run(["ign", "service", "-s", "/world/room/set_pose", "--reqtype", "ignition.msgs.Pose",
                           "--reptype", "ignition.msgs.Boolean", "--timeout", "5000", "--req",
                           f'name: "grasp_box", position: {{x: {x}, y: {y}, z: {z}}}, orientation: {{w: 1}}'],
                          capture_output=True, text=True,
                          env=dict(os.environ, IGN_PARTITION=f"gappler_sim_{os.environ['ROS_DOMAIN_ID']}"))
    probe.spin_sim(2.0)
    off = math.dist(probe.box()[:3, 3], pose[:3, 3])
    print("the box is back on the table" if off < 0.01 else
          f"the box is {off * 100:.0f} cm from its place, is something in the way? {done.stdout}{done.stderr}", flush=True)


def hands_on(probe):
    probe.detach = probe.node.create_publisher(Empty, "/sim/gripper/detach", 10)
    perception = Perception(probe, glasses=bool(OPTIONS.glasses))
    try:
        move_to(probe, [math.radians(a) for a in OPTIONS.start] if OPTIONS.start else HOME)
        masks = []
        probe.node.create_subscription(Image, TOPICS["wrist_camera_object_mask"], masks.append, 10)
        perception.start_all()
        perception.wait_ready(*[] if OPTIONS.glasses else [masks])  # with glasses there is no target before the word
        box = probe.box()
        extra = " ".join(params_argument())
        ask = (f"ros2 topic pub --once {TOPICS['audio_transcription_prompt']} std_msgs/msg/String 'data: box'" if OPTIONS.glasses
               else f"ros2 topic pub --once {TOPICS['manipulator_grasp_request']} std_msgs/msg/Empty")
        target = ("The simulated user looks at the " + OPTIONS.glasses + " box. The target mask starts once you say the word."
                  if OPTIONS.glasses else f"The target mask is on {TOPICS['wrist_camera_object_mask']}.")
        print(f"""
READY. The arm is at the start pose. {target}
In a second terminal, in this checkout:
  export GAPPLER_SIM_STATE_MACHINE_OK=yes
  ./bench/robot_sim.sh state-machine in-sim ros2 launch grasp_state_machine grasp_state_machine.launch.py use_sim_time:=true {extra}
Once it has homed, in a third terminal:
  export GAPPLER_SIM_STATE_MACHINE_OK=yes
  ./bench/robot_sim.sh state-machine in-sim {ask}
Here: Enter puts the box back on the table, Ctrl-C stops the simulation.
""", flush=True)
        keyboard = True
        while True:
            probe.wait_until(lambda: True, 1, "")  # also notices a dead simulation
            probe.spin_sim(0.2)
            dead = [str(p.args[1]) for p in perception.processes if p.poll() is not None]
            assert not dead, f"a node died: {dead}, see {NODE_LOG}"
            if keyboard and select.select([sys.stdin], [], [], 0)[0]:
                keyboard = bool(sys.stdin.readline())  # empty means no keyboard is attached
                if keyboard:
                    put_box_back(probe, box)
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        perception.stop()


if __name__ == "__main__":
    launch = ([f"box_distance_m:={OPTIONS.box}"] if OPTIONS.box else []) + (["gui:=true"] if OPTIONS.windows else []) \
        + ([f"glasses:={OPTIONS.glasses}"] if OPTIONS.glasses else [])
    code = 0
    try:
        run(GraspProbe, LOG, [hands_on if OPTIONS.hands_on else test_box_is_picked_up], world="grasp", extra=launch)
    except KeyboardInterrupt:
        print("stopped by Ctrl-C", flush=True)
        code = 130
    except AssertionError as error:
        print(f"FAIL: {error}", flush=True)
        code = 1
    finally:
        FOLDER.mkdir(parents=True, exist_ok=True)
        for log in (LOG, NODE_LOG):
            if log.exists():
                shutil.copy(log, FOLDER / log.name)
    sys.exit(code)
