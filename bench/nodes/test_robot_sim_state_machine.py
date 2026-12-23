"""L4 (box only, GPU): the whole grasp pipeline on the Gazebo arm (T0.25j). NEVER RUN YET.

Run only by ./bench/robot_sim.sh state-machine, which refuses until the safety exception for Gazebo
is agreed. Starts SAM 3, the grasp client, AnyGrasp and grasp_state_machine on sim time, sends one
grasp request, and passes only if the box's true pose rises with the gripper. BENCH_SM_PATH=candidates
takes the AnyGrasp path. The stand-in does not test grip force or slip.
"""
import os
import sys

try:
    from std_msgs.msg import Empty, String
except ImportError as error:
    print(f"SKIP: {error}")
    sys.exit(3)

if os.environ.get("GAPPLER_SIM_STATE_MACHINE_OK") != "yes":
    print("REFUSED: run through ./bench/robot_sim.sh state-machine")
    sys.exit(1)

from test_robot_sim_grasp import REPO, TOPICS, GraspProbe, config, run
from test_robot_sim_perception import Perception

LOG = REPO / "log/robot_sim_state_machine.log"
RISE_M = 0.05
WALL_S = 420.0


def test_box_is_picked_up(probe):
    states = []
    node = probe.node
    grasp_topics = config("grasp", "grasp_state_machine")["topics"]
    node.create_subscription(String, grasp_topics["pipeline_state"],
                             lambda m: states.append(m.data) if states[-1:] != [m.data] else None, 10)
    request = node.create_publisher(Empty, TOPICS["manipulator_grasp_request"], 10)
    perception = Perception(probe)
    try:
        perception.start_all()
        probe.spin_sim(5.0)
        start_z = probe.box()[2, 3]
        extra = []
        if os.environ.get("BENCH_SM_PATH") == "candidates":
            extra = [f"params_file:={REPO / 'bench/nodes/state_machine_candidates_mode.yaml'}"]
        perception.start(["ros2", "launch", "grasp_state_machine", "grasp_state_machine.launch.py",
                          "use_sim_time:=true", *extra])
        probe.wait_until(lambda: request.get_subscription_count() > 0, 120, "the state machine")
        probe.spin_sim(30.0)  # it adds the safety walls, homes and opens the gripper
        request.publish(Empty())
        probe.wait_until(lambda: probe.box()[2, 3] - start_z >= RISE_M, WALL_S,
                         f"the box to rise {RISE_M} m (states so far: {states})")
        probe.spin_sim(10.0)
        rise = probe.box()[2, 3] - start_z
        assert rise >= RISE_M, f"the box fell back: {rise:.3f} m"
        print(f"PASS the box rose {rise:.3f} m. States: {states}", flush=True)
    finally:
        perception.stop()


if __name__ == "__main__":
    run(GraspProbe, LOG, [test_box_is_picked_up], world="grasp")
