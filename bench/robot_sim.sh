#!/usr/bin/env bash
# L4 -- the simulated robot (T0.25a): drive, SLAM (wheel and fastlivo odometry), Nav2, fastlivo-mode and camera smoke tests, one after another.
# Gazebo Fortress runs the nav/robot_sim package. Simulation only: nothing here reaches a real robot.
#
#   ./bench/robot_sim.sh              all eleven runs: drive, slam, slam:fastlivo, self_filter, self_filter:fastlivo, nav2, fastlivo, camera, arm, wrist_camera, grasp
#   ./bench/robot_sim.sh grasp        only the grasp world: box on the table, MoveIt, gripper stand-in, dummy mask (T0.25j)
#   ./bench/robot_sim.sh perception   real SAM 3 and AnyGrasp on the sim wrist images. Needs ./build.sh, .venv,
#                                     grasp/anygrasp_venv/.venv and the weights. Uses the GPU.
#   ./bench/robot_sim.sh glasses      the hand-over: simulated glasses look at one of two boxes, SAM 3 and the real glasses and
#                                     grasp clients must pick that one (T0.25l). As perception, but AnyGrasp is not needed.
#   ./bench/robot_sim.sh state-machine  the whole grasp pipeline on the Gazebo arm (exception in CLAUDE.md, safety).
#                                     Refused unless GAPPLER_SIM_STATE_MACHINE_OK=yes, so nobody starts it by accident.
#                                     Options: state-machine --help. Guide: docs/SIMULATOR_GUIDE.md
#   ./bench/robot_sim.sh state-machine in-sim COMMAND   runs COMMAND on the ROS channel of a simulation that is already running
#   ./bench/robot_sim.sh nav2 [world] only the Nav2 test (worlds: room, pillars, doorway, hdb5)
#   ./bench/robot_sim.sh real-mapper  manual, never in the default run: the real FAST-LIVO2 against the sim's true pose.
#                                     Prints the container command; you start the mapper container by hand (it needs sudo).
#
# Needs ROS 2 Humble, Gazebo Fortress (`ign`) and the nav overlay (./build.sh nav).
# Isolation: private ROS channel 131 + localhost only. Each test launches and stops its own
# simulation, so any Gazebo or launch already running on this machine makes this refuse.
# Exit: 0 all passed, 1 a test failed or refused, 3 SKIPPED (a test skipped and none failed) -- never a pass.
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DOMAIN=131

# Refused before anything else is looked at or started, unless asked for on purpose.
if [ "${1:-}" = state-machine ] && [ "${GAPPLER_SIM_STATE_MACHINE_OK:-}" != yes ]; then
  echo "REFUSED: grasp_state_machine in Gazebo starts only when asked for on purpose (CLAUDE.md, safety)."
  exit 1
fi
if [ "${1:-}" = state-machine ] && [ "${2:-}" != in-sim ]; then  # a wrong option stops here, --help too
  options="$(python3 "$REPO/bench/nodes/sim_grasp_options.py" "${@:2}")" || exit $?
  case $options in [0-9]*) read -r runs hands_on <<<"$options" ;; *) echo "$options"; exit 0 ;; esac
  case " $* " in *" --windows "*) [ -n "${DISPLAY:-}" ] || { echo "REFUSED: --windows needs a desktop, DISPLAY is empty"; exit 1; } ;; esac
fi

[ -f /opt/ros/humble/setup.bash ] || { echo "SKIP: no ROS 2 Humble here"; exit 3; }
command -v ign >/dev/null 2>&1 || { echo "SKIP: ign (Gazebo Fortress) is not on PATH"; exit 3; }
[ -f "$REPO/install_nav/setup.bash" ] || { echo "SKIP: no $REPO/install_nav -- run ./build.sh nav first"; exit 3; }
export ROS_DOMAIN_ID="$DOMAIN" ROS_LOCALHOST_ONLY=1 PYTHONUNBUFFERED=1
export PYTHONPATH="$REPO/shared${PYTHONPATH:+:$PYTHONPATH}"
set +u; source /opt/ros/humble/setup.bash; source "$REPO/install_nav/setup.bash"
[ -f "$REPO/install/setup.bash" ] && source "$REPO/install/setup.bash"  # arm build, only the arm tests need it
set -u
cd "$REPO"; mkdir -p log

# ---- guards: every one must hold before anything is started ------------------
refuse() { echo "REFUSED: $*"; exit 1; }
[ "${BENCH_DOMAIN:-$DOMAIN}" = "$DOMAIN" ] || refuse "the robot simulation uses domain $DOMAIN only"
real_arm_guard() {
    # the same network guard as state_machine_sim.sh: the real arm must not answer
    # preflight exits non-zero whenever any check fails (an unplugged cable too), so read its JSON only
    { python3 bench/preflight.py -g net --json 2>/dev/null || true; } | python3 -c '
import json, sys
cs = {c["name"]: c["status"] for c in json.load(sys.stdin)}
sys.exit(0 if all(cs.get(k) not in (None, "PASS") for k in ("arm-ping", "arm-port")) else 1)' \
      || refuse "the real arm answers on the network, or preflight could not check it"
    pgrep -af rm_driver | grep -v pgrep >/dev/null && refuse "an rm_driver process is running"
}
# A running simulation belongs to someone. Do not start a second one beside it.
running="$(pgrep -af 'ign gazebo|ruby.*ign|robot_sim.launch' | grep -v pgrep || true)"
if [ "${1:-}" = state-machine ] && [ "${2:-}" = in-sim ]; then
  shift 2
  [ $# -gt 0 ] || { echo "usage: $0 state-machine in-sim COMMAND ..."; exit 2; }
  real_arm_guard
  [ -n "$running" ] || refuse "no simulation is running. Start one first: $0 state-machine --hands-on"
  export PYTHONPATH="$PYTHONPATH:$REPO"  # as below, for memory_graph
  export IGN_PARTITION="gappler_sim_$DOMAIN"
  exec "$@"
fi
[ -z "$running" ] || refuse "a simulation is already running: $(echo "$running" | head -c 200)"
busy="$(timeout 15 ros2 topic list --no-daemon --include-hidden-topics 2>/dev/null \
        | grep -vE '^/(parameter_events|rosout)$' || true)"
[ -z "$busy" ] || refuse "ROS channel $DOMAIN is not empty: $(echo $busy | head -c 200)"
echo "guards ok: channel $DOMAIN empty, no simulation running, localhost only"

if [ "${1:-}" = nav2 ]; then
  shift
  timeout --signal=INT --kill-after=30 900 python3 bench/nodes/test_robot_sim_nav2.py "$@"
  exit $?
fi
if [ "${1:-}" = real-mapper ]; then
  [ $# = 1 ] || { echo "usage: $0 real-mapper"; exit 2; }
  timeout --signal=INT --kill-after=30 1200 python3 bench/nodes/test_robot_sim_real_mapper.py
  exit $?
fi
if [ "${1:-}" = grasp ]; then
  timeout --signal=INT --kill-after=30 900 python3 bench/nodes/test_robot_sim_grasp.py
  exit $?
fi
if [ "${1:-}" = perception ] || [ "${1:-}" = state-machine ] || [ "${1:-}" = glasses ]; then
  needs=(.venv/bin/python assets/models/sam3/sam3.pt install/setup.bash)
  [ "$1" = glasses ] || needs+=(grasp/anygrasp_venv/.venv/bin/python grasp/anygrasp_node/log/checkpoint_detection.tar)
  for need in "${needs[@]}"; do
    [ -e "$REPO/$need" ] || { echo "SKIP: no $need"; exit 3; }
  done
  export PYTHONPATH="$PYTHONPATH:$REPO"  # memory_graph, for the grasp segmentation client's CLIP
  if [ "$1" = state-machine ]; then
    real_arm_guard
    failed=0; stamp="$(date +%F_%H%M%S)"
    for run in $(seq "$runs"); do
      export SIM_GRASP_FOLDER="$REPO/log/sim_grasp/$stamp/run$run"
      [ "$hands_on" = yes ] || echo "######## run $run of $runs ########"
      # no `timeout` here: it would keep Ctrl-C from the test. Every wait in the test has its own limit.
      python3 bench/nodes/test_robot_sim_state_machine.py "${@:2}"; rc=$?
      case $rc in 0) ;; 1) failed=$((failed + 1)) ;; *) exit $rc ;; esac
    done
    [ "$hands_on" = yes ] && exit $failed
    echo "SUMMARY: lifted $((runs - failed)) of $runs. Logs: log/sim_grasp/$stamp"
    [ $failed = 0 ]
  else
    timeout --signal=INT --kill-after=30 900 python3 "bench/nodes/test_robot_sim_$1.py"  # perception or glasses
  fi
  exit $?
fi
[ $# = 0 ] || { echo "usage: $0 [nav2 [world ...] | real-mapper | grasp | perception | glasses | state-machine]"; exit 2; }

failed=0; skipped=0
starts_log=log/robot_sim_failed_starts.log   # bench/nodes/sim_start.py adds a line for every start it had to retry
before=$(cat "$starts_log" 2>/dev/null | wc -l)
for t in drive slam slam:fastlivo self_filter self_filter:fastlivo nav2 fastlivo camera arm wrist_camera grasp; do  # name:mode runs the test with --odom-source mode
  name=${t%%:*}; args=()
  case $t in *:*) args=(--odom-source "${t#*:}") ;; esac
  echo "######## robot_sim: $t ########"
  timeout --signal=INT --kill-after=30 900 python3 "bench/nodes/test_robot_sim_$name.py" ${args[@]+"${args[@]}"}; rc=$?
  case $rc in
    0) echo "robot_sim $t: PASS" ;;
    3) echo "robot_sim $t: SKIPPED"; skipped=1 ;;
    *) echo "robot_sim $t: FAIL (exit $rc)"; failed=1 ;;
  esac
done
echo "robot_sim: failed starts in this run: $(( $(cat "$starts_log" 2>/dev/null | wc -l) - before ))"
[ $failed = 0 ] || exit 1
[ $skipped = 0 ] || exit 3
exit 0
