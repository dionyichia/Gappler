#!/usr/bin/env bash
# L4 -- the simulated robot (T0.25a): drive, SLAM (wheel and fastlivo odometry), Nav2, fastlivo-mode and camera smoke tests, one after another.
# Gazebo Fortress runs the nav/robot_sim package. Simulation only: nothing here reaches a real robot.
#
#   ./bench/robot_sim.sh              all nine runs: drive, slam, slam:fastlivo, nav2, fastlivo, camera, arm, wrist_camera, park_reach
#   ./bench/robot_sim.sh nav2 [world] only the Nav2 test (worlds: room, pillars, doorway, hdb5)
#   ./bench/robot_sim.sh park_reach [all | scene:rule ...]  only the park-and-reach test (T12.5). all: 16 runs, about 20 minutes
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
# A running simulation belongs to someone. Do not start a second one beside it.
running="$(pgrep -af 'ign gazebo|ruby.*ign|robot_sim.launch' | grep -v pgrep || true)"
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
if [ "${1:-}" = park_reach ]; then
  shift
  timeout --signal=INT --kill-after=30 3600 python3 bench/nodes/test_robot_sim_park_reach.py "$@"
  exit $?
fi
if [ "${1:-}" = real-mapper ]; then
  [ $# = 1 ] || { echo "usage: $0 real-mapper"; exit 2; }
  timeout --signal=INT --kill-after=30 1200 python3 bench/nodes/test_robot_sim_real_mapper.py
  exit $?
fi
[ $# = 0 ] || { echo "usage: $0 [nav2 [world ...] | park_reach [all | scene:rule ...] | real-mapper]"; exit 2; }

failed=0; skipped=0
for t in drive slam slam:fastlivo nav2 fastlivo camera arm wrist_camera park_reach; do  # name:mode runs the test with --odom-source mode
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
[ $failed = 0 ] || exit 1
[ $skipped = 0 ] || exit 3
exit 0
