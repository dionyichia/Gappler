#!/usr/bin/env bash
# T12.1: which grasps the RM65 can make, by MoveIt's collision check on a model. No arm, real or simulated, is started.
#   ./bench/reach_sweep.sh [quick]     needs ./build.sh to have passed. Result: log/reach_sweep/<time>.csv
# BENCH_OVERLAY picks another built workspace. Exit: 0 done, 1 failed or refused, 3 SKIPPED.
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OVERLAY="${BENCH_OVERLAY:-$REPO/install}"
[ -f /opt/ros/humble/setup.bash ] || { echo "SKIP: no ROS 2 Humble here"; exit 3; }
[ -f "$OVERLAY/setup.bash" ] || { echo "SKIP: no $OVERLAY -- run ./build.sh first"; exit 3; }
export ROS_DOMAIN_ID="${BENCH_DOMAIN:-151}" ROS_LOCALHOST_ONLY=1
set +u; source /opt/ros/humble/setup.bash; source "$OVERLAY/setup.bash"; set -u
busy="$(timeout 15 ros2 topic list --no-daemon 2>/dev/null | grep -vE '^/(parameter_events|rosout)$' || true)"
[ -z "$busy" ] || { echo "REFUSED: ROS channel $ROS_DOMAIN_ID is not empty"; exit 1; }
cd "$REPO"; mkdir -p log/reach_sweep
OUT="log/reach_sweep/$(date +%F_%H%M%S)${1:+_$1}"
setsid ros2 launch bench/nodes/reach_sweep.launch.py >"$OUT.moveit.log" 2>&1 &
PG=$!
trap 'kill -INT -"$PG" 2>/dev/null; sleep 3; kill -KILL -"$PG" 2>/dev/null' EXIT
for _ in $(seq 60); do
  grep -q "You can start planning now" "$OUT.moveit.log" && break
  kill -0 "$PG" 2>/dev/null || { echo "FAIL: MoveIt stopped:"; tail -15 "$OUT.moveit.log"; exit 1; }
  sleep 1
done
python3 bench/nodes/run_reach_sweep.py "$OUT.csv" "$@"
