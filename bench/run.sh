#!/usr/bin/env bash
# The whole bench, one level at a time. Each level only runs if this machine can
# run it, and a level that cannot run is reported as SKIPPED, never as a pass.
#
#   L0  Static checks    code parses, imports and launch names resolve   any machine
#       + memory graph unit tests (stdlib only)
#   L1  Contracts        no topic, frame or param name moved             any machine
#   L2  Lab box check    preflight: can this machine run L3-L4?          any machine
#   L3  Build            colcon build, arm and nav workspaces            needs ROS 2 Humble
#   L4  Simulation       simulated arm, mock Nav2, e-stop, AnyGrasp env + replay, simulated robot  needs ROS + L3
#   L5  Robot check      preflight --hardware: is the robot there?      the lab box
#   L6  Hardware         the real arm test. Never run by this script     a person at the robot
#
#   ./bench/run.sh              every level this machine can run
#   ./bench/run.sh quick        L0-L2 only (skips the ~30 min build on the lab box)
#   ./bench/run.sh preflight    L2 only
#   ./bench/run.sh robot        L5 only (run this at the robot before an L6 test)
#   ./bench/run.sh report       contract inventory + orphan analysis
#   ./bench/run.sh --no-skips   also fail if any of L0-L4 is SKIPPED (the CI full job)
#
# Exit 0 when every level that ran passed. Skipped levels do not fail the run,
# unless --no-skips is given. L5-L6 may always skip.
# L5 and L6 are not needed to merge: an unplugged arm makes L5 SKIPPED, not FAIL.
# Nothing here commands the arm -- see bench/preflight.py SAFETY.
set -uo pipefail
cd "$(dirname "$0")/.."

no_skips=0
[ "${1:-}" = --no-skips ] && { no_skips=1; shift; }
mode="${1:-all}"
case "$mode" in
  report)    exec python3 bench/contracts.py report ;;
  preflight) exec python3 bench/preflight.py ;;
  robot)     exec python3 bench/preflight.py --hardware ;;
  all|quick) ;;
  *) echo "usage: $0 [--no-skips] [quick|preflight|robot|report]"; exit 2 ;;
esac

# In GitHub Actions, fold each level's output so the log reads as a list of levels.
gh=${GITHUB_ACTIONS:-}
open()  { if [ -n "$gh" ]; then echo "::group::$1"; else printf '\n######## %s ########\n' "$1"; fi; }
close() { [ -n "$gh" ] && echo "::endgroup::"; return 0; }

rows=()      # "level|name|status|note" for the summary
failed=0
row() {
  rows+=("$1|$2|$3|$4"); [ "$3" = FAIL ] && failed=1
  # --no-skips: a skipped L0-L4 means that level was not tested, so the run fails.
  case "$no_skips$3$1" in 1SKIPPEDL[0-4]) failed=1 ;; esac
  return 0
}

# Run one script, map its exit code: 0 PASS, 3 SKIPPED, anything else FAIL.
# The level's own output goes to stderr so that $(step ...) captures only the status word.
step() {
  local label="$1"; shift
  { open "$label"; "$@"; } >&2; local rc=$?; close >&2
  case $rc in 0) echo PASS ;; 3) echo SKIPPED ;; *) echo FAIL ;; esac
}

s=$(step "L0  Static checks" python3 bench/static.py)
row L0 "Static checks" "$s" ""

# The memory graph's stdlib-only tests (T6.3a), which run anywhere.
s=$(step "L0  Unit tests: memory graph" python3 -m unittest memory_graph.tests.test_anchor_object_graph)
row L0 "Unit tests: memory graph" "$s" ""
# All of its tests, with the real image-feature model (T6.3f). Needs .venv and the weights.
s=$(step "L0  Unit tests: memory graph stages" ./bench/memory_graph_tests.sh)
row L0 "Memory graph stages" "$s" "$([ "$s" = SKIPPED ] && echo "needs .venv, the open_clip weights and the test photos")"
# The segmentation service's maths (T2.1). Needs numpy, so it runs with .venv. The node tests
# (test_segmentation_service.py) need ROS, so they are not part of L0.
s=$(step "L0  Unit tests: segmentation logic" bash -c '[ -x .venv/bin/python ] || { echo "SKIP: no .venv -- run uv sync"; exit 3; }
  .venv/bin/python -m unittest discover -s shared_services/segmentation -p "test_segmentation_logic.py"')
row L0 "Segmentation logic" "$s" "$([ "$s" = SKIPPED ] && echo "needs .venv")"

s=$(step "L0  Geometry wiring" python3 bench/test_geometry.py --wiring)
row L0 "Geometry wiring" "$s" ""
s=$(step "L0  Driving pose screen" python3 bench/test_screen_driving_pose.py)
row L0 "Driving pose screen" "$s" ""
s=$(step "L0  Camera navigation geometry" python3 bench/test_camera_navigation.py)
row L0 "Camera navigation geometry" "$s" ""
s=$(step "L0  Parking pose picker" python3 bench/test_parking_pose.py)
row L0 "Parking pose picker" "$s" "config values additionally need PyYAML"
s=$(step "L0  Park-and-reach rooms" python3 bench/test_park_reach_scene.py)
row L0 "Park-and-reach rooms" "$s" "the pose picks additionally need PyYAML"
s=$(step "L0  Parking time ranking" python3 bench/test_parking_time.py)
row L0 "Parking time ranking" "$s" "config values additionally need PyYAML"
s=$(step "L0  Parking rule comparison" python3 bench/test_parking_compare.py)
row L0 "Parking rule comparison" "$s" "the fallback check additionally needs PyYAML"
s=$(step "L0  Reach sweep geometry" python3 bench/test_reach_sweep.py)
row L0 "Reach sweep geometry" "$s" "collisions need MoveIt: bench/reach_sweep.sh"
s=$(step "L0  T3.4 isolation guards" python3 bench/test_t34_guard.py)
row L0 "T3.4 isolation guards" "$s" ""
s=$(step "L0  T3.4 keyboard burst" python3 bench/test_t34_keyboard.py)
row L0 "T3.4 keyboard burst" "$s" ""
s=$(step "L0  T3.4 LiDAR-only wiring" python3 bench/test_t34_launch.py)
row L0 "T3.4 LiDAR-only wiring" "$s" ""
s=$(step "L0  T3.4 command ownership" python3 bench/test_command_ownership.py)
row L0 "T3.4 command ownership" "$s" ""
s=$(step "L0  Bench suite coverage" python3 bench/test_bench_coverage.py)
row L0 "Bench suite coverage" "$s" ""
s=$(step "L0  Roadmap matches the task log" python3 bench/test_roadmap.py)
row L0 "Roadmap matches the task log" "$s" ""
s=$(step "L0  pre-commit hook" python3 bench/test_pre_commit_hook.py)
row L0 "pre-commit hook" "$s" ""
s=$(step "L0  Simulated robot collision check" python3 bench/test_sim_footprint.py)
row L0 "Simulated robot collision check" "$s" ""
s=$(step "L0  Simulated robot launch guards" python3 bench/test_robot_sim_launch.py)
row L0 "Simulated robot launch guards" "$s" ""
s=$(step "L0  Simulated robot description" python3 bench/test_robot_sim_model.py)
row L0 "Simulated robot description" "$s" ""
s=$(step "L0  Simulated LiDAR CustomMsg encoder" python3 bench/test_robot_sim_converter.py)
row L0 "Simulated LiDAR CustomMsg encoder" "$s" ""
s=$(step "L0  Simulated HDB flat world" python3 bench/test_robot_sim_hdb5_world.py)
row L0 "Simulated HDB flat world" "$s" ""
s=$(step "L0  Simulated grasp world and gripper" python3 bench/test_robot_sim_grasp.py)
row L0 "Simulated grasp world and gripper" "$s" ""
s=$(step "L0  FAST-LIVO2 stand-in" python3 bench/test_fastlivo_standin.py)
row L0 "FAST-LIVO2 stand-in" "$s" ""
s=$(step "L0  Installed nav scripts executable" python3 bench/test_installed_scripts_executable.py)
row L0 "Installed nav scripts executable" "$s" ""
s=$(step "L0  Navigation launch wiring" python3 bench/test_navigation_launches.py)
row L0 "Navigation launch wiring" "$s" ""
s=$(step "L0  Synthetic cloud fixtures" python3 bench/test_cloud_scan.py)
row L0 "Synthetic cloud fixtures" "$s" ""
s=$(step "L0  SLAM map prerequisites" python3 bench/test_slam_maps.py)
row L0 "SLAM map prerequisites" "$s" ""
s=$(step "L0  Synthetic SLAM fixture" python3 bench/test_slam_fixture.py)
row L0 "Synthetic SLAM fixture" "$s" ""
s=$(step "L0  Map snapshot saver" python3 bench/test_map_saver.py)
row L0 "Map snapshot saver" "$s" ""
s=$(step "L0  FAST-LIVO2 odom bridge transform" python3 bench/test_fastlivo_odom_bridge.py)
row L0 "FAST-LIVO2 odom bridge transform" "$s" ""
s=$(step "L0  Livox CustomMsg to PointCloud2 converter" python3 bench/test_livox_custom_to_cloud.py)
row L0 "Livox CustomMsg to PointCloud2 converter" "$s" "numpy fast-path check skipped where numpy is missing"
s=$(step "L0  FAST-LIVO2 odom_source launch wiring" python3 bench/test_fastlivo_launch_wiring.py)
row L0 "FAST-LIVO2 odom_source launch wiring" "$s" ""
s=$(step "L0  FAST-LIVO2 mapper /tf remap" python3 bench/test_fastlivo_mapper_remap.py)
row L0 "FAST-LIVO2 mapper /tf remap" "$s" ""
s=$(step "L0  FAST-LIVO2 mode SLAM config" python3 bench/test_fastlivo_slam_config.py)
row L0 "FAST-LIVO2 mode SLAM config" "$s" ""
s=$(step "L0  Nav2 stall recovery" python3 bench/test_nav2_stall_recovery.py)
row L0 "Nav2 stall recovery" "$s" ""
s=$(step "L0  Nav2 parking" python3 bench/test_nav2_parking.py)
row L0 "Nav2 parking" "$s" ""
s=$(step "L0  FAST-LIVO2 live mapper config" python3 bench/test_fastlivo_live_config.py)
row L0 "FAST-LIVO2 live mapper config" "$s" ""
s=$(step "L0  FAST-LIVO2 live TF edge check" python3 bench/test_tf_edge_check.py)
row L0 "FAST-LIVO2 live TF edge check" "$s" ""
s=$(step "L0  T3.5f live runbook" python3 bench/test_fastlivo_runbook.py)
row L0 "T3.5f live runbook" "$s" ""
s=$(step "L0  T3.6 stopping test guide" python3 bench/test_stop_test_runbook.py)
row L0 "T3.6 stopping test guide" "$s" ""
s=$(step "L0  T3.6 slow Nav2 settings" python3 bench/test_nav2_slow_params.py)
row L0 "T3.6 slow Nav2 settings" "$s" ""
s=$(step "L0  T3.4 bench coverage" python3 bench/test_t34_bench_coverage.py)
row L0 "T3.4 bench coverage" "$s" ""
s=$(step "L0  FAST-LIVO diagnostic patch" python3 docs/sherman_docs/tools/fastlivo/recipe/test_diagnostics.py)
row L0 "FAST-LIVO diagnostic patch" "$s" "source transformation additionally needs preserved pinned source"
s=$(step "L0  FAST-LIVO visual fixes" python3 docs/sherman_docs/tools/fastlivo/recipe/test_visual_fixes.py)
row L0 "FAST-LIVO visual fixes" "$s" "standalone C++ checks; real-source test additionally needs preserved pinned source"
s=$(step "L0  FAST-LIVO blind_sqr patch" python3 docs/sherman_docs/tools/fastlivo/recipe/test_blind_sqr.py)
row L0 "FAST-LIVO blind_sqr patch" "$s" "real-source test additionally needs preserved pinned source"
s=$(step "L0  FAST-LIVO combined mode" python3 docs/sherman_docs/tools/fastlivo/recipe/test_combined.py)
row L0 "FAST-LIVO combined mode" "$s" "real-source gate additionally needs preserved pinned source"
# The tool tests that need no ROS: audit logic, projection math, live-preview rendering, config
# checks. test_analyze_bag.py needs rosbag2_py, so it stays box-only.
s=$(step "L0  FAST-LIVO capture tools" bash -c 'cd docs/sherman_docs/tools/fastlivo &&
  exec python3 -B -m unittest test_project_scan test_check_replay_configs test_live_preview')
row L0 "FAST-LIVO capture tools" "$s" "staged-pair checks additionally need PyYAML"
# The user-run wrappers' tests (run_replay/run_build/debug_shutdown argument and lock logic).
s=$(step "L0  FAST-LIVO replay harness" bash -c 'cd docs/sherman_docs/tools/fastlivo/replay &&
  exec python3 -B -m unittest discover -p "test_*.py"')
row L0 "FAST-LIVO replay harness" "$s" "wrapper-runtime tests additionally need GNU timeout and flock"
s=$(step "L0  Geometry runtime" python3 bench/test_geometry.py --runtime)
row L0 "Geometry runtime" "$s" "requires existing PyYAML"
# xacro and realsense2_description come from ROS, which CI does not source. Source it here when present.
s=$(step "L0  D455 model" bash -c 'set +u; [ -f /opt/ros/humble/setup.bash ] && source /opt/ros/humble/setup.bash
                                   exec python3 bench/test_geometry.py --camera-model')
row L0 "D455 model" "$s" "requires installed ROS/xacro camera description"

# The extractor self-test first: a broken extractor would make every check below pass.
s=$(step "L1  Contracts" sh -c "python3 bench/test_contracts.py && python3 bench/contracts.py check")
row L1 "Contracts" "$s" ""

s=$(step "L2  Lab box check (preflight)" python3 bench/preflight.py)
# ponytail: "lab box" = ROS 2 Humble installed, the same test every L3-L4 script makes.
if [ -f /opt/ros/humble/setup.bash ]; then lab=1; note="ROS 2 Humble found, L3-L4 will run"
else lab=0; note="no ROS 2 Humble, so not the lab box. L3-L4 skipped"; fi
row L2 "Lab box check" "$s" "$note"

if [ "$mode" = quick ]; then
  row L3 "Build" SKIPPED "quick mode"
  row L4 "Simulation" SKIPPED "quick mode"
elif [ $lab = 0 ]; then
  row L3 "Build" SKIPPED "needs the lab box (see L2)"
  row L4 "Simulation" SKIPPED "needs the lab box (see L2)"
else
  arm=$(step "L3  Build: arm workspace" ./build.sh arm)
  row L3 "Build: arm" "$arm" ""
  s=$(step "L3  Build: nav workspace" ./build.sh nav)
  row L3 "Build: nav" "$s" ""
  if [ "$arm" != PASS ]; then
    row L4 "Simulation" SKIPPED "arm build did not pass (see L3)"
  else
    for t in sim_moveit estop_delivery state_machine_sim nav_nodes velocity_smoother cloud_scan slam_persistence anygrasp_env anygrasp_replay segmentation_service fastlivo_bridge robot_sim; do
      s=$(step "L4  Simulation: $t" ./bench/$t.sh)
      row L4 "Sim: $t" "$s" ""
    done
  fi
fi
# L5 gates L6 the way L2 gates L3-L4. No arm on the network: SKIPPED, not FAIL.
if [ "$mode" = quick ]; then
  s=SKIPPED; row L5 "Robot check" SKIPPED "quick mode"
else
  s=$(step "L5  Robot check (preflight --hardware)" python3 bench/preflight.py --hardware)
  case $s in
    PASS)    row L5 "Robot check" PASS "arm, camera, LiDAR and glasses all answer" ;;
    SKIPPED) if [ $lab = 0 ]; then note="needs the lab box (see L2)"
             else note="the arm does not answer. Not needed to merge"; fi
             row L5 "Robot check" SKIPPED "$note" ;;
    *)       row L5 "Robot check" FAIL "the arm answers but something else is missing (see L5)" ;;
  esac
fi
if [ "$s" = PASS ]; then
  row L6 "Hardware" "NOT RUN" "robot ready. Needs a person with the e-stop, never automated"
else
  row L6 "Hardware" SKIPPED "L5 did not pass. Not needed to merge"
fi

echo
echo "======================================================================"
echo "  BENCH SUMMARY"
echo "----------------------------------------------------------------------"
for r in "${rows[@]}"; do
  IFS='|' read -r l n st note <<<"$r"
  printf "  %-3s %-26s %-8s %s\n" "$l" "$n" "$st" "$note"
done
echo "----------------------------------------------------------------------"
[ $failed = 0 ] && echo "  RESULT: PASS (every level that ran passed)" \
                || echo "  RESULT: FAIL (a level failed$([ $no_skips = 1 ] && echo ", or L0-L4 skipped under --no-skips"). See its output above)"
echo "======================================================================"
echo "A green bench means no contract moved and the code is consistent. It does"
echo "NOT mean the robot works. L6 needs a human with the e-stop."

if [ -n "${GITHUB_STEP_SUMMARY:-}" ]; then
  {
    echo "### Bench: $([ $failed = 0 ] && echo PASS || echo FAIL)"
    echo; echo "| Level | Check | Result | Note |"; echo "|---|---|---|---|"
    for r in "${rows[@]}"; do IFS='|' read -r l n st note <<<"$r"; echo "| $l | $n | $st | $note |"; done
    echo; echo "A green bench does not mean the robot works. L6 (hardware) is never run by CI."
  } >>"$GITHUB_STEP_SUMMARY"
fi

[ $failed = 0 ]
