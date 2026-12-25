#!/usr/bin/env bash
# T3.5e live mapper: the T3.5d probe container with the mapper's own /tf moved off the shared tree. Starts no sensor driver.
# FAST-LIVO2 always broadcasts camera_init -> aft_mapped on /tf (LIVMapper.cpp:1574, no switch), so with odom_source:=fastlivo
# it is remapped to /fastlivo/tf and /fastlivo/tf_static. Everything else is the T3.5d probe script.
# Needs T35_REPLAY_IMAGE, T35_MAPPER_CONFIG, T35_CAMERA_CONFIG and T35_PROBE_OUT. Operator-run only. Domain 174 unless
# T35_ROS_DOMAIN_ID says otherwise (the nav stack runs on 91); localhost only either way.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
IMAGE=${T35_REPLAY_IMAGE:?}
MAPPER_CONFIG=${T35_MAPPER_CONFIG:?}
CAMERA_CONFIG=${T35_CAMERA_CONFIG:?}
OUT=${T35_PROBE_OUT:?}
SIM_TIME=${T35_USE_SIM_TIME:-true}
mkdir -p "$OUT"/Log/result "$OUT"/Log/pcd "$OUT"/Log/image "$OUT"/Log/ref_cur_combine "$OUT"/ros "$OUT"/ros-log
sudo docker run --rm --name t35e-mapper --network host --ipc host --user "$(id -u):$(id -g)" \
  --memory 8g --memory-swap 8g --cpus 2 --pids-limit 512 \
  --cap-drop ALL --security-opt no-new-privileges:true \
  --env ROS_DOMAIN_ID=${T35_ROS_DOMAIN_ID:-174} --env ROS_LOCALHOST_ONLY=1 --env ROS2CLI_NO_DAEMON=1 \
  --env HOME=/tmp --env ROS_HOME=/out/ros --env ROS_LOG_DIR=/out/ros-log \
  --env OMP_NUM_THREADS=2 --env OPENBLAS_NUM_THREADS=1 \
  --env "MAPPER_CONFIG=$MAPPER_CONFIG" --env "CAMERA_CONFIG=$CAMERA_CONFIG" --env "SIM_TIME=$SIM_TIME" \
  -v "$HERE/config:/cfg:ro" -v "$OUT/Log:/fast_livo_ws/src/fast_livo/Log" \
  -v "$OUT:/out" \
  --workdir /fast_livo_ws --entrypoint /bin/bash "$IMAGE" -c '
set -e
source /opt/ros/humble/setup.bash && source /fast_livo_ws/install/setup.bash
/opt/ros/humble/lib/demo_nodes_cpp/parameter_blackboard --ros-args -r __node:=parameter_blackboard \
  --params-file "/cfg/$CAMERA_CONFIG" -p use_sim_time:=$SIM_TIME >/out/camera.stdout.log 2>/out/camera.stderr.log &
BB=$!
for _ in $(seq 1 30); do
  ros2 param get /parameter_blackboard cam_model >/out/camera.ready.log 2>&1 && break
  sleep 1
done
grep -q Pinhole /out/camera.ready.log || { echo "camera service never answered; see /out/camera.ready.log" >&2; kill -INT $BB; exit 1; }
MAP=
stop() { kill -INT $MAP $BB 2>/dev/null; wait; exit 130; }
trap stop INT TERM
# FAST-LIVO2 sometimes aborts at start because its camera settings came too late (T3.16). Only that abort, and only in the first 3 s, is tried
# again, 5 starts at most. A later crash is never restarted: a new start puts the position back to zero while the robot may be driving.
for try in 1 2 3 4 5; do
  /fast_livo_ws/install/fast_livo/lib/fast_livo/fastlivo_mapping --ros-args -r __node:=laserMapping -r /tf:=/fastlivo/tf -r /tf_static:=/fastlivo/tf_static \
    --params-file "/cfg/$MAPPER_CONFIG" -p use_sim_time:=$SIM_TIME >/out/mapper.stdout.log 2>/out/mapper.stderr.log &
  MAP=$!
  sleep 3
  kill -0 $MAP 2>/dev/null && break
  cp /out/mapper.stderr.log /out/mapper.stderr.try$try.log
  echo "start $try of 5 failed: $(tail -n 1 /out/mapper.stderr.log)" >&2
  MAP=
  grep -q "Camera model not correctly specified" /out/mapper.stderr.log || break
done
[ -n "$MAP" ] || { echo "FAST-LIVO2 DID NOT START, there is no robot position. See the mapper.stderr.try*.log files" >&2; kill -INT $BB; exit 1; }
echo "probe up: mapper pid $MAP, camera server pid $BB; Ctrl-C to stop"
wait $MAP
kill -INT $BB 2>/dev/null || true
wait
'
