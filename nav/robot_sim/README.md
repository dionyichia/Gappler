# robot_sim: the simulated Gappler robot

A Gazebo Fortress (robot simulator) model of the base, LiDAR, base camera and, on request, the arm and
wrist camera. It lets you test SLAM, Nav2 and MoveIt with the real robot switched off. A pass here means
"allowed to try on the robot with the e-stop", never "safe".

Tasks: T0.25a (base and Nav2), T0.25g (fastlivo mode), T0.25c (HDB flat), T0.25i (base camera), T0.25b (arm
and wrist camera), T0.25j (grasping). Status and limits are in [`docs/task-log.html`](../../docs/task-log.html).

## Run the tests

Needs ROS 2 Humble and Gazebo Fortress. From the repository root:

```bash
./build.sh nav && ./build.sh arm      # the arm build is only needed for the arm tests
./bench/robot_sim.sh                  # all nine tests, one after another
./bench/robot_sim.sh nav2 doorway     # only the Nav2 test, in one world
```

It uses ROS domain 131 on this machine only, and refuses to start beside another simulation.
Exit 0 is a pass, 1 a failure or refusal, 3 a skip.

**Known failure:** with wheel odometry, Nav2 in `hdb5` often stops at a bedroom door (0 of 3 on 2026-12-22, and 7 of 12 drives arrived on 2026-12-23 and 24).
T3.10 is working on it. The bench Nav2 test drives `hdb5` with `odom_source:=fastlivo` and the FAST-LIVO2 stand-in instead, as the real
robot gets its position from FAST-LIVO2, so a green test does not mean this is fixed.

## Test your own grasp code

Runs whatever grasp code is checked out on the simulated arm: a table, one loose box, the wrist camera, SAM 3, AnyGrasp
and MoveIt. Lab box only, because the AnyGrasp licence and the weights are there. It cannot reach the real arm: it uses
ROS channel 131 on this machine only, and refuses to start if the real arm answers or `rm_driver` runs.

### 1. Set up once per checkout

Commit your work first. In your own worktree on the lab box, on your branch:

```bash
git fetch origin && git merge origin/dev
```

A fresh worktree lacks the environments and weights. Link the ones in the main checkout:

```bash
M=~/rcp-Gappler
ln -s $M/.venv .venv
ln -s $M/grasp/anygrasp_venv/.venv grasp/anygrasp_venv/.venv
mkdir -p grasp/anygrasp_node/log
ln -s $M/grasp/anygrasp_node/log/checkpoint_detection.tar grasp/anygrasp_node/log/
ln -s $M/assets/models assets/models
```

Build in a new terminal with nothing sourced. About 6 minutes, and each build ends with `PASS: every package built`:

```bash
./build.sh nav && ./build.sh arm
```

After a change in C++, run `./build.sh arm` again. Python, config and launch files need no rebuild.

### 2. Run a grasp

```bash
export GAPPLER_SIM_STATE_MACHINE_OK=yes     # says you mean to start the state machine, on the simulated arm
./bench/robot_sim.sh state-machine
```

It takes 1 to 5 minutes and ends like this. Exit code 0 means every run lifted the box:

```text
RESULT: NOT LIFTED, the box rose 0.0 cm (gave up)
  last state: SELECTING   (all: IDLE > SELECTING > IDLE)
  step that failed: [MtcPlanner] Cartesian path only 50% complete
    SELECTING: Cartesian step failed
    SELECTING: step failed — returning to IDLE
  largest joint turn in one move, SELECTING: 11 deg (joint3)
  logs: .../log/sim_grasp/2026-12-24_161636/run1
SUMMARY: lifted 0 of 1. Logs: log/sim_grasp/2026-12-24_161636
```

**This result is expected on `dev`.** The elbow meets the safety wall at 0.15 m while the arm creeps in, so no run with
the committed settings has lifted the box yet. The wall at 0.35 m with the rear posts and deck is on T1.18's branch. To
test with it, merge that branch into a throwaway branch, not into the one you will open a pull request from:

```bash
git switch -c try-with-t1.18 && git merge origin/t1.18-wall-and-deck-obstacles
./build.sh arm      # in a new terminal, once the merge is committed
```

If the merge stops at `bench/golden/contracts.json`, that file is generated:
`git checkout --ours bench/golden/contracts.json && python3 bench/contracts.py snapshot && git add bench/golden/contracts.json && git commit`.
T1.63 and T1.18 also conflict with each other in `grasp_state_machine.cpp`. Settle that one by hand.

| Option | Without it | Meaning |
|---|---|---|
| `--box 0.45` | 0.50 m | box centre ahead of the arm's base, 0.40 to 0.70. The table moves along |
| `--start look` | `home` | start pose: `home`, `look` (0 -60 70 0 110 90) or `"0 -10 70 0 90 90"`. Replaces `home_joints_rad`, so the return pose changes too |
| `--mode anygrasp` | as in `grasp_config.yaml` | `simple` or `anygrasp` |
| `--runs 3` | 1 | repeat, each in a fresh simulation |
| `--windows` | off | show Gazebo and RViz. In a terminal on the box's desktop, or over SSH after `export DISPLAY=:1` |

From `home` the camera cannot see a box nearer than about 0.49 m. `look` cannot be reached before T1.18 is merged.

### 3. Hands-on: keep the simulation running and start your own node

```bash
./bench/robot_sim.sh state-machine --hands-on --windows
```

After about a minute it prints `READY`: the arm is at the start pose, SAM 3 and AnyGrasp from your checkout are running
and the target mask is published. The state machine is not started. It prints the commands to start it and to send a
grasp request. Enter puts the box back on the table, Ctrl-C stops everything it started.

Start your own nodes from a second terminal, always through `in-sim`. It puts them on the simulation's channel and
repeats the real-arm check. A node started without it could end up on the real robot's channel:

```bash
export GAPPLER_SIM_STATE_MACHINE_OK=yes
./bench/robot_sim.sh state-machine in-sim ros2 topic list
./bench/robot_sim.sh state-machine in-sim python3 path/to/your_node.py --ros-args -p use_sim_time:=true
```

`use_sim_time:=true` matters: without it your node sees camera images as years old. To test your own version of SAM 3,
the grasp client or AnyGrasp, edit it in your checkout and restart hands-on. Never run a second copy beside it.

### What your node gets

| What | Name | Started by |
|---|---|---|
| Wrist colour, depth (16UC1, mm), camera info | `/camera/camera/color/image_raw`, `/camera/camera/aligned_depth_to_color/image_raw`, `/camera/camera/color/camera_info` | hands-on, or any launch with `arm:=true` |
| Joint angles, frames, clock | `/joint_states`, `/tf`, `/tf_static`, `/clock` | same |
| MoveIt | `/move_action`, `/execute_trajectory`, `/execute_task_solution`, `/compute_ik` | same |
| Arm controller | `/rm_group_controller/follow_joint_trajectory` | same |
| Gripper close, open | `/rm_driver/set_gripper_pick_on_cmd`, `/rm_driver/set_gripper_position_cmd` | hands-on, or `world:=grasp arm:=true` |
| True poses, for checking only | `/sim/ground_truth/poses` | every simulation |
| SAM 3 service, target mask, centroid | `/segmentation/segment`, `/camera/sam/mask`, `/object_centroid_2d` | hands-on |
| Grasp request, release, stop | `/manipulator/grasp_request`, `/manipulator/release`, `/rm_driver/emergency_stop_cmd`, `/rm_driver/move_stop_cmd` | nobody sends them: publish them by hand through `in-sim` |
| AnyGrasp results | `/grasp_candidates`, `/grasp/target_object`. Only while `/pipeline_state` says `EXECUTING` | hands-on |
| Drive, wheel odometry, LiDAR | `/cmd_vel`, `/odom`, `/livox/lidar`, `/livox/imu` | every simulation |
| Base camera | `/base_camera/base_d455/...` | every simulation |
| `/scan`, map | `/scan`, `/map` | not hands-on: add `slam:=true`, see "Start it by hand" |
| Nav2 | `/navigate_to_pose` | not hands-on: add `slam:=true nav2:=true` |

For your node without SAM 3 and AnyGrasp, use "Start it by hand" with `world:=grasp arm:=true`.

### If it refuses or skips

| It says | Do this |
|---|---|
| `REFUSED: grasp_state_machine in Gazebo starts only when asked` | `export GAPPLER_SIM_STATE_MACHINE_OK=yes` |
| `REFUSED: a simulation is already running` or `channel 131 is not empty` | someone is using it: ask first, never stop a process you did not start |
| `REFUSED: the real arm answers on the network` or `an rm_driver process is running` | the real arm is in use: wait |
| `REFUSED: no simulation is running` | start hands-on first |
| `SKIP: no ...` | that build, link or weight is missing: step 1 |
| `the arm never reached its start pose` | the start pose touches a wall: another `--start`, or merge T1.18 |
| `no target seen` | the camera does not see the box from the start pose: another `--box` or `--start` |
| `a node died` or `models not ready` | read `robot_sim_perception_nodes.log` in the log folder |

### What it does not show

- **Grip force and slip.** The fingers do not move. A close holds the box if it is between the pads, by its true pose.
- **The real arm.** Speed, sag, cables and joint errors are missing. A pass is not permission to run on the robot.
- **Simple mode's own success message.** It says "Object grasped successfully" without checking. Trust `RESULT`.
- **Exact frame sizes.** They come from photos until Sherman tapes them (see "Differences from the real robot").
- **Missing, not built:** the glasses and voice (`/aria/...`), the arm driver's own e-stop (the state machine does
  listen to the stop topics, but there is no `rm_driver` here to stop the arm), other objects than one 6 x 6 x 10 cm box, and `/scan` or Nav2 inside hands-on.

## Start it by hand

Use a free ROS domain. Domain 91 is refused, because real robot sessions run there.

```bash
source /opt/ros/humble/setup.bash && source install_nav/setup.bash
source install/setup.bash             # only for arm:=true
export PYTHONPATH="$PWD/shared:$PYTHONPATH" ROS_DOMAIN_ID=131 ROS_LOCALHOST_ONLY=1
ros2 launch robot_sim robot_sim.launch.py world:=hdb5 slam:=true nav2:=true
```

| Option | Default | Meaning |
|---|---|---|
| `world` | `room` | `room`, `pillars`, `doorway`, `hdb5` (five-room HDB flat) or `grasp` (table and box, needs `arm:=true`) |
| `slam` | `false` | also run the real `slam_mapping.launch.py` on the simulated LiDAR |
| `nav2` | `false` | also start Nav2, needs `slam:=true` |
| `odom_source` | `wheel` | `fastlivo` publishes Livox CustomMsg and takes the pose through `fastlivo_odom_bridge` |
| `arm` | `false` | add the RM65 arm, MoveIt and the wrist camera |
| `gui` | `false` | open the Gazebo and RViz windows (needs a desktop) |
| `box_distance_m` | empty | `world:=grasp` only: box centre ahead of the arm's base, table moved along |

It opens no window unless you add `gui:=true`. Maps go to a simulation-only folder, so the real lab map is never overwritten.

## Where things are

| Path | What it holds |
|---|---|
| `config/sim_config.yaml` | sizes, masses, sensor rates, start positions |
| `../../shared/global_config.yaml` | mount positions, shared with the real robot |
| `scripts/flat_world.py` | generates `worlds/hdb5.sdf`. Edit this, not the world file |

## Differences from the real robot

- Base camera depth is 32FC1 in metres. The real driver sends 16UC1 in millimetres.
- The base camera's 15 Hz is an assumption. The real rate was never recorded.
- Both simulated cameras have a centred lens. The real ones do not.
- The frame's sizes come from photos (about 2 cm), not a tape. The left side was never photographed.
- The arm stands at x = 0.10 m in the sim (`arm: mount_x_m`, from photos). The real robot's TF still says 0.18 m
  (`arm_mount` in `global_config.yaml`). Sherman tapes it in January 2027.
- The simulated `/scan` ignores returns nearer than 0.45 m to the LiDAR, about 0.40 m ahead of the chassis front, so the
  robot does not map its own frame. Nav2 cannot see a new obstacle closer than that. The real robot's cut-off is 0.1 m.
- The LiDAR has no Mid-360 scan pattern or per-point timing, so FAST-LIVO2 accuracy is judged on bags.

## Records

- Findings: [`T0.25a_SIM_FINDINGS.md`](../../docs/sherman_docs/t0.25a/T0.25a_SIM_FINDINGS.md)
- Test runs: `docs/bench-runs/*t0.25*`
