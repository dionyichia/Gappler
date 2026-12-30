# Simulator guide: testing the grasp pipeline

For whoever works on grasping, and for their coding agent. It explains how the simulation is built, how to test a change in
it, and what a result means. It covers the grasp part of the simulator. Driving, SLAM and Nav2 are in
[`nav/robot_sim/README.md`](../nav/robot_sim/README.md).

**Start here:** do section 3 once, then `./bench/robot_sim.sh glasses`, then section 4.

## Rules for an agent

1. **Only two ways to start the state machine:** `bench/state_machine_sim.sh` and `bench/robot_sim.sh state-machine`. Never launch
   `grasp_state_machine`, `launchers/start_camera_arm_grasp.py`, `launchers/grasp_orchestrator.py` or root `main.py`
   directly (`CLAUDE.md`, safety).
2. **Send every extra command through `in-sim`** (section 6). Without it, a node or `ros2 topic pub` may reach the real robot.
3. **`REFUSED` is an answer, not an obstacle.** Someone else's simulation, the real arm or `rm_driver` is running. Ask the
   user. Never stop a process you did not start, and never edit a guard to get past it.
4. **Lab box only for AnyGrasp**, because of its licence. The machine is shared: check `nvidia-smi` and running simulations first.
5. **Do not tune the simulator to make a grasp pass.** If it differs from the robot, say so and measure the robot.
6. **A pass here is not permission to run the real arm.**

## 1. How the simulation works

A run starts at the hand-over: the robot is parked at the table and the user asks for an object. Everything marked REAL
is the same code, topics and settings files as on the robot, taken from your checkout.

```mermaid
flowchart TB
  subgraph SIM["SIMULATED (Gazebo and stand-ins)"]
    G["glasses camera + gaze<br/>sim_glasses.py, only with --glasses"]
    W["wrist camera<br/>colour, depth, camera info"]
    A["RM65 arm motors<br/>gz_ros2_control"]
    F["gripper_standin.py<br/>holds the box if it is between the pads"]
  end
  subgraph REAL["REAL (your checkout)"]
    AC["aria_segmentation_client<br/>which object is looked at"]
    S["segmentation_service (SAM 3)"]
    GC["grasp_segmentation_client<br/>finds the same object at the wrist"]
    AG["anygrasp_detection_node"]
    SM["grasp_state_machine"]
    M["move_group (MoveIt)"]
  end
  word(["the word 'box'"]) --> AC
  G -->|"/aria/rgb_camera/undistorted<br/>/aria/eye_tracking/gaze_estimate"| AC
  AC <--> S
  AC -->|"/grasp/target"| GC
  AC -->|"/manipulator/grasp_request"| SM
  W --> GC
  GC <--> S
  GC -->|"/camera/sam/mask"| AG
  GC -->|"/object_centroid_2d"| SM
  AG -->|"/grasp_candidates<br/>/grasp/target_object"| SM
  SM -->|"/pipeline_state"| AG
  SM --> M --> A
  SM -->|"/rm_driver/set_gripper_*"| F
```

What happens in one `state-machine` run, in order:

1. Guards: the ROS channel is empty, no other simulation runs, the real arm does not answer.
2. Gazebo loads `nav/robot_sim/worlds/grasp.sdf`: a table and one loose 6 x 6 x 10 cm box. The robot, MoveIt and the arm
   controller start.
3. SAM 3, the grasp client and AnyGrasp start (and the glasses client with `--glasses`). Loading takes up to a few minutes.
4. The state machine starts, homes the arm and says `IDLE`.
5. One grasp request is sent, and the grasp client uses its test prompt "box". With `--glasses`, the word "box" is sent instead, and the glasses client sends the request.
6. The test watches the **true** pose of the box. It counts as lifted only if the box rises 5 cm and is still up 10 s later.
7. Everything it started is stopped, and the result and logs are saved.

**The isolation.** ROS channel (domain) 131, this machine only, and a separate Gazebo channel (`IGN_PARTITION`). The robot's own
channel is 91, and the simulator refuses it.

**The gripper.** The fingers do not move. On a close command, `gripper_standin.py` looks up the box's true pose. If the box is
between the open pads (71 mm apart, at least `min_pad_overlap_m` of pad beside it), it is fixed to the wrist, otherwise nothing is. It logs the
numbers either way, so a miss says by how much.

**Time.** Everything runs on simulated time, which may be slower than a real clock. Nodes need `use_sim_time:=true`.

## 2. Which command do I need?

| You changed or want to know | Command | Needs |
|---|---|---|
| Anything, before a commit | `./bench/run.sh quick` | nothing, runs on a laptop |
| State machine logic, quickly, with fake grasps | `./bench/state_machine_sim.sh` (`candidates` for the AnyGrasp path) | arm build |
| The simulated table, box, arm or gripper itself | `./bench/robot_sim.sh grasp` | both builds |
| Glasses client, grasp client, object matching | `./bench/robot_sim.sh glasses` | + `.venv`, SAM 3, CLIP, GPU |
| SAM 3 or AnyGrasp on simulated pictures | `./bench/robot_sim.sh perception` | + AnyGrasp licence and weights |
| A whole grasp: planning, walls, poses, order of steps | `./bench/robot_sim.sh state-machine` | same |
| Your own node, or poking at it live | `./bench/robot_sim.sh state-machine --hands-on` | same |

Exit codes: 0 pass, 1 failure or refusal, 2 a wrong option, 3 skipped because something is missing. **Exit 3 is never a pass.**

## 3. Set up once per checkout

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

`assets/models` holds SAM 3 and the CLIP weights (CLIP: the model that compares two pictures of an object).

Build in a new terminal with nothing sourced. About 6 minutes, and each build ends with `PASS: every package built`:

```bash
./build.sh nav && ./build.sh arm
```

After a change in C++, run `./build.sh arm` again. Python, config and launch files need no rebuild.

## 4. Run a grasp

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

**This result is expected on `dev` (2026-12-24).** The elbow meets the safety wall at 0.15 m while the arm creeps in, so no run with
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
| `--glasses blue` | off | two boxes and simulated glasses: the user looks at the `brown` or `blue` box and says "box" (section 5) |
| `--mode anygrasp` | as in `grasp_config.yaml` | `simple` or `anygrasp` |
| `--runs 3` | 1 | repeat, each in a fresh simulation |
| `--windows` | off | show Gazebo and RViz. In a terminal on the box's desktop, or over SSH after `export DISPLAY=:1` |

From `home` the camera cannot see a box nearer than about 0.49 m. `look` cannot be reached before T1.18 is merged.

### Read the result

| Line | Meaning |
|---|---|
| `RESULT` | from the box's true pose. The text in brackets says how the run ended |
| `last state` | where the state machine stopped: `SELECTING` = moving closer in 2 cm steps, `EXECUTING` = the grasp itself |
| `glasses` | with `--glasses`: which box the wrist camera picked first after the word |
| `step that failed` | the state machine's own last warnings after the request |
| `largest joint turn` | the most one joint turned in one move. A large turn in one small step is a warning sign: on 2026-12-24 joint 1 turned 158 deg in one 2 cm step (T1.29) |
| `logs` | `result.txt`, `params.yaml` (your options), `robot_sim_state_machine.log` (Gazebo, MoveIt, gripper) and `robot_sim_perception_nodes.log` (SAM 3, clients, AnyGrasp, state machine) |

One run proves little: the planner is random. Compare two versions with the same options and at least `--runs 5` each, and
report "3 of 5", not "works".

## 5. The hand-over: glasses and two boxes

On the robot, a grasp starts when the user looks at an object and says its name. The glasses program sends `/grasp/target` (the word and
a picture of that object), then `/manipulator/grasp_request`. The wrist camera has to find the same object. `--glasses` adds
that to the simulation: a blue box 16 cm beside the brown one, a camera at head height across the table, and the gaze.

```bash
./bench/robot_sim.sh glasses                              # only the hand-over, both boxes, no arm code
./bench/robot_sim.sh state-machine --glasses brown        # a whole grasp of the brown box
./bench/robot_sim.sh state-machine --glasses blue         # the same scene, the user looks at the blue box
```

`glasses` ends with this on a pass:

```text
PASS a brown: one target 'box' with a 90x110 picture, one grasp request
PASS b brown: wrist centroids per box {'grasp_box': 35}, expected only grasp_box
PASS a blue: one target 'box' with a 92x115 picture, one grasp request
PASS b blue: wrist centroids per box {'second_box': 36}, expected only second_box
PASS c the stop word clears the target
```

The scene is identical for both colours. Only the gaze differs, so a pass cannot come from always taking the nearest or
clearest box. The box looked at is always called `grasp_box` in the simulator, because the gripper stand-in can hold only that one.
Closing on the wrong box therefore counts as not lifted.

In hands-on you can change the gaze while it runs, then say the word again:

```bash
./bench/robot_sim.sh state-machine in-sim ros2 param set /sim_glasses look_at second_box
./bench/robot_sim.sh state-machine in-sim ros2 topic pub --once /aria/audio/prompt std_msgs/msg/String 'data: box'
```

Wait about 3 seconds between the two: the glasses program uses the gaze from 1.5 to 2.5 seconds before the word, because speech
recognition takes that long on the robot.

## 6. Hands-on: keep it running and start your own node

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
| Grasp request, release, stop | `/manipulator/grasp_request`, `/manipulator/release`, `/rm_driver/emergency_stop_cmd`, `/rm_driver/move_stop_cmd` | grasp request: the glasses program with `--glasses`. Otherwise nobody: publish by hand through `in-sim` |
| Target from the glasses (word, picture, mask) | `/grasp/target` | the glasses program with `--glasses`, after the word |
| Glasses picture, gaze, spoken word | `/aria/rgb_camera/undistorted`, `/aria/eye_tracking/gaze_estimate`, `/aria/audio/prompt` | `--glasses`. You publish the word |
| AnyGrasp results | `/grasp_candidates`, `/grasp/target_object`. Only while `/pipeline_state` says `EXECUTING` | hands-on |
| Drive, wheel odometry, LiDAR | `/cmd_vel`, `/odom`, `/livox/lidar`, `/livox/imu` | every simulation |
| Base camera | `/base_camera/base_d455/...` | every simulation |
| `/scan`, map | `/scan`, `/map` | not hands-on: add `slam:=true`, see "Start it by hand" in the README |
| Nav2 | `/navigate_to_pose` | not hands-on: add `slam:=true nav2:=true` |

For your node without SAM 3 and AnyGrasp, use "Start it by hand" in [`nav/robot_sim/README.md`](../nav/robot_sim/README.md) with `world:=grasp arm:=true`.

## 7. If it refuses or skips

| It says | Do this |
|---|---|
| `REFUSED: grasp_state_machine in Gazebo starts only when asked` | `export GAPPLER_SIM_STATE_MACHINE_OK=yes` |
| `REFUSED: a simulation is already running` or `channel 131 is not empty` | someone is using it: ask first, never stop a process you did not start. The channel can be busy with no Gazebo running: a waiting script that still holds a Nav2 client keeps it busy until that script ends (2026-12-24) |
| `REFUSED: the real arm answers on the network` or `an rm_driver process is running` | the real arm is in use: wait |
| `REFUSED: no simulation is running` | start hands-on first |
| `FAILED START 1 of 3` | nothing: a ROS 2 reply was lost while starting and the test is trying again (`bench/nodes/sim_start.py`, T0.25o). The log of the failed try is kept beside the normal one. Only the start is retried, never a run that has a goal. A test of your own gets the same by starting the sim with `sim_start.start` |
| `WARNING: ROS domain N has a held Fast DDS port lock` | only a warning, it is not proven to stop a start. If starts keep failing, use another ROS domain |
| `SKIP: no ...` | that build, link or weight is missing: section 3 |
| `the arm never reached its start pose` | the start pose touches a wall: another `--start`, or merge T1.18 |
| `no target seen` | the camera does not see the box from the start pose: another `--box` or `--start` |
| `the glasses program picked nothing` | SAM 3 found no box near the gaze: read the `aria_segmentation_client` lines in `robot_sim_perception_nodes.log` |
| `a node died: ['anygrasp_detection_node.py']`, and the node log says `failed to collect MAC addresses from ifconfig` | AnyGrasp's licence check cannot find `ifconfig`. A script, cron job or `env -i` often has a short `PATH`: add `/usr/sbin` to it. Check with `command -v ifconfig` |
| another `a node died`, or `models not ready` | read `robot_sim_perception_nodes.log` in the log folder |

## 8. What it does not show

- **Grip force and slip.** The fingers do not move. A close holds the box if it is between the pads, by its true pose.
- **The real arm.** Speed, sag, cables and joint errors are missing. A pass is not permission to run on the robot.
- **Simple mode's own success message.** It says "Object grasped successfully" without checking. Trust `RESULT`.
- **Exact frame sizes.** They come from photos until Sherman tapes them ("Differences from the real robot" in the README).
- **The glasses are ideal.** The gaze is the true centre of the box: no eye-tracking error, head movement, blur or delay.
- **Driving.** The robot already stands at the table. Nothing tests parking or the hand-over from Nav2.
- **Missing, not built:** speech recognition, the arm driver's own e-stop (the state machine does
  listen to the stop topics, but there is no `rm_driver` here to stop the arm), other objects than 6 x 6 x 10 cm boxes, and `/scan` or Nav2 inside hands-on.

## 9. Known results

As of 2026-12-25, simulation only. Update this list when it changes.

- `dev` as committed has never lifted the box: the elbow meets the safety wall at 0.15 m in SELECTING (0 of 29 runs by 2026-12-24).
  On 2026-12-25 one run for the blue box, 16 cm to the side, reached EXECUTING and closed before the pads reached the box.
- With T1.63 (PR 148) merged and T1.18's wall change, single runs have lifted it, for example box 0.43 m from the look pose. No setup is reliable yet:
  the best was 2 of 6.
- Offline, 53 recorded AnyGrasp grasps: 30 were out of reach, 15 needed joint 3 past its limit and 8 were reachable.
- Glasses hand-over: the wrist camera followed the right box for both colours, one run (2026-12-25,
  [record](bench-runs/2026-12-25-pluto-t0.25l-sim-glasses.txt)). A whole grasp with
  `state-machine --glasses`, one run per box: the right box was picked both times, neither was lifted (2026-12-25,
  [record](bench-runs/2026-12-25-labbox-t0.25f-glasses-whole-grasp.txt)).
- Records: [`approach-trial`](bench-runs/2026-12-24-labbox-t0.25j-approach-trial.txt) (start here, it has a summary for Dion),
  [`overnight`](bench-runs/2026-12-24-labbox-t0.25j-overnight.txt),
  [`try-your-own-code`](bench-runs/2026-12-24-labbox-t0.25j-try-your-own-code.txt).

## 10. Where things are, and changing them

| To change | Edit | Then |
|---|---|---|
| Table and box | `nav/robot_sim/worlds/grasp.sdf`. The box size is repeated in `sim_config.yaml` `gripper_standin` | `./bench/robot_sim.sh grasp` |
| Glasses position, second box, colours | `nav/robot_sim/config/sim_config.yaml` `glasses`. Pictures in `worlds/grasp_textures/` | `./bench/robot_sim.sh glasses` |
| Gripper opening, pad size | `sim_config.yaml` `gripper_standin` | same as the table |
| Wrist camera lens and rate, arm position | `sim_config.yaml` `wrist_camera`, `arm` | same as the table |
| What starts, and with which options | `nav/robot_sim/launch/robot_sim.launch.py`, `sim_paths.py` | |
| The grasp run and its options | `bench/nodes/test_robot_sim_state_machine.py`, `sim_grasp_options.py` | |
| Starting SAM 3, the clients and AnyGrasp | `bench/nodes/test_robot_sim_perception.py`, class `Perception` | |
| Guards and commands | `bench/robot_sim.sh` | ask Sherman first |

Offline tests: `python3 bench/test_robot_sim_grasp.py` and `python3 bench/test_robot_sim_glasses.py`, both part of
`./bench/run.sh quick`. New topic names need `python3 bench/contracts.py snapshot`.

Under `grasp/`, the simulator needs only two optional arguments of `grasp_state_machine.launch.py`: `use_sim_time` (default
false) and `params_file` (default empty). Keep them when you change that launch file. On the robot they do nothing.

## Changelog

| Date | Who | What |
|---|---|---|
| 2026-12-28 | Claude Sonnet 5.6 + Sherman | Hung simulator starts are retried, and the two new messages (T0.25o). |
| 2026-12-25 | Claude Opus 5.6 + Sherman | Whole grasp with `--glasses` run, and the `ifconfig` error (T0.25f). |
| 2026-12-25 | Claude Opus 5.6 + Sherman | Glasses check result, and why channel 131 can be busy with no simulation (T0.25l). |
| 2026-12-24 | Claude Opus 5.6 + Sherman | Created from the "Test your own grasp code" section of `nav/robot_sim/README.md` (T0.25j), plus how the simulation works and the glasses hand-over (T0.25l). |
