# robot_sim: the simulated Gappler robot

A Gazebo Fortress (robot simulator) model of the base, LiDAR, base camera and, on request, the arm and
wrist camera. It lets you test SLAM, Nav2 and MoveIt with the real robot switched off. A pass here means
"allowed to try on the robot with the e-stop", never "safe".

Tasks: T0.25a (base and Nav2), T0.25g (fastlivo mode), T0.25c (HDB flat), T0.25i (base camera), T0.25b (arm
and wrist camera), T0.25j (grasping), T0.25l (glasses and hand-over). Status and limits are in [`docs/task-log.html`](../../docs/task-log.html).

## Run the tests

Needs ROS 2 Humble and Gazebo Fortress. From the repository root:

```bash
./build.sh nav && ./build.sh arm      # the arm build is only needed for the arm tests
./bench/robot_sim.sh                  # all eleven tests, one after another
./bench/robot_sim.sh nav2 doorway     # only the Nav2 test, in one world
```

It uses ROS domain 131 on this machine only, and refuses to start beside another simulation.
Exit 0 is a pass, 1 a failure or refusal, 3 a skip.

**Known failure:** with wheel odometry, Nav2 in `hdb5` often stops at a bedroom door (0 of 3 on 2026-12-22, and 7 of 12 drives arrived on 2026-12-23 and 24).
T3.10 is working on it. The bench Nav2 test drives `hdb5` with `odom_source:=fastlivo` and the FAST-LIVO2 stand-in instead, as the real
robot gets its position from FAST-LIVO2, so a green test does not mean this is fixed.

## Test your own grasp code

The full guide is [`docs/SIMULATOR_GUIDE.md`](../../docs/SIMULATOR_GUIDE.md): how the simulation works, what is real in it and
what is not, how to run your checkout's grasp code or your own node in it, and how to read the result.

```bash
./bench/robot_sim.sh glasses                                        # hand-over only: is the right box picked?
GAPPLER_SIM_STATE_MACHINE_OK=yes ./bench/robot_sim.sh state-machine # a whole grasp
```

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
| `world` | `room` | `room`, `pillars`, `doorway`, `hdb5` (five-room HDB flat), `homes/<name>` ([unseen homes](worlds/homes/README.md)) or `grasp` (table and box, needs `arm:=true`) |
| `slam` | `false` | also run the real `slam_mapping.launch.py` on the simulated LiDAR |
| `nav2` | `false` | also start Nav2, needs `slam:=true` |
| `odom_source` | `wheel` | `fastlivo` publishes Livox CustomMsg and takes the pose through `fastlivo_odom_bridge` |
| `arm` | `false` | add the RM65 arm, MoveIt and the wrist camera |
| `self_filter` | `false` | cut the robot's own shape out of `/scan` instead of everything nearer than `scan_range_min_m` (T3.12) |
| `gui` | `false` | open the Gazebo and RViz windows (needs a desktop) |
| `glasses` | empty | `world:=grasp` only: `brown` or `blue` adds a second box and simulated glasses looking at that box |
| `box_distance_m` | empty | `world:=grasp` only: box centre ahead of the arm's base, table moved along |

It opens no window unless you add `gui:=true`. Maps go to a simulation-only folder, so the real lab map is never overwritten.

## Where things are

| Path | What it holds |
|---|---|
| `config/sim_config.yaml` | sizes, masses, sensor rates, start positions |
| `../../shared/global_config.yaml` | mount positions, shared with the real robot |
| `scripts/flat_world.py` | generates `worlds/hdb5.sdf`. Edit this, not the world file |
| `scripts/homes.py` | generates the unseen test homes in `worlds/homes/`. [Read their rules first](worlds/homes/README.md) |
| `launch/self_filter.launch.py` | LiDAR self-filter, uses the sizes above. [How it works](../../docs/sherman_docs/t3.12/T3.12_SELF_FILTER.md) |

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
