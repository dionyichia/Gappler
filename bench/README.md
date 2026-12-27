# `bench/` — offline regression bench

> **Status 2026-09-12:** tiers 0–1 and preflight work on the Mac and on the lab box; Tier 2
> (build) and four Tier 3 scripts run on the box; a fifth, `nav_nodes.sh`, is written but not yet run. Latest results, known gaps and the next work are in
> [`docs/TESTBENCH_PLAN.md`](../docs/TESTBENCH_PLAN.md) → "▶ Start here"; raw results
> in [`docs/bench-runs/`](../docs/bench-runs/). Read its §3 (safety) before running
> anything on the lab machine.

A safety net for refactoring this repo **without** the robot, the glasses, ROS,
or any Python dependencies. Runs on a laptop in about a second.

```bash
./bench/run.sh              # every level this machine can run (L0-L4), then a summary table
./bench/run.sh quick        # L0-L2 only: skips the ~30 min build on the lab box
./bench/run.sh preflight    # L2 only: environment + hardware
./bench/run.sh report       # inventory of every contract, plus orphan analysis
./bench/run.sh --no-skips   # also fail if any of L0-L4 is SKIPPED (the CI `full` job)
python3 bench/contracts.py snapshot   # re-baseline after a deliberate change
```

Python 3.8+, stdlib only. Nothing to install.

Shared-geometry wiring checks are stdlib-only. The separate runtime geometry
checks use the existing PyYAML dependency of `gappler_common`; without it they
report SKIPPED (and `--no-skips` fails). Run individually with
`python3 bench/test_geometry.py --wiring` or `--runtime`. Mounts in
`shared/global_config.yaml` use JSON flow mappings so the stdlib contract scanner
can inspect the same source without importing ROS or executing launch code.
`python3 bench/test_geometry.py --camera-model` expands the installed Intel D455
model and checks mount offsets/no nominal sensor joints; it needs ROS/xacro and
PyYAML, otherwise reports SKIPPED. It opens no camera and launches no hardware.

### Levels (renamed 2026-09-19)

`run.sh` runs these in order. A level that this machine cannot run is reported as SKIPPED, never
as a pass, and skipped levels do not fail the run. With `--no-skips`, a skipped L0-L4 fails the run.
L5-L6 may always skip.

| Level | Name | What it checks | Runs on | Was |
|---|---|---|---|---|
| L0 | Static checks | code parses, imports and launch file names resolve (`static.py`). Also the memory graph's stdlib unit tests (`memory_graph/tests/test_anchor_object_graph.py`, since 2026-10-05). With `.venv`, all memory graph tests including the real open_clip model (`memory_graph_tests.sh`, since 2026-10-07) | any machine | Tier 0-1 |
| L1 | Contracts | no topic, frame or parameter name moved since the snapshot (`contracts.py`) | any machine | Tier 0-1 |
| L2 | Lab box check | preflight: can this machine run L3-L4? Does not look at the robot (`preflight.py`) | any machine | preflight |
| L3 | Build | colcon build of the arm and nav code (`build.sh` at the repo root) | ROS 2 Humble | Tier 2 |
| L4 | Simulation | simulated arm, e-stop, state machine, nav nodes vs mock Nav2, AnyGrasp env | ROS 2 Humble + L3 | Tier 3 |
| L5 | Robot check | preflight `--hardware`: do the arm, wrist camera, LiDAR and glasses answer? Gates L6 | the lab box | new 2026-09-21 |
| L6 | Hardware | the real arm test | a person with the e-stop, never automated | Tier 4 |

L3-L4 run when L2 finds ROS 2 Humble. L4 runs only if the arm build in L3 passed. Older docs and
`docs/bench-runs/` use the Tier names.

**L5 and L6 are not needed to merge.** A PR into `dev` or `main` needs L0-L4 green (into `main`,
with none of L0-L4 skipped). L5 and L6 are for when a change is ready to try on the robot.

**L5 gates L6 the way L2 gates L3-L4** (since 2026-09-21). L2 checks only the machine, because an
unplugged robot does not stop a build or a simulation. L5 checks the robot:

- the arm does not answer on the network: L5 SKIPPED, L6 SKIPPED. The run stays green.
- the arm answers but something else is missing (camera, LiDAR, glasses): L5 FAIL, L6 SKIPPED.
- everything answers: L5 PASS, and L6 is ready for a person with the e-stop.

At the robot, `./bench/run.sh robot` runs L5 alone.

### On the lab box: tiers 2–3

These need ROS 2 Humble and, except `build.sh`, the overlay it builds. None moves hardware. Each
Tier 3 script sets a private ROS channel (`ROS_DOMAIN_ID`, default 77, overridable with
`BENCH_DOMAIN`; never 0) plus `ROS_LOCALHOST_ONLY=1`, and **refuses to start** if the channel isn't
empty or an `rm_driver` process exists. Exit codes: 0 pass (expected-fails allowed), 1 fail or
refused, 3 skipped — never a pass.

| Script | What it checks | Extra guards |
|---|---|---|
| `../build.sh [nav]` | At the repo root since 2026-09-21 (the real build, not only a test). colcon build of `arm/` + `grasp/` or, with `nav`, `nav/`, vendor included, into this checkout, with `--symlink-install`. `nav` first does the Livox prep: copies `nav/vendor/livox_ros_driver2/package_ROS2.xml` in as the (gitignored) livox `package.xml` if missing, passes the ROS 2 CMake flags, and warns if Livox-SDK2 isn't installed | only `/opt/ros/humble` may be sourced |
| `sim_moveit.sh` | MoveIt plans and executes to both home poses and zero on a `mock_components` arm | installed config must be mock hardware |
| `estop_delivery.sh` | `estop.py` under a pseudo-terminal: do keys `e`/`r`/`s` sent back to back, the Ctrl+C key and SIGINT (5 trials) all deliver? Every case is required since the 2026-09-21 fix | — |
| `state_machine_sim.sh` | `grasp_state_machine` runs a full grasp cycle on the simulated arm; the test plays camera, detector and gripper | mock hardware; preflight's `arm-ping`/`arm-port` must not pass (Dion's exception in `CLAUDE.md`) |
| `nav_nodes.sh` | the five nav nodes (`object_approach_node`, `goal_reached_publisher`, `goto_glasses`, `qos_relay`, `pose_publisher`) from source, against synthetic poses, TF and clouds, and a mock `navigate_to_pose` that records goals. 16 cases, 7 expected-fail (F1 ×3, F5, F2, E1, F4). The F1, F4 and F5 fixes landed 2026-10-05 and 2026-10-07 (T3.8), so those five should now report XPASS. Doesn't need the nav build | channel must be empty **including hidden (action) topics** |
| `velocity_smoother.sh` | T3.4: installed Nav2 smoother plus the owned keyboard node under scripted pseudo-terminals; direction/caps, silence, explicit stop, quit, Ctrl+C, SIGINT, teleop crash and terminal restoration. No base driver | fixed domain 127, localhost only; nodes and hidden topics empty; discovery errors/timeouts refuse |
| `cloud_scan.sh` | T3.5: synthetic PointCloud2, owned QoS relay and installed laser-scan converter; geometry, nearest beam, height/range bounds, invalid/empty input, metadata and relay payload/QoS for all three launch profiles | fixed domain 127 and localhost only, same fail-closed guard as T3.4; no sensors, drivers or navigation controllers |
| `slam_persistence.sh` | T3.5: installed synthetic scan/TF mapping, graph/image saving, fresh-process reload and localization against biased odometry; missing-load reply and corrupt-load abort recorded, not safe rejection | domain 127/localhost, same guard; private topics/TF, no hardware or Nav2 controller |
| `memory_graph_tests.sh [PYTHON]` | every test in `memory_graph/tests`, including `test_clip_encoder.py`, which loads open_clip ViT-B-32 and checks it for upstream's four uses of CLIP: object features, matching, task relevance from text, and scoring a whole photo. Default env: `.venv`. Needs no ROS. One skipped test makes the step SKIPPED. None is skipped by design since 2026-10-07, when the feature merge test was written (T6.4c). The step still reports SKIPPED where open_clip or the weights are missing. Weights: `.venv/bin/python -m memory_graph.clip_encoder` | nothing to isolate: no ROS, no network |
| `anygrasp_env.sh [PYTHON]` | every AnyGrasp dependency imports in that env, then the SDK demo runs with our licence and checkpoint. Default env: `grasp/anygrasp_venv/.venv`, built by `./grasp/anygrasp_venv/build_anygrasp_venv.sh` | GPU only, no ROS |
| `anygrasp_replay.sh` | a recorded wrist-camera bag (`WRIST_CAMERA_BAG`, default `assets/recordings/wrist_camera`, made by `grasp/tools/record_wrist_camera.sh`) through the segmentation service, the grasp segmentation client (T2.1, default prompt "box") and `anygrasp_detection_node`, with `/pipeline_state` played as EXECUTING then IDLE. 2 controls (a mask with a centroid, candidates) and the A1 gate case, expected-fail. SKIPPED with no recording | channel must be empty **including hidden topics**. No camera, no state machine |
| `segmentation_service.sh` | the segmentation service (`shared_services/segmentation/segmentation_service.py`, T2.1) with the real SAM 3, on one frame of the recorded wrist-camera bag read straight from the file. Calls: image only, image with depth and camera info, empty prompt, and 8 words at once, with 8 and then 1 word per SAM 3 pass (T6.13). SKIPPED with no recording or no SAM 3 weights | channel must be empty **including hidden topics**. No camera, no arm |
| `robot_sim.sh glasses` | the hand-over to the grasp pipeline: simulated glasses look at a brown, then a blue box, and the real glasses client, SAM 3 and grasp client must pick that one (T0.25l). [Simulator guide](../docs/SIMULATOR_GUIDE.md) section 5 | Gazebo, the GPU, `.venv` and the SAM 3 and CLIP weights. No AnyGrasp, no state machine |
| `robot_sim.sh state-machine` | your checkout's grasp code in Gazebo with real SAM 3 and AnyGrasp: [simulator guide](../docs/SIMULATOR_GUIDE.md) | Gazebo; needs `GAPPLER_SIM_STATE_MACHINE_OK=yes`, the GPU and the weights |

Tests that encode a CODE_AUDIT finding assert the *intended* behaviour and report **XFAIL** while the
bug is there, **XPASS** once it isn't — then retag the finding.

### T3.4 remote software check

L0 also checks command ownership (`test_command_ownership.py`) and preserves both
T3.4 and existing dev suites (`test_t34_bench_coverage.py`). Ownership assertions
come from source commit `7b01820`; that T3.4 ownership-check scope excludes
T3.5 scan/persistence. The combined runner includes those T3.5 suites separately.

Run `bash bench/velocity_smoother.sh` individually on an idle ROS box; it needs the installed
`nav2_velocity_smoother`, not a new workspace build. It uses only `/t34_probe/keyboard_input`
and `/t34_probe/output`, fixed domain 127 and a recording subscriber. `BENCH_DOMAIN` values
other than 127 are refused. Do not join that domain while the check is running.
The generic domain-77 description above does not apply to this script.

Caps are 0.05 m/s and 0.15 rad/s, smoothing at 20 Hz. Keyboard silence times out after 0.25 s;
the smoother's independent stale-input timeout is 0.25 s. Checks allow at most 0.65 s for
the smoother alone and 1.0 s for keyboard-to-output silence, including ramp-down and scheduling.
These are software output bounds, **not braking times**. A surviving smoother can handle teleop
loss; losing the smoother, controller firmware timeout, network loss and physical stopping are
not established. SIGKILL cannot restore a terminal or publish a final zero.

Logs go to `log/t34-smoother.log` and `log/t34-teleop-*.log`. Capture the runner's output for
measured timings. Its cleanup signals only owned process groups and verifies domain emptiness
after a successful run. L0 also runs stdlib guard and LiDAR launch-wiring tests.
`python3 bench/test_command_ownership.py` pins the teleop defaults and smoother
arguments to the same caps and timeouts, the `keyboard_input → output` remap chain
under `/t34_probe`, and single-publisher ownership of each link.
`python3 bench/test_bench_coverage.py` keeps navigation and shared-service suites
in the runner together, including the union of both L4 lists without duplicates (L0).
`python3 bench/test_t34_launch.py --runtime` constructs the real ROS LiDAR launch without
executing its actions; source an existing nav overlay for that check. No LiDAR is opened.

`python3 bench/test_navigation_launches.py` checks all three owned navigation entry points
for network mutation and returned owned LiDAR includes (L0). With `--runtime`, it constructs
real ROS launch descriptions using temporary source-backed package shares for the candidate
and the existing overlay for external packages. It resolves includes and checks PointCloud2
settings without executing actions. This is not installed-overlay or live-hardware proof.

Run `python3 bench/test_slam_maps.py` for localization map-file prerequisites (L0).
The ROS constructor check in `test_navigation_launches.py --runtime` also verifies
missing-map refusal before hardware actions are constructed; fake files used for
successful construction do not prove deserialization. See
[`T3.5_MAP_PREP.md`](../docs/sherman_docs/t3.5/T3.5_MAP_PREP.md).

`python3 bench/test_slam_fixture.py` checks synthetic room geometry (L0).
`bash bench/slam_persistence.sh` exercises installed SLAM persistence (L4), not
the full candidate launches. An exit-0 valid round trip still reports a known
corrupt-file localizer abort; it does not establish safe hardware readiness.
Details: [`T3.5_SLAM_PERSISTENCE.md`](../docs/sherman_docs/t3.5/T3.5_SLAM_PERSISTENCE.md).

`python3 bench/test_map_saver.py` checks the explicit snapshot tool. The synthetic
SLAM bench additionally tests its actual saving/reload, stale-raster refresh without
prior subscribers, interruption after pause and localization-mode refusal. See
[`T3.5_MAP_SAVING.md`](../docs/sherman_docs/t3.5/T3.5_MAP_SAVING.md). The local PyYAML
validation skip is explicit; box tests exercise it.

`python3 bench/check_installed.py --install-root ~/rcp-Gappler/install_nav`
compares candidate source against the installed overlay, read-only (SHA256 table,
exit 1 on drift/missing). Drift is the expected result until a reviewed candidate
is deployed; it proves the checker works, not that anything is broken. Use it
before any lab session to confirm what the installed launches actually contain.
No installed-overlay proof — it reports the gap.

Run `python3 bench/test_cloud_scan.py` for stdlib fixture/oracle checks (L0) and
`bash bench/cloud_scan.sh` for the isolated ROS conversion bench (L4). The latter reads actual
converter parameters from launch source and uses the relay for the SLAM profiles and the
direct-cloud route for AMCL. Twelve small-fixture cases check bin/range geometry, filtering,
metadata and payload/QoS preservation; no physical TF, live sensor or navigation proof.
Run serially with the keyboard bench because both reserve domain 127. Details:
[`T3.5_CLOUD_SCAN.md`](../docs/sherman_docs/t3.5/T3.5_CLOUD_SCAN.md).

### Changelog

| Date | Who | Change |
|---|---|---|
| 2026-10-06 | OpenCode + Sherman | Added maintained T3.4 isolated controls and LiDAR launch checks; physical acceptance remains separate. |
| 2026-10-07 | OpenCode + Sherman | Added navigation entry-point wiring and source-backed real launch construction checks. |
| 2026-10-07 | OpenCode + Sherman | Added maintained synthetic cloud-to-scan L0/L4 checks for the current SLAM and AMCL profiles. |
| 2026-10-07 | OpenCode + Sherman | Added map-file prerequisites and missing-map refusal before hardware action construction; no graph-load proof. |
| 2026-10-07 | OpenCode + Sherman | Added synthetic installed SLAM persistence L0/L4 checks, keeping corrupt-load abort and physical-proof limits explicit. |
| 2026-10-07 | OpenCode + Sherman | Added owned snapshot tests, stale-raster/pause restoration and repeated-signal cleanup controls. |
| 2026-10-07 | OpenCode + Sherman | Added command-ownership L0 pin and read-only installed-overlay drift check; drift is the expected result until deployment. |
| 2026-10-07 | OpenCode + Sherman | Added T3.4 command-ownership check: teleop defaults, smoother arguments, remap chain and single-publisher gates share one L0 test. |
| 2026-10-13 | OpenCode + Sherman | Combined current dev and navigation bench lists without dropping either side; added an L0 suite-coverage regression check. |

---

## What this is for, and what it is not

**It does not test behaviour.** It cannot: there is no hardware here, and for
much of this system there is no observed behaviour to regress against in the
first place — `docs/archive/RCP_NEW_USER_STARTUP_GUIDE.md` §7 records that the arm has never
been commanded to move, and `ORIENTATION.md` §6 lists four seams that are
commented out. You cannot regression-test something that has never once run.

**It tests the couplings**, which is where this refactor will actually break.
Every seam in this system is a *string*:

| Coupling | Bound by | Fails |
|---|---|---|
| node → node | topic name | silently, at runtime |
| node → TF | frame name | silently, at runtime |
| launch → node | package + executable name | at launch |
| node → config | parameter name | silently, defaults used |
| process → file | absolute path | at startup |

None of these fail at build time. A rename applied to four call sites out of
five compiles, launches, logs nothing, and does nothing. That has already
happened twice in this repo (`ORIENTATION.md` §0b): `dummy_mask_publisher.py`
publishes to `/PLACEHOLDER/sam/mask` while every consumer reads
`/camera/sam/mask`, and `VIDEO_QOS` was redeclared with `depth=1` shadowing the
shared `depth=10`.

So the bench freezes those strings and tells you when one moves.

## Keyed by contract, not by location

The planned refactor moves nearly every file (one folder per node, services
pulled out of nested packages). If the baseline were keyed by file path, every
moved file would show red and the real signal would drown.

So `contracts.py` compares **contracts**, and treats file locations as
informational:

- moving `dummy_mask_publisher.py` to a new package → `info: moved`
- changing the topic it publishes → `REGRESSION`

## What counts as a regression

| Verdict | Condition |
|---|---|
| **REGRESSION** | a topic / frame / param disappeared |
| **REGRESSION** | a topic's message type changed |
| **REGRESSION** | a topic lost a publisher or subscriber |
| **REGRESSION** | a *new* topic appeared with endpoints on only one side — the signature of a partial rename |
| **REGRESSION** | a static TF disappeared |
| **REGRESSION** | the hardcoded-absolute-path count went **up** |
| warning | endpoints were added |
| info | a contract stayed put but its file moved |

If a change was deliberate, re-baseline: `python3 bench/contracts.py snapshot`,
and commit `bench/golden/contracts.json` in the same commit as the change. The
diff on that file is then a readable summary of what your refactor did to the
system's interface — which is worth having in review on its own.

## The safety boundary

`preflight.py` runs everything up to **but not including** commanding the arm. That line is
enforced in the code, not just in a comment: the script never publishes to any `/rm_driver/*_cmd`
topic and never launches `grasp_state_machine` or `launchers/start_camera_arm_grasp.py`, because both home
the arm within seconds of start, unprompted (`ORIENTATION.md` §8.1).

Everything short of that is checked, in two runs. The default run (L2) covers the machine: GPU
and VRAM, RAM, disk, the `PYTHONNOUSERSITE` trap, ROS overlay completeness and the double-source
trap, the venv and AnyGrasp's env (MinkowskiEngine), model weights and AnyGrasp licences.
`--hardware` (L5) covers the robot: NIC addressing, arm ping and port 8080, LiDAR ping,
whether the glasses are plugged in and paired, the RealSense
on USB **and whether it can actually deliver a frame** (two checks since 2026-09-14: the old
single one passed on the USB id alone, so it reported a camera with a dead colour stream as
fine, and would also have passed on the box's Intel Bluetooth adapter), and — when a ROS graph
is already running — node list, camera frame rates, `/joint_states`,
and the two TF links that gate every grasp.

What it deliberately does not and cannot test is listed at the end of every run:

- **arm motion** — homing is unprompted; nothing here launches it
- **grasp execution** — never run end to end; no known-good result to compare against
- **the gripper** — a physical command, out of scope
- **Nav2 driving** — publishing `/goal_pose` moves the base
- **the full pipeline** — severed at `object_recognition_pipeline.py:384`, so there is no
  end-to-end path to test yet

## Skips are not passes

The bench runs in two very different places and says which one it is in. On a laptop, most of
`preflight` cannot run — there is no GPU, no ROS, and no route to `192.168.1.0/24`. Those checks
report **skip with a reason**, never pass, and every run ends with them grouped by cause:

```
COULD NOT BE RUN HERE (26) -- these are unverified, not passing:

  this host has no address on 192.168.1.0/24, so the arm and LiDAR
  cannot be reached from here by definition
      - net/arm-ping
      - net/arm-port
      - net/lidar-ping
```

That distinction is the point. A missing `sam3.pt` on a laptop clone is not a failure; it is a
question that cannot be asked here. Reporting it as red would train people to ignore red.

## The three tools

### `preflight.py` — can this machine run it, and is the hardware there

Eight groups: `host`, `home`, `gpu`, `ros`, `env`, `assets`, `net`, `graph`. The default run is
the first six (L2). `--hardware` runs `net` and `graph` (L5, the robot). Run one group with
`-g net`, or get JSON with `--json`. `--lab` / `--no-lab` override the "is this the lab box?" guess
(Linux + ROS or NVIDIA). `home` names the running user — per-user state is judged for that user
only — and lists every `/home/<other-user>/` path in owned code (the box moved `iot22` → `rcp2026`). Every device address is read out of the repo
(`rm_driver.cpp`, `MID360_config.json`), not copied from the docs, so the checks stay true when the
config changes.

### `contracts.py` — the baseline differ

Extracts, from Python (AST), C++ (regex), launch files (AST), URDF/xacro and
YAML: every topic with its message type and pub/sub endpoints, every TF frame,
every ROS parameter, every static transform, every launch node and remapping,
every hardcoded absolute path, and every constant defined more than once with
differing values.

AST rather than grep for Python because the repo writes
`TOPIC_MASK = "/camera/sam/mask"` and then `create_publisher(Image, TOPIC_MASK, 10)`
— a regex on the call site sees only an identifier.

`report` additionally does **orphan analysis**: topics published with nobody
listening, and subscribed with nobody publishing. That finds live bugs, not just
regressions — it is how `/PLACEHOLDER/sam/mask` surfaces without knowing to look
for it.

### `static.py` — internal consistency, no baseline needed

Ten checks, chosen for the specific ways a folder reorg breaks a ROS workspace:

| Check | Catches |
|---|---|
| `python-syntax` | parse errors |
| `undefined-names` | a name used but never imported — this bug is live on `realman_manip`'s `src/main.py` |
| `internal-imports` | an intra-repo import that no longer resolves |
| `xml-wellformed` | broken `package.xml` / URDF / xacro |
| `launch-packages` | a launch file naming a package that does not exist |
| `package-xml-deps` | a declared dependency that does not exist |
| `launch-executables` | a launch file naming an executable its package does not build |
| `launch-includes` | an included launch file that is not there |
| `install-targets` | `install(PROGRAMS ...)` pointing at a moved script |
| `generated-manifests` | a vendor package whose `package.xml` is generated but whose template is missing |

Findings are split into **code we own** and **vendor code**. Only the former
fails the run; vendor findings are pre-existing conditions of the RealMan /
Echo Plus / Livox drops, reported with `-v`.

## Scope

Vendored trees are excluded wholesale: `open_vins/`, `MinkowskiEngine/`,
`moveit_task_constructor/`, `anygrasp_sdk/`, `src/archive/`, and every build
artefact directory. Ownership is one rule, `is_owned` in `bench/_common.py` (since 2026-09-22): our code is everything except what sits under a folder named `vendor/`. Put third-party code under its subsystem's `vendor/`, and nothing in the bench needs editing when code moves.

## What this bench does not cover

Deliberately out of scope for now, in rough order of value:

1. ~~**Does the C++ compile.**~~ Now `build.sh` on the lab box (arm workspace 22/22;
   `Navigation_Module` not yet built; `build.sh nav` now does the Livox prep).
2. **Does a node behave** — partly built: the simulated-arm, e-stop and state-machine scripts above.
   The nav nodes against a mock `navigate_to_pose` server are written (`nav_nodes.sh`, TESTBENCH_PLAN
   W7) but not yet run on the box.
3. **Replay against real data.** A 30-second rosbag of `/camera/camera/*`,
   `/livox/lidar`, `/aria/audio/prompt` and `/tf` recorded once on the lab
   machine would turn (2) from synthetic into real. Cheap to capture, high value,
   and it makes the bench useful forever afterwards offline.
4. **The rest of hardware smoke.** `preflight.py` already asserts the camera rate
   and the `base_link → camera_color_optical_frame` transform against the values
   in `docs/archive/RCP_NEW_USER_STARTUP_GUIDE.md` §4. Still unchecked, because each needs a
   node launched rather than merely observed: the driver's
   `product_version = RM65-BI` handshake line, and AnyGrasp's
   `Frame 0: selected 5 seed grasps`.
<!-- pipeline test -->
