# START HERE - Sherman's folder

This folder holds Sherman's work on Gappler: session evidence, handoffs, investigation notes,
and bench-run reports. It is one of the per-person folders described in
[`../START_HERE.md`](../START_HERE.md).

**If you are new to the project, do not start here.** Start at
[`../START_HERE.md`](../START_HERE.md) for the reading order, then
[`../ORIENTATION.md`](../ORIENTATION.md) for what the system actually is.
Those are the shared reference. This folder does not repeat them, it links to them.

## Shared source of truth

The following Dion-owned documents are authoritative for team task status, priorities, schedules,
and system contracts:

- [`../PROJECT_PLAN.md`](../PROJECT_PLAN.md) — task tree, dependencies, owners,
  and milestone dates.
- [`../NEXT_STEPS.md`](../NEXT_STEPS.md) — open work register and decisions.
- [`../ORIENTATION.md`](../ORIENTATION.md) — system facts, network contract,
  and safety constraints.
- [`../TESTBENCH_PLAN.md`](../TESTBENCH_PLAN.md) — lab test evidence and safe
  bench procedures.

This folder records what Sherman observed or did. It does not independently declare a team task
complete. Link a record to the relevant shared task, then ask its owner to incorporate accepted
evidence into the shared documents.

## What is in here

| File | What it is | When to read it |
|---|---|---|
| [`WORK_LOG.md`](WORK_LOG.md) | Chronological index of Sherman's sessions, outcomes, and next actions | At the start or end of every session |
| [`T0.2_SESSION.md`](setup/T0.2_SESSION.md) | Evidence for the T0.2 network-switch proof | When reviewing M0 network evidence |
| [`T0.9_BASE_FOOTPRINT.md`](setup/T0.9_BASE_FOOTPRINT.md) | Reported base identity and pending footprint-measurement record | Before measuring or changing the navigation footprint |
| [`T0.5_FRESH_CLONE.md`](setup/T0.5_FRESH_CLONE.md) | Fresh Mac clone and safe-bench evidence | When reviewing M0 portability acceptance |
| [`T0.1_D455_VALIDATION.md`](setup/T0.1_D455_VALIDATION.md) | D455 USB 3 link and ROS-driver stream evidence | When reviewing M0 camera acceptance |
| [`T1.2_SAFETY_FIXES.md`](setup/T1.2_SAFETY_FIXES.md) | B1 launcher wording + I1 double-launch deletion evidence | When reviewing M1 pre-power safety |
| [`T1.3_HOME_POSE.md`](setup/T1.3_HOME_POSE.md) | Final T1.3 sim verdicts; original row retained; replacement pose still owed | When reviewing the arm home pose |
| [`T1.4_PHYSICAL_SETUP.md`](setup/T1.4_PHYSICAL_SETUP.md) | T1.4 physical visit and no-motion power-on verdict; cell and motion checks remain downstream | Before the attended T1.6 session |
| [`T1.18_DRIVING_POSE.md`](setup/T1.18_DRIVING_POSE.md) | Arm poses for driving and for the look after parking, why F is recommended, how the search was done, and the MoveIt wall and post change. F is final, not for the real arm until it is taped | Before choosing the driving pose |
| [`T1.18_LOOK_POSE.md`](setup/T1.18_LOOK_POSE.md) | How the arm should look at an object after parking: literature, comparison, and proposed changes to T1.63 | Before changing the look pose or the approach |
| [`T3.4_BASE_BRINGUP.md`](t3.4/T3.4_BASE_BRINGUP.md) | T3.4 DONE for attended keyboard/LiDAR scope, verified process shutdown and explicit unmeasured safety/calibration residuals | Before planning T3.5 or reviewing base evidence |
| [`T3.4_REMOTE_CHECKS.md`](t3.4/T3.4_REMOTE_CHECKS.md) | Maintained isolated keyboard/smoother tests, LiDAR-only launch and gated attended handoff | Re-running remote T3.4 checks |
| [`T3.5_LAUNCH_PREP.md`](t3.5/T3.5_LAUNCH_PREP.md) | Network-preserving SLAM launch preparation and shared PointCloud2 includes; source-only verification | Before T3.5 mapping/localization setup |
| [`T3.5_CLOUD_SCAN.md`](t3.5/T3.5_CLOUD_SCAN.md) | Synthetic point-cloud geometry/filtering and scan checks for all current launch profiles | Re-running remote T3.5 scan-pipeline checks |
| [`T3.5_MAP_PREP.md`](t3.5/T3.5_MAP_PREP.md) | Map audit, SLAM baseline direction and source-only missing-graph startup gate | Before save/reload preparation |
| [`T3.5_SLAM_PERSISTENCE.md`](t3.5/T3.5_SLAM_PERSISTENCE.md) | Installed synthetic graph/image saving and restart localization; corrupt-load abort documented | Before implementing the saving/readiness procedure |
| [`T3.5_MAP_SAVING.md`](t3.5/T3.5_MAP_SAVING.md) | Explicit non-overwriting graph/image snapshot tool and operator handoff | Saving current-session maps after attended mapping |
| [`T3.5_FASTLIVO_REPLAY.md`](t3.5/T3.5_FASTLIVO_REPLAY.md) | T3.5 FAST-LIVO2 record: isolated build, verified public-data replay and four findings (remap fix, republisher bypass, LIO heartbeats, mapper teardown crash) | Before T3.5a close-out or any FAST-LIVO2 source patch |
| [`T3.5_MANUAL_CONTROL.md`](t3.5/T3.5_MANUAL_CONTROL.md) | Minimal manual-control runbook: T1-T6 terminals, command-path ownership checks, record sheet and gates; unvalidated | Before attended keyboard-driving session |
| [`T0.25a_SIM_FINDINGS.md`](t0.25a/T0.25a_SIM_FINDINGS.md) | What the simulator showed about SLAM, Nav2 settings and door stalls | Before changing Nav2 settings |
| [`nav/robot_sim/README.md`](../../nav/robot_sim/README.md) | How to run the simulated robot, its options and limits | Before starting the simulator |
| [`T3.5h_DESKEW.md`](t3.5/T3.5h_DESKEW.md) | Gyro deskew for the `/scan` path: method, 3-bag results, how to turn it on; stays off | Before turning deskew on or turning faster than 0.6 rad/s |
| [`T5.2_D455_MOUNT.md`](t5/T5.2_D455_MOUNT.md) | Reported D455 mount design and remaining fabrication evidence | Before fabricating the camera mount |

The shared, unvalidated T1.5 procedure is in [`../ARM_BRINGUP.md`](../ARM_BRINGUP.md). This
personal folder holds Sherman's session evidence, not a second copy of the operating procedure.

## Recording work

1. Create or extend one focused record per task or investigation, named `T<id>_TOPIC.md`.
2. Append a short entry to `WORK_LOG.md` with the date, record link, verified outcome, and next
   action.
3. Cite the relevant shared-plan task and retain raw command output when it is important evidence.
4. Do not duplicate or edit Dion's task status. Send the evidence link to the shared-doc owner.

## Rules this folder follows

From [`../START_HERE.md`](../START_HERE.md) and the root `CLAUDE.md`:

1. **Write here, not in someone else's folder.** If something in `../` is wrong or
   incomplete, the correction is written here, citing the file and section, and the owner is told.
2. **Tag where a claim came from.** `[code]` means it was read from the source at the cited line.
   `[reported]` means a person said it, and the doc names who and when. `[inferred]` means it is
   reasoning rather than fact. `[unverified]` means a static finding nobody has confirmed at the
   machine yet. If you verify something, retag it and say how. If it turns out wrong, delete it.
3. **Cite `file.py:123`** for anything specific. Line numbers drift. If one is wrong, fix it rather
   than deleting the claim.
4. **Every document keeps a changelog** at the bottom, appended to on any substantive edit.
5. **Plain language.** Readers include people who are new to code. Main point first, jargon
   explained the first time it appears.

## Changelog

| Date | Who | Change |
|---|---|---|
| 2026-09-16 | OpenCode (GPT-5.6 Terra) + Sherman | Folder created. Added `T0.2_SESSION.md`. |
| 2026-09-16 | OpenCode (GPT-5.6 Terra) + Sherman | Added shared-source-of-truth rules and `WORK_LOG.md`. |
| 2026-09-16 | OpenCode (GPT-5.6 Terra) + Sherman | Added the T0.9 base-identification and footprint record. |
| 2026-09-21 | OpenCode (GPT-5.6 Terra) + Sherman | Added T0.5 fresh-clone bench evidence. |
| 2026-09-22 | OpenCode (Muse Spark) + Sherman | Pointed T1.3 at the final verdict: original row retained, replacement pose still owed. |
| 2026-09-22 | OpenCode (Muse Spark) + Sherman | Added T1.4 measurement-plan pointer; robot-side sheet now, cell half blocked. |
| 2026-09-23 | OpenCode + Sherman | Linked the draft T1.5 no-motion arm bring-up procedure; T1.5 and T1.6 remain open. |
| 2026-09-23 | OpenCode + Sherman | Pointed at the shared draft in ../ARM_BRINGUP.md; no personal procedure copy remains. |
| 2026-09-23 | OpenCode + Sherman | Updated the T1.4 pointer after its visit verdict was merged into dev (PR #22). |
| 2026-10-06 | OpenCode + Sherman | Indexed T3.4 partial bring-up evidence; keyboard driving and physical stopping remain unproven. |
| 2026-10-06 | OpenCode + Sherman | Indexed maintained T3.4 remote controls checks and attended acceptance outline. |
| 2026-10-07 | OpenCode + Sherman | Indexed T3.5 launch preparation and its undeployed/source-only verification limits. |
| 2026-10-07 | OpenCode + Sherman | Indexed the maintained synthetic point-cloud to laser-scan bench. |
| 2026-10-07 | OpenCode + Sherman | Indexed map audit and source-only missing-graph startup gate. |
| 2026-10-07 | OpenCode + Sherman | Indexed synthetic SLAM persistence and its unresolved corrupt-file/readiness limits. |
| 2026-10-07 | OpenCode + Sherman | Indexed explicit map snapshots and tested pause/interruption handling. |
| 2026-10-07 | OpenCode + Sherman | Indexed minimal manual-control runbook (unvalidated procedure, no hardware run). |
| 2026-10-13 | OpenCode + Sherman | Updated T3.4 index after attended driving/LiDAR and verified shutdown close-out; measured braking/watchdog/calibration remain unproven. |
| 2026-12-23 | Claude + Sherman | Indexed the T3.5h deskew record. |
| 2026-12-24 | Claude + Sherman | T1.18 index row: pose F is final, wall and post change on a branch. |
| 2026-12-25 | Claude + Sherman | Added the T1.18 look pose research. |
