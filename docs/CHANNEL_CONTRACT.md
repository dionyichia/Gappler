# CHANNEL CONTRACT

> **Paths moved 2026-09-21 (reorg).** Many cites below use the old layout (`src/`, `ros2_robot_ws/`,
> `Navigation_Module/`). Look up the new path in [`NEXT_STEPS.md`](NEXT_STEPS.md) §2.15,
> "Where things moved". Line numbers inside moved files did not change with the move.


**What this is.** The one place that says which subsystem owns which message channel, and what
passes between subsystems. It is task `T0.7` in [`PROJECT_PLAN.md`](PROJECT_PLAN.md), settled by
Dion on 2026-09-20.

**Who this is for.** Dion, Zongzhe and Sherman. If you are about to rename a topic, change a message
type, change a frame, or add a channel that another subsystem reads, this file says whether that is
yours to change and who you have to tell.

**This file is the single source.** [`ORIENTATION.md`](ORIENTATION.md) §5, `PROJECT_PLAN` §3.5,
[`task-log.html`](task-log.html) and [`wiring-map.html`](wiring-map.html) used to carry
their own copies of the handover list. They now point here.

**Provenance tags** are the same as the rest of `docs/`: `[code]` read from source, `[reported]` a
person said it, `[inferred]` reasoning, `[unverified]` static finding not confirmed at the machine.
Nothing in this file has been checked on the robot.

---

## 1. The four subsystems and who owns them

| Subsystem | What it is | Lives in | Owner |
|---|---|---|---|
| **Aria** | The glasses: voice, gaze, images, pose | `src/services/` | Dion |
| **Grasp** | Segmentation and grasp prediction: SAM 3, AnyGrasp | `ros2_robot_ws/src/rm_mtc/src/perception/`, `src/services/object_recognition/` | Dion |
| **Bot** | The RM65 arm: driver, MoveIt, the grasp state machine, the orchestrator, the e-stop | `ros2_robot_ws/` | Dion |
| **Nav** | The mobile base: LiDAR, SLAM, Nav2, the bridge nodes, later the memory graph | `Navigation_Module/` | Split, see below |

**Nav has two owners, and the line between them is the goal.** Sherman owns everything that gets the
robot to a commanded point. Zongzhe owns everything that decides which point.

| | Sherman: motion and sensing | Zongzhe: goals and algorithms |
|---|---|---|
| Owns | Base driver, Livox, `qos_relay.py`, SLAM and Nav2 configuration and parameters, the static transforms, mapping and localisation, the base camera driver, the pose-source and FAST-LIVO2 study, `/cmd_vel`, the Nav2 `navigate_to_pose` server | The memory graph, goal ordering, the node that emits drive goals, the graph query service, `object_approach_node.py` and `goal_reached_publisher.py` |

This replaces the old three streams named after people's subsystems. The streams are kinds of work,
not subsystems: **arm and perception** (Dion), **algorithms and graph** (Zongzhe), **platform and
experiments** (Sherman).

---

## 2. Rules

1. **One owner per channel.** The owner is whoever owns the publishing side. Changing a channel's
   name, message type, frame or meaning is the owner's call, and the owner tells the consumers
   before it lands.
2. **One publisher per channel.** Two publishers on one topic is a defect, not a feature. Three
   exist today and are marked below.
3. **One client per action server.** Two clients on `navigate_to_pose` is `CODE_AUDIT` E5.
4. **Every handover states its QoS.** ROS silently drops messages when a publisher and a subscriber
   disagree about delivery settings. Unless a row says otherwise, a handover is `RELIABLE`, depth
   10, which is the ROS 2 default `[code]`. Image and point-cloud channels are `BEST_EFFORT`.
5. **Run the bench before and after any change here.** `./bench/run.sh` fails when a name in this
   contract moves. Re-baseline deliberately with `python3 bench/contracts.py snapshot`.
6. **Names change in one pass, not opportunistically.** Today's names are frozen here. The target
   names are in §7. See [`NEXT_STEPS.md`](NEXT_STEPS.md) §2.4.

---

## 3. Handover points, in the code today

These cross a subsystem boundary. They are the contract.

| # | Channel | Type and frame | From | To | Owner | State |
|---|---|---|---|---|---|---|
| H1 | `/aria/audio/prompt` | `String`, the object word | Aria, `audio_streaming_pipeline.py:49` | Nav, `object_approach_node.py:80` and `goto_glasses.py:59` | Dion | works. Two nav consumers race for Nav2 (E5). Segmentation never listens (L1). Becomes one message per finished sentence (A-5, `T2.10`) |
| H2 | `/manipulation/goal_pose` | `PoseStamped`, `base_link` | Grasp, `object_recognition_pipeline.py:501`, inside `_publish_mask_and_centroid`, whose only call (line 420) is commented out | Nav, `object_approach_node.py:74` | Dion | **no live publisher**. The call was already commented out in the inherited code (`2d36a89`, 2026-09-09). Untested end to end, fix with `T7.1`, which writes it from the graph in M7 |
| H3 | `/manipulation/start` | `Bool` | Nav, `object_approach_node.py:97` | Bot, `orchestrator.py:56` | Zongzhe | works. Today it launches a process. Becomes an arm and disarm gate, see B-4 in §6 |
| H4 | `/goal_pose` | `PoseStamped`, `map` | Nav, `object_approach_node.py:90` | Nav2, via `goal_reached_publisher.py:29` | Zongzhe | works. Becomes a handover when the explorer (T7.5c, core since 2026-10-27) sends exploration goals, if T7.5a chooses this topic over the NavigateToPose action |
| H5 | `/object_centroid_2d` | `PointStamped`, but x = pixel column, y = pixel row, z = depth in metres | Grasp, `grasp_segmentation_client.py` only (since 2026-10-08, `T2.1`). `object_recognition_pipeline.py:192` creates a publisher but its call site stays commented out. Stand-ins `dummy_mask_publisher.py` and the parked `grasp/tools/sam3_ros_node.py` are never run alongside | Bot, `grasp_state_machine.cpp:146` | Dion | works on the replay bench. One live publisher. Rename pending, §7 |
| H5a | `/grasp/target` | `segmentation_interfaces/Target`: the prompt, plus an optional reference crop | Aria, `aria_segmentation_client.py` | Grasp, `grasp_segmentation_client.py`. Aria, `object_recognition_pipeline.py` (replay view of the same matcher, since `T8.5`) | Dion | new 2026-10-08 (`T2.1`). An empty prompt stops segmentation. Since `T8.9a` (2026-10-24): each word sends an empty Target at once (clears the old target, so the grasp request cannot catch a last centroid of the old object), then one Target after the gaze pick, with the word, the crop and the mask of the object under the gaze. No pick, no second Target. The reference is the mask's box plus `crop_margin_px` (20, global_config.yaml). The grasp client embeds it with CLIP and takes the wrist mask that `cross_camera_mask_match_rule.py` picks (cutoff 0.56, a tie within 0.01 refused). None passes: no mask, the arm waits. A Target without a reference: the grasp client waits. Box replay: 600 of 602 centroids on the target. The 2 wrong ones came from a wrong reference (gaze on the mat), which `T2.24` is to refuse (`bench-runs/2026-10-24-labbox-t8.9a-grasp-matches-reference.txt`) |
| H5b | `/segmentation/segment` (service) | `segmentation_interfaces/Segment` request/reply | Shared services, `segmentation_service.py`, one per channel (it refuses to start twice) | Grasp, `grasp_segmentation_client.py`. Aria, `aria_segmentation_client.py` after `T2.2`. The live memory graph through `memory_graph/segmentation_service_client.py` once `T7.2` runs it. Nav later | Dion | new 2026-10-08 (`T2.1`). PASS on the box with the real SAM 3. Takes a list of words since `T6.13`, each detection says which word it answers. PASS on the box 2026-12-27 |
| H6 | `/grasp_candidates` | `GraspCandidateArray` | Grasp, `anygrasp_detection_node.py:81`. The second publisher, the tracker `anygrasp_node.py`, is parked in `grasp/tools/to-delete-after-anygrasp-is-up/` (`T1.10`, 2026-10-13) | Bot, `grasp_state_machine.cpp:142` | Dion | works, one publisher. Each pose is in `camera_color_optical_frame` with `grasp_frame`'s axes (approach along -z, fingers close along y) and its position where the fingertips go (`anygrasp_to_grasp_frame.py`, T1.17, PR #82 and #83). Reached the real arm 2026-10-14 (T1.17 step 7d). `width` is AnyGrasp's wanted opening, the state machine does not read it |
| H7 | `/pipeline_state` | `String`: `IDLE`, `SELECTING`, `EXECUTING`, `STOPPED` (after E or S until R, T1.38) | Bot, `grasp_state_machine.cpp:156` | Grasp, `anygrasp_detection_node.py:65`, `anygrasp_node.py:55`, `grasp_viz.py:61` | Dion | works. The gate that reads it is inverted, see G-4 in §6 |
| H8 | `/camera/camera/color/image_raw`, `/camera/camera/aligned_depth_to_color/image_raw`, `/camera/camera/color/camera_info` | `Image`, `Image`, `CameraInfo`. `BEST_EFFORT` | Wrist RealSense driver | Grasp, 5 nodes. Bot, `grasp_state_machine.cpp:138` | Dion | the wrist D435i is faulty. Replacement decided, T-3 in §6 |
| H9 | `/manipulation/done` | `Empty` | Bot, `grasp_state_machine.cpp` `holdUntilRelease()`, at the return pose, before release (`T1.14`, branch `t1.14-multi-grasp-loop`) | Nav, `object_approach_node.py:93` | Dion | built 2026-10-13 `[code]`, sim run owed. Closes F1 once merged |
| H10 | `/manipulator/release` | `Bool` | Aria, `audio_streaming_pipeline.py` (`T2.6`, 2026-10-13) | Nav, `object_approach_node.py:86`. Bot, `orchestrator.py:65` | Dion | live, ungated (see A-1 in §6). The state machine acts on `true` from the gripper closing until it opens, and ignores it otherwise (`T1.14`, branch `t1.14-multi-grasp-loop`) |
| H10a | `/manipulator/grasp_request` | `Empty` | Aria, `aria_segmentation_client.py`, right after each Target it sends: one per object word whose gaze pick worked, a repeat too, never on the stop word (`T2.6`, 2026-10-13, after the pick since `T8.9a`). By hand still works: `ros2 topic pub --once` | Bot, `grasp_state_machine.cpp:156` | Dion | new 2026-10-13 (`T1.25`). Opens the trigger gate: centroids count only from a request until EXECUTING takes its snapshot. A request lapses after `grasp_request_timeout_s` (10 s) with no centroid, and is refused outside IDLE. Simulated arm PASS, `bench-runs/2026-10-13-labbox-t1.25-grasp-request-gate.txt` |
| H11 | `/aria/eye_tracking/gaze_estimate` | `PointStamped`, stamped with the eye frame's capture time on the glasses clock (`T2.19`) | Aria, `image_streaming_pipeline.py:155` | Aria, `aria_segmentation_client.py`. The recognition pipeline stopped reading it in `T8.5` | Dion | switched off. M2 and M8 need it, `T2.2`. Was `Point` until `T2.19`. The glasses images (`/aria/rgb_camera/*`, `/aria/eye_tracking/raw`) carry the same capture-time stamps |
| H12 | `/aria/rgb_camera/undistorted` | `CompressedImage`, `BEST_EFFORT` | Aria, `image_streaming_pipeline.py:85` | Nav, `aria_image_relay.py:27`, which decompresses to `/aria/rgb_camera/view` for viewing | Dion | switched off. The relay is kept, see A-4 in §6 |

`[code]` The glasses image does **not** need to reach the arm workspace. Cross-camera matching
happens inside `object_recognition_pipeline.py`. Since `T8.5` it no longer reads the glasses image:
it takes the looked-at object's crop from `/grasp/target` (H5a) and matches it to the wrist camera's
masks with CLIP (`T8.7`).

### Out of scope: the return-to-user leg

`PROJECT_PLAN` §4 puts the return leg and the pose fusion node out of scope. These four channels
therefore have **no owner** until that changes. They are not deleted, they are parked.

| # | Channel | From | To | Note |
|---|---|---|---|---|
| H13 | `/aria/fused_pose` | Aria, `pose_fusion_node.py:153` | Nav, `goto_glasses.py:47` | Frame mismatch, E1 and E2. Pose fusion may return if gaze in 3D needs the glasses transform |
| H14 | `/robot_pose` | Nav, `pose_publisher.py:12` | Aria, `pose_fusion_node.py:147` | Only feeds pose fusion |
| H15 | `/manipulator/return_to_user` | Bot, `grasp_state_machine.cpp:159` | Nav, `goto_glasses.py:63` | Still fires on every successful grasp |
| H16 | `/return_to_user/goal_reached` | Nav, `goto_glasses.py:68` | nobody, `orchestrator.py:57-59` commented out | |

---

## 4. Handover points not built yet

| # | What passes | From | To | Owner | Decided |
|---|---|---|---|---|---|
| P1 | Base camera stream, `/base_camera/...` | D455 driver on the base | Nav, the memory graph. Dion, calibration | Dion | Dion brings it up first for the calibration in `T5.5`. Sherman owns the mount and the hardware |
| P2 | Graph services: a sentence in, ranked objects out. An object id in, its position out. Reject an object | Nav, the memory graph, `T6.8` | The orchestrator side (`T11.3`, `T11.5`, Dion), `ApproachObject` (`T7.1`, Sherman), the clarification node (`T11.8`, Zongzhe) | Zongzhe | ROS services, see N-3 in §6. Shape drafted below (`T6.8b`), waiting for Dion and Sherman |
| P3 | Gaze image feature to the graph: the trigger from exploring to approaching (2026-10-24, T10.5) | Aria, `T8.1` | Nav, the graph, `T8.2` | Dion | Can ride inside P2's request |
| P4 | Segmentation trigger | Phase logic | the segmentation service, `shared_services/` (G-1, G-2) | Dion | Dion owns the service and the trigger, see G-5 in §6 |

### P2 in detail: the graph services (proposed, `T6.8b`)

**Status: proposed by Zongzhe, first on 2026-10-23, revised 2026-12-23. Not yet agreed with Dion and
Sherman. Nothing is built.** The names and the package are proposals too. Once agreed, this section is
the contract that `T7.1`, `T11.3`, `T11.5` and `T11.8` code against, and `T6.8` builds the Python side
of the query to match.

**Why it was revised.** The first draft had one caller, Dion's node, which would ask a sentence and
drive to the answer. On 2026-10-26 the plan changed (`NEXT_STEPS` §2.16). `T7.1` is now Sherman's
`ApproachObject` action. It is given a graph object id and looks up where that object is. The
orchestrator (Dion) decides which object to try. So asking and looking up are now separate services.

**Three services, all served by the memory graph (Zongzhe).**

| Service, proposed name | In, out | Who calls it |
|---|---|---|
| **Query**, `/memory_graph/query` | a sentence in, a ranked list of objects out | `ExploreForTarget` (`T11.3`, Dion) when a task starts. The clarification node (`T11.8`, Zongzhe) to search by text |
| **Get object**, `/memory_graph/get_object` | an object id in, that object's position and size out | `ApproachObject` (`T7.1`, Sherman), when it gets its goal |
| **Reject**, `/memory_graph/reject` | an object id in | The orchestrator (`T11.5`, Dion), when the wrist camera says it is the wrong object |

**Proposed types**, in a new package `memory_graph_interfaces`, next to the graph's code, the same
pattern as `grasp/grasp_interfaces`:

```
# msg/GraphObject.msg
uint64 object_id                # the graph's id. The id ApproachObject, Get object and Reject take
string label                    # the object's class
geometry_msgs/Point position    # centre of the object's 3D box, metres, in the response's header.frame_id
geometry_msgs/Vector3 size      # full side lengths of that box, metres, along the box's own axes
uint32 sightings                # how many sightings were merged into the object

# msg/GraphHit.msg
GraphObject object
string kind                     # "target" or "related"
float32 task_score              # how well the object's photos match the sentence, -1 to 1

# srv/QueryGraph.srv
string instruction              # the sentence, as spoken: "find the small wooden chair"
bool start_task                 # true: this becomes the graph's current task. false: a one-off search
bool include_related            # false (default): target objects only. true: related objects after them
uint32 max_hits                 # 0 means all
---
bool ok                         # false: the graph could not answer (message says why)
string message
std_msgs/Header header          # frame_id: the frame every position is in. stamp: when answered
string source                   # "model" or "fallback": who chose the classes
string[] targets                # the classes searched for, after synonyms ("couch" comes back as sofa)
string[] related
GraphHit[] hits                 # best first

# srv/GetObject.srv
uint64 object_id
---
bool ok                         # false: no object with that id
string message
std_msgs/Header header          # as in QueryGraph
GraphObject object              # as it is now, which may be better than when it was queried

# srv/RejectObject.srv
uint64 object_id
---
bool ok                         # false: no object with that id
string message
```

**What the query's answer means.**

- **Ranked, best first.** Target objects come first, ordered by task score. When several objects
  share a class (seven chairs), the one whose photos best match the sentence ("the small wooden
  chair") leads. The list is `TargetFinder.find` (`memory_graph/target_finder.py`) `[code]`.
- **Targets only by default.** A related object (a desk, for "find the cup") is a place to look,
  not the answer. The orchestrator should not send it to `ApproachObject` as if it were the cup.
- **An empty list with `ok: true`** means the graph holds nothing of that class, or only rejected
  objects. What happens then (explore more, ask the user, give up) is the orchestrator's call.
- **`start_task` protects the current task.** The graph holds one task at a time, and a new sentence
  replaces it and clears the rejected list (`_follow_task` in `target_finder.py`) `[code]`. Without
  the flag, a clarification search in the middle of a task would make the robot forget which objects
  it had already ruled out. With `start_task: false` the current task and its rejected list are not
  changed, and rejected objects stay out of the answer. One-off search is **not in the code yet**.
- **Time.** The query may wait up to `reasoning_timeout_s` (10 s, `memory_graph/config.py`) for the
  class model, then falls back to CLIP. A client timeout under about 12 s would give up on answers
  the graph is still able to give `[inferred]`. The other two services do not run a model.

**What the position means.**

- **It is the object's centre, not a goal pose.** Where the base parks is `T12.2`'s job, inside
  `ApproachObject`.
- **Look it up at the start of each approach.** The position moves as new sightings are merged in,
  so do not reuse one from an old query. Changing the goal during a drive is not proposed.
- **The frame.** `header.frame_id` is the frame the graph's camera poses were in. On the recorded
  drive that is FAST-LIVO's `camera_init`. On the robot it must be the frame Nav2 drives in, `map`.
  Making that true when the graph is built live is `T7.2` `[inferred]`. `ApproachObject` should
  refuse an object whose frame it cannot transform to `map`.

**What an id means.** It stays the same while the graph runs. It does not survive a restart, because
the graph is not saved (D-MG5 in `MEMORY_GRAPH_DESIGN.md`). No stage folds two stored objects together
today: `ObjectStore.merge_objects` exists but only tests call it `[code]`. If one does later, the
old id must keep answering with the surviving object, which is Zongzhe's to build with that stage.

**Rejects** last for one task: starting a new one clears them.

**Not in this version:** the stored photo of each hit, and the objects' CLIP features.

**To agree.**

| # | Question | Who | Proposed answer |
|---|---|---|---|
| 1 | Is id in, position and size out enough for `ApproachObject`? | Sherman | Yes. `T12.2` scores parking poses from the centre and size |
| 2 | Who sends the task's sentence to the graph? | Dion | `ExploreForTarget`, once, with `start_task: true` |
| 3 | `T11.5` keeps a skip list in the orchestrator and `T8.2` rejects in the graph. Which one counts? | Dion | The graph's. The orchestrator calls Reject, so there is one list |
| 4 | How does the `T8.2` trigger read each new object's CLIP feature? No service here returns it | Dion | Run the comparison inside the graph's node. Otherwise add a feature topic with `T8.2` |
| 5 | Service names and the package | Dion, Sherman | As above |

**Older lines this would change, if agreed.** They are Dion's, so they are not edited here. H2 (§3)
and N-2 (§6) say `T7.1` writes `/manipulation/goal_pose`, but `T7.1` now calls Nav2 directly. N-3 (§6)
says the query is called once per task, and clarification searches would add more calls.

---
bool ok                     # false: the graph could not answer (message says why)
string message
std_msgs/Header header      # frame_id: the frame every position is in. stamp: when answered
string source               # "model" or "fallback": who chose the classes
string[] targets            # the classes searched for, after synonyms ("couch" comes back as sofa)
string[] related
GraphHit[] hits             # best first

# msg/GraphHit.msg
uint64 object_id            # the graph's id. Stable while the graph runs. The id Reject takes
string label                # the object's class
string kind                 # "target" or "related"
float32 task_score          # how well the object's photos match the sentence, -1 to 1
geometry_msgs/Point position    # centre of the object's 3D box, metres, in header.frame_id
geometry_msgs/Vector3 size      # full side lengths of that box, metres
uint32 sightings            # how many photos the object was seen in

# srv/RejectObject.srv
uint64 object_id
---
bool ok                     # false: no object with that id
string message
```

**What the answer means.**

- **Ranked, best first.** Target objects come first, ordered by task score, so when several
  objects share a class (seven chairs), the one whose photos best match the sentence ("the small
  wooden chair") leads. If the first is wrong, `T7.1` rejects it and takes the next, without a new
  query. The list is `TargetFinder.find` (`memory_graph/target_finder.py`).
- **Targets only by default.** A related object (a desk, for "find the cup") is a place to look,
  not the answer. `T7.1` should not drive to it as if it were the cup. `include_related` asks for
  them after the targets, each marked `kind: related`.
- **An empty list with `ok: true`** means the graph holds nothing of that class yet, for example
  "find a plant" when no plant was ever seen. What `T7.1` does then (explore, ask, give up) is
  `T7.1`'s and M9's call, not the graph's.
- **The position is the object's centre, not a goal pose.** Turning it into a pose the base can
  reach, standing off from the object and facing it, is `T7.1`'s job, as
  `object_approach_node.py` does today for H2.
- **The frame.** `header.frame_id` is the frame the graph's camera poses were in. Offline, on the
  recorded drive, that is FAST-LIVO's `camera_init`. On the robot it must be the frame Nav2 drives
  in, `map`. Making that true when the graph is built live is `T7.2`. `[inferred]`
- **Time.** The query may wait up to `reasoning_timeout_s` (10 s, `memory_graph/config.py`) for
  the class model, then falls back to CLIP. A client timeout under about 12 s would give up on
  answers the graph is still able to give. `[inferred]`
- **Rejects** last for one instruction: a new instruction clears them. A rejected object stays
  rejected if the graph later merges it with another entry (`T6.8a`).
- **Not in this version:** the stored photo of each hit, and P3's gaze image feature. P3 can add a
  field to the request later without changing the meaning of the rest.

**Open for Dion:** the service names and the package, whether `uint64` ids suit the C++ side,
whether `T7.1` wants a hard cap on `max_hits`, and the frame of H2. H2 carries the object in
`base_link` today (§3), while the graph answers in `map`. Either `T7.1` converts through TF before
writing H2, or H2's frame changes, which is Dion's call as its owner (rule 1, §2).

---

## 5. Measurements

One subsystem writes these down and the others depend on them. Sherman owns the measuring.

| # | Measurement | Where it is written today | Owner |
|---|---|---|---|
| M1 | Arm on the base, `robot_base_link` → `base_link`: 0.18 m forward, 0.48 m up, yawed 180° | `slam_localization.launch.py:107-112` and `slam_mapping.launch.py:117-122` (`T3.3` DONE 2026-09-26) | Sherman |
| M2 | LiDAR on the base, `robot_base_link` → `livox_frame`: 0.18 m forward, 0.2 m up | both SLAM launch files | Sherman |
| M3 | Forward offset `CAMERA_X_OFFSET = 0.18` | `object_approach_node.py:51`, `goto_glasses.py:35`, and the robot model. `T5.4` makes it one source | Sherman |
| M4 | Base camera pose relative to the LiDAR | not measured. `T5.5` | Dion, with Sherman's rig |
| M5 | Footprint: local rectangle (front 0.23, rear 0.26, half width 0.19 m) and a 0.28 m global circle on the T3.10 branch (was a 0.20 m circle); 0.265 m turning radius in the chassis manual | `nav2_params.yaml` | Sherman |

⚠️ **M5 is an explicit open check, not a closed decision.** The configured radius is smaller than
the manufacturer's stated turning radius. Do not change it until the integrated robot is measured,
and do not treat the current value as verified.

`[inferred]` 2026-12-16: the T3.10 branch (not merged) changes the footprint anyway, because the sim showed the 0.20 m
circle left about 1 cm of margin and the robot touched obstacles. The 0.28 m circle is a sim tuning choice and the
rectangle comes from the sim model. Task T3.11 checks both against the fitted robot. The merge waits for that
and for Sherman's box test.

---

## 6. Decisions settled 2026-09-20

All of these were decided by Dion. Each names where the detail lives.

### Aria

- **A-1. Aria publishes `/manipulator/release`** when the spoken word is "release". With the return
  leg out of scope, the order is: the grasp finishes, the state machine publishes
  `/manipulation/done`, then release is accepted. Closes `CODE_AUDIT` open question 4.
  **Owned by `T2.6` (was `T1.15`) since 2026-09-23.** Before that no task built it, so H10 stayed broken with
  subscribers only.
  **Built 2026-10-13 (`T2.6`) `[code]`.** The voice pipeline publishes `true` when a finished sentence
  has "release" or "let go" as whole words (`release_phrases` in `aria_config.yaml`), and the stop
  word wins over it. The word never goes out on `/aria/audio/prompt`, because `goto_glasses.py`
  drives to the user on any word there. **Not gated on `/manipulation/done`** (Dion, 2026-10-13):
  nothing publishes done until `T1.14`, and there the state machine acts on release only while it
  holds an object.
- **A-2. The return leg is out of scope.** H13 to H16 have no owner. Pose fusion is parked rather
  than dropped, because a later gaze-in-3D method would want the glasses transform. This settles
  `CODE_AUDIT` open question 6: `/aria/fused_pose`'s frame is not fixed now.
- **A-3. Gaze by geometry** is not planned in. Build the appearance baseline in M2 first, then decide
  on the evidence. `PROJECT_PLAN` D9, `NEXT_STEPS` §2.13.
- **A-5. The voice pipeline acts on finished sentences, not on a sliding window (Dion,
  2026-10-12, `T2.10`).** Today it transcribes the last 10 s once a second and publishes whatever
  object word the LLM names, so half-heard phrases go out as junk words (`pick`, `book`, `night`,
  found in `T2.8`). Instead it waits until you stop speaking (a short silence, found by the Silero
  voice detector that ships with faster-whisper), then transcribes that one sentence and publishes
  its word once. **Trade-off accepted:** the word arrives about 1.1 s after you finish speaking
  (0.7 s of silence plus the detector's 0.4 s padding, both in `aria/aria_config.yaml` and
  `audio_streaming_pipeline.py`) instead of while you speak. Getting the right command beats shaving that half second. **Not
  done:** a hard-coded list of command phrases. This is meant to be a natural conversation helper
  and the LLM already decides what the object is. H1 changes meaning: one message per finished
  sentence that names an object, not one per second.
- **A-4. Keep `aria_image_relay.py` as is.** It is a decompressor for viewing, not a duplicate
  publisher, and it is useful when stubbing the glasses with a recorded video.

### Grasp

- **G-1. Retire `sam3_ros_node.py`.** The pipeline already subscribes to both cameras and publishes
  the same channels, so retiring the node loses nothing and saves a second 3.21 GB copy of SAM 3.
  Detail and the VRAM argument in `NEXT_STEPS` §2.2 and §2.14.
  **Revised 2026-10-08 (Dion, `T2.1`).** The node is still retired, but the pipeline does not
  replace it. A new segmentation service does: a ROS 2 request/reply service,
  `/segmentation/segment`, that owns the only SAM 3 and returns every detection for one frame and
  one prompt. It holds no state between calls and knows nothing about the arm, the glasses or the
  base. Thin clients in each subsystem do the rest. The grasp client
  (`grasp/grasp_segmentation_client/`) becomes the only publisher of `/camera/sam/mask`,
  `/object_centroid_2d` and `/object_centroid`, so H5 keeps its consumers and loses its second
  publisher. Its `/manipulation/goal_pose` output is off for now. `object_recognition_pipeline.py`
  is left as it is until the aria side is reworked. Design in `NEXT_STEPS` §2.2.
- **G-2. Folder layout: four top-level folders, one folder per node inside each.** `aria`, `grasp`,
  `arm`, `nav`, and within each, a folder per node holding its code, launch file, config and tests.
  The segmentation service goes in `grasp`, since that is where its model and its consumers are. A
  caller in another subsystem reaches it over ROS. This is also the layout `T0.11` needs, so CI can
  run one test suite per subsystem.
  **Revised 2026-10-08 (Dion, `T2.1`).** The segmentation service moved out of `grasp` into a fifth
  top-level folder, `shared_services/`, owned by Dion, because grasp, aria and nav all call it.
  `shared_services/segmentation/segmentation_interfaces/` holds its messages. Each subsystem keeps
  its own client, named after the subsystem (`grasp_segmentation_client`,
  `aria_segmentation_client`, later a nav one).
- **G-3. Which AnyGrasp program is authoritative stays open** until the box check of
  `anygrasp_node.sh` in `T0.0`. The two differ in method, tracker against detector, not only in
  checkpoint.
- **G-4. The inverted gate is a typo. AnyGrasp runs during `EXECUTING`.** `CODE_AUDIT` A1 is the
  bug, A2 is correct. `[code]` The sequence is: `SELECTING` steps the arm toward the segmentation
  centroid 4 cm at a time until the object is closer than 0.18 m, then `EXECUTING` starts, AnyGrasp
  proposes candidates, the state machine waits for one stable across 5 frames, and only then plans
  and executes the final move (`grasp_state_machine.cpp:625-716`). So grasp candidates are computed
  after the object is identified and approached, and before the final planned move, which is what
  the fix should preserve. Precomputing candidates while the arm is idle is not useful: they are in
  the camera frame and the wrist camera moves during the approach.
- **G-5. Dion owns both the segmentation service and its trigger** (`T2.4` and `T6.5`). `T6.5`
  shrinks to publishing the trigger. The trigger channel is P4 above.
- **G-6. Rename `/object_centroid_2d`** in the one naming pass, not now. §7.

### Bot

- **B-1. `USE_SIMPLE_EXECUTE` stays `true` for bring-up.** Treated as deliberate, step by step.
  Answers `CODE_AUDIT` open question 1. It hides A1 and A2, so both are fixed before it is flipped.
  **Consequence settled 2026-09-23:** while it is `true` a grasp uses the SAM3 centroid and never
  calls AnyGrasp, so `T1.11` and `T1.12` no longer wait on `T1.8` or `T1.10`. Flipping the flag is
  `T1.17`, after the first grasp works. The launcher no longer starts `anygrasp_detection_node`:
  its call is commented out since 2026-09-23 (`launchers/start_camera_arm_grasp.py:115`), since
  nothing reads its output during bring-up.
- **B-2. Use the `realman_manip` home pose values**, the ones the safety document describes.
  ⚠️ **Do not trust either set.** Recalibrate and validate on the simulated arm before any powered
  run. Answers `CODE_AUDIT` open question 2.
  **Superseded 2026-09-23.** T1.3 kept `main`'s row after the simulated arm checks, and T1.7
  validated it on the real arm: every joint within 0.02° (`adb5466:docs/dion_docs/T1.7_FIRST_COMMANDED_MOTION.md`).
  The tool sits slightly outside the base footprint at this pose, so it is not a rest pose for
  driving. A tucked pose inside the base is T1.18.
- **B-3. `ros2_robot_ws/src/main.py` owns `background.launch.py`.** Delete the launch in
  `orchestrator.py:69-74`. Already recorded in `CODE_AUDIT` open question 5.
- **B-4. "Arrived" stops launching processes.** The arm stack is already running and the state
  machine subscribes to `/manipulation/start` as an arm and disarm gate. Closes `CODE_AUDIT` B6.
  The larger design is `NEXT_STEPS` §2.14.
- **B-5. The state machine publishes `/manipulation/done`** at the end of each cycle. Closes H9 and
  the F1 latch. **Owned by `T1.14` since 2026-09-23**, moved out of `T1.9` so it is not gated by the
  AnyGrasp work. **Built 2026-10-13 `[code]`:** the order is grasp, return pose, `/manipulator/return_to_user`,
  `/manipulation/done`, then hold until release, open, home, IDLE (Dion). No timeout on the hold.
- **B-6. Today's names are frozen, target names recorded.** One rename pass later. §7.

### Nav

- **N-1. `goto_glasses` comes out of the launch file, commented out with the reason**, not deleted.
  The same applies to every other out-of-scope item: comment with a note saying it was scoped out,
  so it can come back. Removes the `navigate_to_pose` race, `CODE_AUDIT` E5.
- **N-2. The graph answers queries. It does not drive.** Dion's `T7.1` node writes H2. The explorer
  (T7.5c) reads the graph to score frontiers (T7.8) and sends the goals, through H4 or the
  NavigateToPose action (decided in T7.5a), started by the orchestrator (T11.4). Answers `NEXT_STEPS` §1.3 for the contract topics.
- **N-3. The graph query is a ROS service.** Request and response, called once per task.
- **N-4. The base camera is `/base_camera/...`.** The wrist camera becomes `/arm_camera/...` in the
  naming pass. Neither keeps the driver default, which is the same for both cameras.
- **N-5. FAST-LIVO2 is in scope, staged.** Build up to it rather than starting with it: the existing
  2D localisation first, then `T5.7`'s error study, then FAST-LIVO2 if the evidence says 2D
  localisation is the limit. Sherman owns the study. This answers `PROJECT_PLAN` D4 and turns
  stretch goal S4 into planned work.
- **N-6. Qualify `/goal_pose` and `/goal_reached`** in the naming pass. §7.
- **N-7. The footprint radius waits for the integrated measurement**, and the check is explicit in
  M5 above so it is not forgotten.

### Team

- **T-1. Sherman takes nav bring-up plus the pose-source and FAST-LIVO2 study.** Zongzhe keeps the
  memory graph, goal ordering and the bridge nodes. The line is §1.
- **T-2. Dion keeps `T5.5` to `T5.7`**, the calibration and localisation-error work. Answers
  `PROJECT_PLAN` D2.
- **T-3. Buy a replacement wrist camera** if the D435i does not survive a replug. Replacements are
  available `[reported]`. Answers `PROJECT_PLAN` D8. **Not needed so far:** the D435i survived the
  replug on 2026-09-22, colour and depth at 15 Hz `[observed]` (T0.12).
- **T-4. Config: one tree per subsystem, with a shared constants package underneath.**
  `NEXT_STEPS` §2.10.
- **T-5. This file is the single source** for the contract.

### The phase table

When each camera's detection runs. This is the trigger policy `T2.4` needed, and it lines up with
the phase-gated model residency in `NEXT_STEPS` §2.14.

| Phase | Glasses | Base camera | Wrist camera |
|---|---|---|---|
| 1, navigating | yes | yes | no |
| 2, grasping | yes today, probably no once the graph carries the instance | no | yes |

---

## 7. Names: today's and the target

Frozen today, renamed in one pass later (`NEXT_STEPS` §2.4). ROS matches names as plain text at run
time, so a rename that misses one place fails silently on the robot.

| Today | Target | Why |
|---|---|---|
| `/manipulation/*` and `/manipulator/*` | one prefix, `/manipulation/*` | One contract split across two prefixes that differ by one letter |
| `/goal_pose` | qualified, for example `/nav/goal_pose` | Sits next to `/manipulation/goal_pose` and means something different |
| `/goal_reached` | qualified by leg | Sits next to `/return_to_user/goal_reached` |
| `/object_centroid_2d` | a name saying pixel plus depth | It is not a 3D point |
| `/camera/camera/*` (wrist) | `/arm_camera/*` | Collides with the base camera's driver default |
| `base_link` | `arm_base_link` | It is the arm's root frame |
| `robot_base_link` | `mobile_base_link` | It is the base's root frame |

⚠️ The frame renames touch URDFs, launch files, C++ and Python, and they are the only ones that can
break motion planning. Do them last, with someone at the robot.

---

## 8. Hidden channels

Channels that a topic list does not show. Each says whether it is assigned.

| # | Channel | Assigned | Owner | Rule |
|---|---|---|---|---|
| X1 | `navigate_to_pose` action, Nav2 | Yes | Sherman owns the server | Exactly one client. The client node is Zongzhe's `goal_reached_publisher.py`. `goto_glasses.py` is the second client today, removed by N-1 |
| X2 | `/cmd_vel` | Yes | Sherman | Only Nav2 publishes it. On the safety list in `CLAUDE.md` |
| X3 | TF tree | Yes, per edge | see below | One publisher per edge |
| X4 | MoveIt `move_group` action and services | Yes, as one block | Dion | Internal to the bot, not a handover. `mtc_planner.cpp:16` plans for `rm_group` |
| X5 | Process launches | Yes | Dion | One launcher per program. `main.py` owns `background.launch.py` (B-3). Launching stops being an interlock (B-4) |
| X6 | Vendor driver topics | Owner per driver, not per topic | `rm_driver` and the wrist camera: Dion. Livox, the base driver and the base camera: Sherman | The vendor owns the names. `/rm_driver/*` is the driver's API, not ours |
| X7 | ROS parameters, 201 of them | Per file | Nav and SLAM YAML: Sherman. MoveIt config: Dion. `shared/global_config.yaml`: Dion | Assigning individual parameters is not useful |
| X8 | QoS | Written into this contract | Dion | Rule 4 in §2 |
| X9 | Visualisation and debug topics | No | whoever publishes them | `/debug/*`, the markers, `/object_marker`, `/object_map_pose`, `/aria/glasses_marker`, and the pickled mask topics. The pickled ones go when `T2.1` lands |
| X10 | OpenVINS and `/aria/vio_pose` | No, out of scope | none | Launched from `src/main.py:309`, no publisher in this repo, only feeds pose fusion |
| X11 | `/goto_glasses/trigger`, `/goto_glasses/cancel` | No, out of scope | none | Subscribed, never published. Return leg only |
| X12 | Camera serial numbers | Yes, one key per camera | wrist: Dion. Base: Sherman | Added 2026-09-23 (`T1.13`). `wrist_camera.serial` and `mobile_base_camera.serial` in `shared/global_config.yaml`, read with `gappler_common.camera_serial()`. **One key per camera, named after the camera, not one `cameras:` block** (Dion, 2026-09-23): a reader should see which camera a value belongs to without tracing the mount. Every RealSense launch passes its serial, because two cameras are plugged in and a launch without one opens whichever the driver finds first. The base camera is mounted, so its serial is an open box check: `rs-enumerate-devices -s` |

### The TF tree, one owner per edge

| Edge | Published by | Owner |
|---|---|---|
| `map` → `odom` | SLAM Toolbox | Sherman |
| `odom` → `robot_base_link` | `odom_source:=wheel` (default): base driver, `ros2_interface.cpp:165`. `odom_source:=fastlivo`: `nav/robot_slam/scripts/fastlivo_odom_bridge.py`, with the driver's `pub_tf` set false (`slam_localization.launch.py:57-65`, `T3.5f`) | Sherman |
| `robot_base_link` → `base_link` | static, both SLAM launch files (`T3.3` DONE 2026-09-26) | Sherman |
| `robot_base_link` → `livox_frame` | static, both SLAM launch files | Sherman |
| `base_link` → `Link1…Link6` → `camera_link` | the arm's robot model | Dion |
| `camera_link` → `camera_color_optical_frame` | the RealSense driver at run time | Dion |
| `robot_base_link` → `aria_glasses` | `pose_fusion_node.py:215-229` | out of scope |

⚠️ `[code]` Two frames are used but defined nowhere in the repository: `camera_rgb`, which stamps
`/aria/aruco_pose`, and `camera_color_optical_frame`, which exists only if the camera driver is
running. Every TF lookup against a missing frame fails silently.

✅ `[code]` The `robot_base_link` → `base_link` edge is now published by both the localisation and the mapping launch files (`T3.3` DONE 2026-09-26). Full mapping-launch TF tree still untested; values stay duplicated until `T5.4` single-sources them.

---

## 9. Internal channels

Everything that stays inside one subsystem belongs to that subsystem's owner. They do not each need
naming here. The full list, with publishers and subscribers, comes from the bench:

```bash
./bench/run.sh report      # every channel, plus the ones with no publisher or no subscriber
```

Known problems inside subsystems, so they are not lost:

| Subsystem | Problem |
|---|---|
| Grasp | `/PLACEHOLDER/sam/mask` in `dummy_mask_publisher.py:14` should be `/camera/sam/mask`. The tool broadcasts into the void |
| Grasp | `/camera/sam/mask` has two publishers, `sam3_ros_node.py:65` and `object_recognition_pipeline.py:189`. G-1 removes one |
| Bot | `/rm_driver/set_gripper_position_cmd` has two publishers, `grasp_state_machine.cpp:150` and `orchestrator.py:51` |
| Bot | ~~`estop.py` ignores the Ctrl+C key, `CODE_AUDIT` B2a, observed~~ Fixed 2026-09-21 (T1.2) |
| Aria | Every glasses channel except the spoken word is switched off, `ORIENTATION` §6.1 |

---

## Changelog

| Date | Who | Change |
|---|---|---|
| 2026-09-20 | Claude (Opus 5) + Dion | Created. `T0.7`. Twelve live handovers, four parked with the return leg, four planned, five measurements, eleven hidden channels and the TF edge table. Twenty-eight decisions recorded, including the nav split between Sherman and Zongzhe, FAST-LIVO2 staged into scope, the phase table, and the target names for the rename pass. |
| 2026-09-20 | Claude (Opus 5) + Dion | `next-steps-map.html` republished with the new ownership section, the owner changes and T0.7 marked done. `wiring-map.html` §8 gained a pointer to this file and was republished (version 5). ⚠️ Its share pin still points at the old version, so viewers see the previous page until the pin is moved from the page's Share menu. |
| 2026-09-21 | Claude (Opus 5) + Dion | `estop.py` fixed (CODE_AUDIT B2, B2a, B2c, task T1.2): the description of it updated to match. |
| 2026-09-21 | Claude (Opus 5) + Dion | X7: `shared/config.yaml` renamed to `shared/global_config.yaml` (reorg step 2). |
| 2026-09-21 | Claude (Opus 5) + Dion | Pointer at the top to the old-to-new path table in `NEXT_STEPS` §2.15, after the reorg moved our code. |
| 2026-09-22 | Claude (Opus 5) + Dion | T-3: the wrist D435i survived the replug (T0.12), so no replacement is needed so far. Same camera update in `testbench-map.html` and the task tree's 14 September note. |
| 2026-09-23 | Claude Opus 5.5 + Dion | B-2 superseded: HOME is `main`'s row, validated on the real arm in T1.7. It extends slightly outside the base, tucked pose is T1.18. |
| 2026-09-26 | OpenCode + Sherman | T3.3 DONE: `slam_mapping.launch.py:117-122` publishes `robot_base_to_arm`, same arguments as localization. M1 and the TF edge table updated; full mapping-launch tree still untested, values duplicated until T5.4. |
| 2026-09-23 | Claude Opus 5 + Dion | New X12: camera serial numbers, one key per camera (`wrist_camera.serial`, `mobile_base_camera.serial`), after T1.13 found that no shared config held the wrist serial. |
| 2026-09-23 | Claude Opus 5 + Dion | B-1's ordering consequence settled: `T1.11` and `T1.12` no longer wait on `T1.8` or `T1.10`, and flipping the flag became `T1.17`. The two channels with subscribers but no publisher got owners: B-5 `/manipulation/done` is `T1.14` (moved out of `T1.9`), A-1 and H10 `/manipulator/release` is `T1.15`. |
| 2026-10-06 | Claude Opus 5.5 + Dion | `T1.15` renamed `T2.6` and moved to M2: publishing `/manipulator/release` is glasses-side work, and M1 grasps with release sent by hand. H10 and A-1 updated. |
| 2026-10-08 | Claude Opus 5.5 + Dion | G-1 and G-2 revised for `T2.1`: the segmentation service is a stateless request/reply service in a new top-level `shared_services/`, with one client per subsystem. The grasp client becomes the only publisher of the H5 mask channels. P4 points at the new folder. |
| 2026-10-08 | Claude Opus 5.5 + Dion | `T2.1` built: H5 has one live publisher, the grasp segmentation client. New H5a `/grasp/target` (aria to grasp) and H5b, the `/segmentation/segment` service. |
| 2026-10-12 | Claude Opus 5.5 + Dion | A-5 added: the voice pipeline acts on finished sentences (`T2.10`), accepting about 0.7 s more latency. H1 note updated. |
| 2026-10-13 | Claude Opus 5.5 + Dion | H10a `/manipulator/grasp_request` added (`T1.25`), the trigger gate. Orphan by design until `T2.6`, re-baselined with `contracts.py snapshot`. |
| 2026-10-13 | Claude Opus 5.5 + Dion | `T2.6`: H10 live, the voice pipeline publishes `/manipulator/release`. A-1 notes the ungated choice and why release is not sent as a word. |
| 2026-10-13 | Claude Opus 5.5 + Dion | `T2.6`: H10a has its publisher, the aria segmentation client, one request per object word. |
| 2026-10-13 | Claude Opus 5.5 + Dion | `T1.10`: H6 down to one publisher, the detector. `T1.8`: G-4's gate fixed (`!= "EXECUTING"`). |
| 2026-10-13 | Claude Opus 5.5 + Dion | `T1.14`: H9 has its publisher and H10 a state machine subscriber (B-5 order settled: done before release). Re-baselined with `contracts.py snapshot`. |
| 2026-10-14 | Claude Opus 5.5 + Dion | `T1.17`: H6 says which axes and which point a candidate pose uses (grasp_frame axes, fingertips), and that it reached the arm. |
| 2026-10-15 | Claude Opus 5.5 + Dion | H5a: the aria client now sends a reference Target after the word (`T2.9`). |
| 2026-10-17 | Claude Opus 5.5 + Dion | H11: gaze is `PointStamped` with the glasses capture time, and the glasses images carry their capture time (`T2.19`). Re-baselined with `contracts.py snapshot`. |
| 2026-10-20 | Claude Opus 5.5 + Dion | H7: `/pipeline_state` gains `STOPPED` (T1.38). Both readers handle it: AnyGrasp only acts on IDLE and EXECUTING, grasp_viz shows the text. |
| 2026-10-20 | Claude Opus 5.5 + Dion | `T8.5`: the matcher reads H5a's reference instead of the glasses image, the word and the gaze. H5a reference crop gains a `crop_margin_px` margin. H11 reader updated. Re-baselined with `contracts.py snapshot`. |
| 2026-10-23 | Claude Opus 5.5 + Zongzhe | `T6.8b`: P2 drafted in §4, the query and reject services with proposed types, for Dion to agree. Nothing built. |
| 2026-10-24 | Claude Opus 5.5 + Dion | TF table: `odom` → `robot_base_link` names both publishers, the base driver in wheel mode and `fastlivo_odom_bridge.py` in fastlivo mode (`T3.5f`). Doc only, no contract change. |
| 2026-10-24 | Claude Opus 5.5 + Dion | H2: no live publisher (the call site was commented out in the inherited code), found while combining the T10.4 reports. N-1 carried out: `goto_glasses` commented out of `slam_localization.launch.py` with the reason. |
| 2026-10-24 | Claude Opus 5.5 + Dion | `T8.9a`: H5a is a clear at each word, then one Target after the gaze pick, and the grasp client picks its mask by CLIP against the reference. H10a follows the Target. `crop_margin_px` moved to global_config.yaml. |
| 2026-10-24 | Claude Opus 5.5 + Dion | P3 reworded (T10.5): the gaze feature is the trigger from exploring to approaching, not a query term for a research claim. |
| 2026-12-16 | Claude (Sonnet 5.5) + Sherman | M5 updated: the T3.10 branch (not merged) replaces the 0.20 m circle with a local rectangle and a 0.28 m global circle. Still an open check, now through T3.11. |
| 2026-12-23 | Claude Opus 5.6 + Zongzhe | `T6.8b`: P2 redrafted for the orchestrator plan (`NEXT_STEPS` §2.16). Three services: query, get object by id (for Sherman's `T7.1`) and reject. `start_task` keeps clarification searches from clearing the rejected list. Five questions for Dion and Sherman. Nothing built. |
| 2026-12-27 | Claude Opus 5.6 + Dion | `T6.13`: H5b takes a list of words, and the memory graph gets a client for it. Checked on the lab box with recordings: `docs/bench-runs/2026-12-27-labbox-t6.13-shared-sam3.txt`. |
