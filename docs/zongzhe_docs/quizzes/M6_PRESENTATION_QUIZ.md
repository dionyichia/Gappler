# M6 presentation quiz: the whole memory graph, for 28 October

A self-test on all of `memory_graph/` as it stands before the interim presentation on
2026-10-28, my slides 4 and 9 to 11. It covers what the first M6 quiz (`M6_QUIZ.md`, 14 October)
did not reach: batched SAM 3, the vocabulary, the two-half gate, reasoning, the photo scorer and
the drive tuning, plus the earlier stages again. The questions lean toward what the audience may
ask. Started 2026-10-25, on branch `zz-progress-report` (commit `c64efdf`).

- Round 1: big picture, S0, S3, S1, the vocabulary
- Round 2: S4 to S11, from masks to objects, and the merge tuning
- Round 3: anchors, clean-up, sentence to classes, the query
- Round 4: limits, what is not done, defending the numbers
- Overall: what to revisit

---

## Round 1: big picture, S0, S3, S1, the vocabulary

### Q1. The whole graph (slides 9 and 11)

**Question.** What goes in and what comes out of a query? What is an anchor and an edge? Why keep
the photos, not only the objects? Why does the graph need gaze to find the user's box?

**Model answer.**

- **In:** a recorded drive. Today that is Sherman's FAST-LIVO hand-driven bag `handdriven1`
  (colour images, LiDAR, poses, 118 s, 3536 frames). It is **not** a D455 recording. That one
  (T6.2) has not been made yet.
- **Out of a query:** a ranked list of hits. Each hit has the object id, label, target or related,
  task score, the 3D box centre and size in metres in the map frame, the number of sightings, and
  the best stored photo with the object's box on it (`target_finder.py`, `TargetHit`).
- **Anchor:** one kept photo with its depth image, intrinsics `K`, camera pose, detections and the
  box of each object it shows, stored at 448 x 448 (`anchor_store.py`, `AnchorRecord`).
- **Edge:** "this anchor saw this object" (`anchor_object_graph.py`).
- **Why keep photos:** to show the best view to a person or a model, and to work out later where
  something in the photo is in 3D. That second use is why depth and `K` are stored with it. Pruning
  keeps at least kappa photos per object for the same reason: several views of each.
- **Why gaze:** the query is a sentence, so it finds a class. Two boxes are both "box". CLIP scores
  two chairs of one model at 0.81 to 0.85, close to the same chair twice (0.934). Gaze tells which
  instance the user means (M8).

**My answer.** The object and edge parts were right, and so was the reason for gaze. I said the
photos come from the D455. They come from the FAST-LIVO bag, and the D455 recording does not exist
yet. Someone may ask about this on the day. The reason to keep photos is not "a spatial map". It
is the best view to show someone, plus depth and `K` for lifting things back to 3D. I left out
what a hit holds.

### Q2. `replay_loader.py`, `FastLivoBag` (S0)

**Question.** How is depth made when the recording has none? What is the pose chain? What does
the occlusion filter do, and what did frame 700 show?

**Model answer.**

1. **Depth from LiDAR.** For each colour image, take the LiDAR clouds in a time window around it
   (already in the world frame), project every point into the colour camera, and keep the nearest
   point per pixel (`replay_loader.py:406`, `project_cloud_to_depth`). Pixels with no point get 0.
   Only 12 to 14 % of the image gets a reading with a 1 s window either side.
2. **Pose chain.** "Chain" means several transforms multiplied together, each moving a point from
   one frame to the next:

   `T_world_cam = T_world_imu @ T_imu_lidar @ inv(T_cam_lidar)` (`replay_loader.py:312`)

   Read right to left: camera to LiDAR (the inverse of the stated camera-from-LiDAR extrinsic),
   LiDAR to IMU, then IMU to world from FAST-LIVO's odometry. The `inv` is the step easy to drop
   (`replay_loader.py:354`).
3. **Occlusion filter** (`drop_occluded`, `replay_loader.py:409`, D-MG11). LiDAR is sparse, so the
   wall behind a chair shows through the gaps between chair points. A pixel is cleared if another
   pixel more than 10 % nearer lies in its 7 x 7 block.
4. **Frame 700.** Without the filter the chair's centre sat at z -0.02, on the floor patch seen
   through it. With it, z 0.58, seat height.

**My answer.** I knew depth comes from the LiDAR, but not how: project the cloud into the camera
and keep the nearest point. I did not know what a pose chain is. "Occlusion filter separates
objects" was vague. It removes background points that show through gaps in a near object.

### Q3. `anchor_gate.py` (S3, D-MG12)

**Question.** What does each half check, and when does it run? Why split it? What is lost
compared with upstream? Why does `commit` wait for S12?

**Model answer.**

| Half | Checks | Runs | Code |
|---|---|---|---|
| Pose half | First photo ever, or the camera moved over 1 m or turned over 45 degrees since the last **kept** photo | Before SAM 3. Costs nothing | `pose_moved`, `anchor_gate.py:35` |
| Label half | Any detection left after S2? If not, reject | After SAM 3 | `should_accept`, `anchor_gate.py:50` |

- **Why split:** the first M6 quiz found that SAM 3 ran on every photo before the gate could reject
  it. With the pose half first, SAM 3 sees 29 of 3536 frames on handdriven1, which saves 99.2 % of
  SAM 3 time (54 s instead of 6542 s).
- **What is lost:** upstream runs a cheap detector on every frame, so a target coming into view adds
  a photo even if the robot has not moved. Here it does not. Accepted for now because there is no
  extra model on the shared GPU and gaze and voice already say what the user wants (D-MG12,
  revisit in T6.10).
- **Why `commit` waits:** the last kept pose should move only when a photo is actually kept. If it
  moved on "yes" and S12 then refused the photo (nothing linked), the next photo would be compared
  with a pose that has no anchor, and a gap in coverage could open.

**My answer.** I did not know this one. It is on slide 9 ("29 of 3536 frames, over 99 % saved"),
so it is a priority.

### Q4. `sam3_batched.py` (S1, T6.3c)

**Question.** Why was the old path slow? What runs once and what per phrase? Why the cap? The
headline timing? How was the match shown?

**Model answer.**

- **Old path:** one SAM 3 call per phrase, and each call ran the image encoder again, the most
  costly part. 40 phrases meant 40 image encodings.
- **Batched path** (`sam3_batched.py:86`): the image encoder runs **once** (`set_image`), the text
  encoder runs once for all phrases, then one query per phrase goes through the fusion encoder,
  decoder and mask head, batched on the GPU.
- **Cap:** `max_prompts_per_pass = 16`. The image features are copied once per query, so memory
  grows with the phrases in one pass. 32 per pass ran out of memory at 40 phrases (10.3 GiB at 16).
- **Headline:** 40 phrases in 1.69 s instead of 9.7 s, 5.7 times faster.
- **Same answers:** on 7 photos every batched detection was paired with the one-call detection.
  Median mask overlap 0.999, lowest 0.90, scores within 0.03.

**My answer.** The cap preventing out-of-memory was right. "Sequentially" was close: the real
waste was encoding the image again for every phrase. I did not know what runs once (the image
encoder), the cap's value, or how the match was checked.

### Q5. `vocabulary.py` (T6.7c)

**Question.** Why only grow? Upstream's bug? What happens to a new class like "plant"? Why no
background classes?

**Model answer.**

- **Why only grow:** a detection's class id is its phrase's position in the list. Reorder or
  shorten it and class 5 means one thing in an early photo and another later.
- **Upstream's bug:** its base list is built from a Python `set`, whose order can change from run
  to run, and extra classes come from a set difference in no fixed order.
- **A new class:** if the model names a target not in the list, `extend_for_task` appends it
  (`vocabulary.py:190`). SAM 3 is prompted with it from the **next** photo on. Nothing is swapped
  for a "next suitable class". (Upstream's CLIP fall-back is a different thing: it runs only when
  the model's reply is unusable, and it can only pick classes already in the list.)
- **No background:** S2 drops wall, floor and ceiling anyway, so prompting them costs a SAM 3 query
  per photo for nothing.

**My answer.** True that each phrase costs SAM 3 time, and that is the reason background classes
are left out. But it is not why the list only grows. The reason is that ids are positions. I
thought a missing class is replaced by a nearby one. It is appended instead.

### Round 1 score

About 1.5 of 5. Q1 mostly right, Q4 partly, Q2 and Q5 a little, Q3 not answered. My fault as the
quiz-writer too: round 1 asked several ideas per question with no walkthrough first. From round 2
each round starts with a plain walkthrough.

### Code issues found in round 1 (none changed)

1. `run_drive.py` docstring says the saved-photo stand-in keeps 26 photos where the exact gate keeps
   29. The progress report's baseline row says 26 photos too, and slide 9 says 29. Both are
   correct for their own rule, but the slide and the T6.4 tables use different gates. Be ready to
   say which is which. [inferred]

---

## Round 2: S4 to S11, from masks to objects

This round started with a walkthrough of one chair in frame 700, from SAM 3's mask to an object.

### Q6. `masks.py`, erosion (S4)

**Question.** Why shave one pixel off each mask before lifting it to 3D?

**Model answer.** Depth jumps at an object's edge: the chair is at 1.8 m, the wall just behind
its outline at 3 m. A mask's edge pixel can carry the wall's depth. Lifted to 3D, that point lands
on the wall, so the chair's points grow a long tail back to the wall. The box gets too big and the
centre moves. Removing the one-pixel rim drops most of these risky pixels.

**My answer.** I did not know. One fact explains this and Q11 in round 1 of the first quiz: depth
jumps at edges, and anything that mixes the two sides invents or misplaces a surface.

### Q7. `masks.py`, one owner per pixel (S5, D-MG10)

**Question.** What does it mean, and what goes wrong without it?

**Model answer.** After S5's other steps, a pixel still in two masks stays only in the more
confident one. Without it, one depth pixel becomes a 3D point in two objects, for example both
"desk" and "table" for the same desk. The two objects then share points, so they overlap in 3D,
and S10, which matches on overlap, can merge them or count one surface twice. On real SAM 3 output
0 to 5.4 % of masked pixels were in two masks before this fix.

**My answer.** Right on what it is. I missed why: the same 3D point would be fed into two objects.

### Q8. `geometry.py`, back-projection (S7)

**Question.** How does one mask pixel become a 3D point in the map?

**Model answer.** Two steps (`geometry.py:27`):

1. **Pixel to camera frame.** Pixel column `u`, row `v`, depth `z`, and the intrinsics `K` (focal
   lengths `fx`, `fy`, image centre `cx`, `cy`):
   `x = (u - cx) z / fx`, `y = (v - cy) z / fy`, `z = depth`.
   A pixel right of centre lands right of the camera, more so the farther away it is.
2. **Camera frame to map.** Multiply by `T_world_cam`, the camera's pose from S0's pose chain.

So the three things for step 1 are the pixel position, its depth and `K`. The one thing for
step 2 is the camera pose.

**My answer.** I named the camera pose, which is the step-2 part. I missed depth and `K` for step 1,
and I did not link "camera pose" to `T_world_cam`, the thing that moves the point into the map.

### Q9. `association.py`, the match radius (S10, D-MG2)

**Question.** The radius now, upstream's, why upstream's was too small, and what 15 cm did.

**Model answer.**

- Now **10 cm** (`config.py`, `match_radius_m`). Upstream hardcodes **2.5 cm**.
- Overlap is the share of a new sighting's points with a stored point within the radius. Our depth
  is sparse LiDAR with a tape-measured LiDAR-to-camera mount, so two views of one object land 4 to 9
  cm apart. At 2.5 cm almost no points count as overlapping, the score stays under 0.6, and the
  same chair becomes several objects: 8 duplicates on handdriven1.
- At 10 cm: 3 duplicates, 0 false merges. Second drive 2 to 1.
- At 15 cm on the second drive a chair merged into the desk beside it. So 10, not 15.

**My answer.** 10 cm and the chair-into-desk at 15 cm were right. I did not give upstream's 2.5 cm,
or the reason: two views of one object land 4 to 9 cm apart with our depth.

### Q10. Why geometry, not appearance (slide 10)

**Question.** "Why not just merge sightings that look alike?"

The question means: S10 mixes two signals, 3D overlap and CLIP likeness. Why not lean on CLIP?

**Model answer.**

- CLIP scores two chairs of the same model at 0.81 to 0.85, and the same chair from two views at
  0.934. Too close to tell apart, so appearance would merge two real chairs into one.
- The sweep: with appearance only (phys_bias 0) every duplicate disappears, but 12 of 16 real
  objects are missed, because nearly everything merged (34 to 36 objects left). Over-merging shows
  up as misses, not as false merges.
- So the weights stay geometry first: `1.5 x overlap + 0.5 x appearance` (`association.py:114`).
- The same fact is why a class alone cannot find the user's chair, and why gaze is needed.

**My answer.** I did not understand the question. Plain version: two chairs of one model look
almost the same to CLIP, so merging by looks would make them one.

### Round 2 score

About 1.5 of 5. Q7 and Q9 half right, Q8 a quarter, Q6 and Q10 not answered.

### Code issues found in round 2 (none changed)

None new. Issue 2 of the first quiz (a small object can merge into its container on geometry
alone, `association.py`) is the same effect as the chair-into-desk merge at 15 cm.

---

## Round 3: clean-up, sentence to classes, the query (slide 11)

This round started with a walkthrough of "find a chair", from clean-up to `find()`.

### Q11. `cleanup.py`, kappa (S13, D-MG1)

**Question.** What does kappa = 3 promise about each object, and why might upstream's 1 be a
problem?

**Model answer.** Every 10 photos, pruning deletes photos so that each object is still seen by
**at least** min(kappa, photos that saw it) of the kept ones (`cleanup.py:16`). It is a minimum,
not a maximum. An object seen 5 times keeps at least 3 photos, an object seen twice keeps both.
With upstream's 1, each object keeps a single photo. There is no second view if that one is
blurred, cut off at the edge or taken from behind, and the paper's own multicover becomes plain
set cover. On a made-up room: kappa 1 keeps 2 of 11 photos, kappa 3 keeps 8.

**My answer.** I said "at most 3". It is at least 3 (or all of them, if fewer). The idea that one
photo carries too little information was right in spirit: one view, no backup.

### Q12. `reasoning.py`, what the model gets and returns (T6.7b)

**Question.** For "find a chair", what two things does the language model get, and what does it
give back?

**Model answer.** It gets the **vocabulary**, the 30 class names in id order, and the **instruction
text** (`build_messages`, `reasoning.py:86`). It returns one JSON object: up to 3 target classes and
up to 5 related ones, for example `{"targets": ["chair"], "related": ["table", "desk"]}`. The parser
fixes spelling, maps synonyms (couch to sofa), and drops background classes, long phrases and
related names not in the list. No gaze, no images, no grasp: this model only turns words into
class names. Gaze enters later, in M8.

**My answer.** I mixed up this one model with the whole system (gaze, speech, grasp). The model
only sees text: the class list and the sentence.

### Q13. `reasoning.py`, the time limit and the fall-back

**Question.** What happens if the model is too slow or replies with something unusable? Why does
that matter on a robot?

**Model answer.** The call runs in a background thread with a **10 s limit** (`reasoning_timeout_s`,
`ClassExpander._ask`). Too slow, an error, an empty reply or no usable target all lead to the
**CLIP fall-back**: CLIP encodes the sentence and every class name, and the closest class becomes
the target. The next few closest become related (`fallback_targets`). Upstream has no time limit,
so one stuck reply hangs the whole task and the robot just waits. Here the robot always gets an
answer within about 10 s. Fall-back alone scored 13 of 22 by hand, the 1.5B model 20 of 22.

**My answer.** I did not know what happens. "Speed matters for usability" is related, but the point
is that a stuck model must never stop the robot.

### Q14. `task.py`, the task score

**Question.** Two chairs are both labelled "chair". How can one rank above the other?

**Model answer.** By task score: the cosine between the object's averaged CLIP image vector and the
instruction's CLIP text vector (`task.py:83`). "The small wooden chair" can score one chair above
another of the same class. Detector confidence is not used for ranking. It is used for picking the
best photo of an object (view quality = confidence times size in the photo).

**My answer.** "Better fits the description" was right. Confidence is not part of the ranking.

### Q15. `target_finder.py`, order and reject (T6.8a)

**Question.** Could a table come before a chair in `find()`? What does `reject` stop?

**Model answer.** No. `find` returns all target objects first, then all related ones, each group
sorted by task score (`target_finder.py:96`). A related object never outranks a target, whatever
its score. `reject(id)` takes a wrong object out of later answers, so the robot does not drive back
to the same wrong chair again and again. The rejected list empties when the instruction changes,
since a wrong object for "find a chair" may be right for "find a sofa".

**My answer.** I did not know.

### Round 3 score

About 1.25 of 5. Q11 and Q14 half right, Q13 a quarter, Q12 and Q15 not right.

### Code issues found in round 3 (none changed)

None new.

---

## Round 4: limits, what is not done, defending the numbers

This round started with a table of where M6 stands: measured on the drive, built but not run on
the drive, not done, and known limits. The questions are ones the audience may ask.

### Q16. "Have you run the whole thing on your recording?"

**Model answer.** No, not yet end to end. Each stage is measured on the drive up to the merge: the
gate, SAM 3, the merge radius against the answer key, and the sentence step on 22 instructions.
The query part (task score, `find`, `reject`) is tested on made-up data and a few photos. Running
sentences on the replayed drive, and checking that the first hit lands on the right marked object
and how far off it is, is T6.8, M6's acceptance test, in the next two weeks (slide 11).

**My answer.** "Tested, and the plan is to run the whole thing" is the right direction but too
vague. Say "no, not yet" first, then which parts are measured and that T6.8 is next.

### Q17. "How do you know 8 to 3 is real?"

**Model answer.** Against a hand-made answer key: 16 real objects marked on a top-down LiDAR map
of the drive and checked against the photos, made without using any of the code being tested
(T6.4e). The scorer counts duplicates, false merges and misses against it (`score_drive.py`). The
result held on a second drive, lined up to the first with ICP: 2 to 1. Honest limit: one lab, two
drives, 16 objects and a handful of duplicates, so a difference of one is noise. The map's scale
has no tape-measure check.

**My answer.** I did not know. This is slide 10's main claim, so it is a priority.

### Q18. "Why a small local model, not a big one like GPT?"

**Model answer.** Two reasons:

1. **It fits the box.** One shared 16 GB GPU also runs SAM 3, CLIP, AnyGrasp and Whisper.
   Upstream's Qwen3-Omni does not fit. The 1.5B model replies in about 0.3 s.
2. **It is local.** No network on the robot, no API key, no budget, and no images or words leave
   the box.

**My answer.** The GPU reason was right. I missed the second: it runs without internet or an API.

### Q19. "What does 20 of 22 mean?"

**Model answer.** 22 instructions, written and frozen before the run, of six kinds: in the list,
synonym, attribute ("the red bottle"), indirect ("I want to sit down"), relation, not in the list.
A row is right if the model's first target is an accepted class. Qwen2.5-1.5B: 20 of 22 by hand
(19 by the automatic check). The CLIP fall-back alone: 13 of 22 by hand. The 0.5B model: 12 of 22
automatic, so 1.5B is the default.

**My answer.** Mostly right: 22 instructions, 20 correct classes, fall-back 13. I left out that the
set was frozen before the run and covered six kinds. That is what makes the number fair.

### Q20. "Is the graph built while the robot drives?"

**Model answer.** Not yet. Today it is built offline from a recording of a drive. Building it live
while the robot explores is next (T7.2, T7.5). Slide 9 says this.

**My answer.** I said yes. It is no: offline from a recording, live is the next step.

### Round 4 score

About 1.5 of 5. Q19 mostly right, Q18 half, Q16 a quarter, Q17 and Q20 wrong or not answered.

### Code issues found in round 4 (none changed)

None.

---

## Overall: what to revisit

Total about 5.75 of 20. The single biggest gap is the line between what the whole system does
(gaze, speech, grasp) and what the memory graph does (photos in, ranked objects out, sentence to
classes by text only). Several answers described the whole system where the question was about
one part (Q12, Q20). For the talk, the most urgent points are the ones on my slides:

- **Slide 9:** the gate (1 m or 45 degrees, before SAM 3, 29 of 3536 frames, 99 % saved), batched
  SAM 3 (image encoded once, 5.7 times faster), and that the graph is built offline today.
- **Slide 10:** the answer key (16 objects, marked by hand without the code), upstream's 2.5 cm vs
  our 10 cm and why (views land 4 to 9 cm apart), chair-into-desk at 15 cm, and why not appearance
  (0.81 to 0.85 vs 0.934).
- **Slide 11:** the model sees only text, the 10 s limit and CLIP fall-back, targets before related,
  `reject`, and "not yet run end to end, T6.8 next".

### My gaps, one line each

**Round 1**

- [ ] Q1. The input today is the FAST-LIVO bag `handdriven1`, not the D455. T6.2 is not recorded.
- [ ] Q1. Photos are kept to show the best view and to lift things back to 3D (depth and `K`).
- [ ] Q1. A hit holds id, label, kind, task score, 3D centre and size, sightings, best photo and box.
- [ ] Q2. Depth: project the LiDAR cloud into the camera, keep the nearest point per pixel.
- [ ] Q2. Pose chain: `T_world_imu @ T_imu_lidar @ inv(T_cam_lidar)`, read right to left.
- [ ] Q2. Occlusion filter: clear a pixel if one 10 % nearer is in its 7 x 7 block. Chair z -0.02 to 0.58.
- [ ] Q3. Pose half (1 m or 45 degrees, before SAM 3) and label half (nothing after S2, after SAM 3).
- [ ] Q3. 29 of 3536 frames, 99.2 % of SAM 3 time saved. Lost: a target coming into view adds no photo.
- [ ] Q3. `commit` waits for S12 so the last pose always belongs to a stored photo.
- [ ] Q4. Image encoder once, text once, per-phrase heads batched. 16 per pass. 9.7 s to 1.69 s at 40.
- [ ] Q4. Match check: 7 photos, median mask overlap 0.999, scores within 0.03.
- [ ] Q5. Only grow because class id = position. Upstream built ids from a `set`.
- [ ] Q5. A new target is appended and prompted from the next photo on.

**Round 2**

- [ ] Q6. Erode because edge pixels carry the wall's depth and drag the chair's points to the wall.
- [ ] Q7. One owner per pixel, or one depth pixel becomes a point in two objects that then overlap.
- [ ] Q8. Pixel + depth + `K` gives a camera-frame point. `T_world_cam` moves it into the map.
- [ ] Q9. Upstream 2.5 cm. Our two views of one object land 4 to 9 cm apart, so 8 duplicates.
- [ ] Q10. Same model chairs 0.81 to 0.85 vs same chair 0.934. Appearance only: 12 of 16 missed.

**Round 3**

- [ ] Q11. kappa is a minimum: each object keeps at least min(3, photos that saw it). Upstream 1: one view.
- [ ] Q12. The language model sees only text: the class list and the sentence. Returns targets and related in JSON.
- [ ] Q13. 10 s limit, then the CLIP fall-back. Upstream waits forever, so one stuck reply hangs the task.
- [ ] Q14. Ranking is the task score (object image vector vs sentence vector), not detector confidence.
- [ ] Q15. Targets always before related. `reject` stops the robot driving back to a wrong object.

**Round 4**

- [ ] Q16. Not yet end to end. Stages measured up to the merge. T6.8 is next, the acceptance test.
- [ ] Q17. Hand-made answer key of 16 objects, made without the code. Second drive 2 to 1. Small: one is noise.
- [ ] Q18. Fits the shared 16 GB GPU, and local: no network, no API key, nothing leaves the box.
- [ ] Q19. 22 instructions frozen before the run, six kinds. 1.5B 20 of 22, fall-back 13 of 22.
- [ ] Q20. Built offline from a recording today. Live building is T7.2.

### All code issues, ranked

| # | Issue | Where | Kind |
|---|---|---|---|
| 1 | Two photo counts (26 stand-in, 29 exact gate) quoted in different places | `run_drive.py:13`, progress report §3.5 | Presentation consistency |
