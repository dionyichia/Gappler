"""The memory graph (M6): objects and the anchor photos that saw them.

A Python library, not a ROS node. A node will use it later (T7.2). The stages
follow HiCo-Nav's construction pipeline, S0 to S13, in
docs/hico-nav/hico-nav-github-docs/cmg_construction_pipeline.md:

    stage_types.py         the data passed between stages (S0-S9)
    config.py              every tuning constant, one place
    replay_loader.py       S0  a recording becomes posed observations
    detection_filter.py    S2  drop detections that should never become objects
    anchor_gate.py         S3  is this photo worth keeping
    sam3_adapter.py        S1 and S4 from SAM 3: detections with masks, then S2 and S5
    segmentation_service_client.py  S1 and S4 from the shared SAM 3 over ROS, for the live graph (T6.13)
    masks.py               S4 erosion, S5 mask cleanup
    image_feature.py       S6  crop, encode, normalise (the encoder is plugged in)
    clip_encoder.py        S6  the real encoder, open_clip ViT-B-32, images and text (needs torch)
    geometry.py            S7 back-projection, S8 cloud cleanup and 3D box, S9 range
    association.py         S10 overlap score and the match decision
    object_store.py        S11 insert or merge: the object entries, fused over sightings
    anchor_store.py        S12 the stored photos: image, depth, intrinsics, pose, object boxes
    cleanup.py             S13 every N photos: denoise the objects, prune redundant anchors
    task.py                the task: its text feature, target and related classes, the score
    target_finder.py       the query: objects that answer the task, their best photo, rejections
    query.py               ask the graph: a sentence in, ranked objects with positions out (T6.8)
    anchor_object_graph.py the graph: anchors, objects, the edges between them
    run_photo.py           S0 to S11 on recorded photos, a 3D view (Rerun), and test fixtures
    run_drive.py           a whole drive through S3 and S1 to S6 once on the GPU, saved for T6.4's tuning
    score_drive.py         replay a saved drive on a CPU and score it against the ground truth (T6.4)
    recording_check.py     is a lab recording usable here (T6.2a), see RECORDING_SPEC.md

Only anchor_object_graph.py is stdlib-only. The stage modules need numpy and
scipy, so this file imports nothing, and the graph stays usable without them.

Provisional name and home (2026-10-05). "memory_graph" is a temporary name. It
will be renamed when this code is integrated into the navigation module. Where
it lives is open decision D-MG4 in docs/MEMORY_GRAPH_DESIGN.md. Moving or
renaming the folder later means updating the `memory_graph.` imports and the
L0 line in bench/run.sh.
"""
