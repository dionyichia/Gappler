"""Every tuning constant of the memory graph, in one place (T6.3a).

Defaults are HiCo-Nav's values from cfg/hm3d.yaml at commit ffc1517, or the
constant upstream hardcodes, unless the comment says otherwise. Upstream ran in
a simulator with a 120 degree, 640x640 camera. Ours is a D455, so expect T6.4
to retune several of these on the recorded drive.

Override from a dict or a YAML file:

    cfg = MemoryGraphConfig.from_dict({"sim_threshold": 0.7})
    cfg = MemoryGraphConfig.load("my_overrides.yaml")    # needs PyYAML

An unknown key is an error, so a typo cannot silently fall back to a default.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, fields, replace
from typing import Any, Mapping, Tuple


# TENTATIVE (Zongzhe, 2026-10-20, T6.7c): 30 phrases, all ScanNet200 names as HiCo-Nav
# spells them (data/scannet200_classes_ori.txt), so "tv_monitor" keeps upstream's spelling.
# 23 fired at 0.5 or more on the lab test photos, the other 7 (bottle, computer tower,
# keyboard, laptop, mouse, table, whiteboard) are things a lab or the grasp tasks hold.
# Left out on purpose: umbrella words that fire on everything ("furniture", "seat"), one of
# each synonym pair ("couch", "trash bin", "purse", "ceiling light"), and bg_classes.
# 30 because batched SAM 3 costs about 0.2 s + 0.04 s per phrase per photo on the lab box
# GPU: docs/bench-runs/2026-10-20-labbox-t6.3c-sam3-batched-timing.txt. Check it against
# the lab's real objects once T6.2 records the lab and T6.4e lists them.
BASE_VOCABULARY: Tuple[str, ...] = (
    "bag", "bench", "book", "bottle", "box", "cabinet", "chair", "clothes",
    "computer tower", "cup", "cushion", "desk", "door", "keyboard", "laptop", "light",
    "mouse", "paper", "poster", "power outlet", "shelf", "sign", "sofa", "stool",
    "table", "tissue box", "trash can", "tv_monitor", "whiteboard", "window",
)


@dataclass(frozen=True)
class MemoryGraphConfig:
    # ---- S1 detection -----------------------------------------------------
    # The phrases SAM 3 is prompted with on every photo, before any task adds
    # its own. A class id is a phrase's position, so only append to this list.
    base_vocabulary: Tuple[str, ...] = BASE_VOCABULARY

    # SAM 3's own score cut. S2 keeps a target class down to this score, so SAM 3 must
    # not drop it first (T6.3c item 3). The service refuses less than its lowest_min_score
    # (shared_services/shared_services_config.yaml). Read by run_photo.py, run_drive.py
    # and segmentation_service_client.py.
    sam3_min_score: float = 0.15
    # Phrases per request to the segmentation service. A glasses request waits for one of
    # these at most, about 0.5 s at 8 (T6.13): more only makes the glasses wait longer. How many
    # share a SAM 3 pass is the service's own setting (max_prompts_per_pass).
    # Read by segmentation_service_client.py.
    segment_words_per_request: int = 8
    # Phrases per SAM 3 pass when the offline scripts load their own SAM 3. 16 was the fastest
    # and holds 13 GB of GPU memory (T6.13), fine with nothing else on the card.
    # Read by run_photo.py (build_sam3), which run_drive.py uses too.
    offline_words_per_pass: int = 16
    # Words whose SAM 3 features they keep: more than the vocabulary, so none is encoded twice.
    # Read by run_photo.py (build_sam3).
    offline_remembered_words: int = 64
    # How long to wait for one reply before the photo is dropped. TENTATIVE 10 s
    # (2026-12-27, T6.13): one request takes about 0.6 s and may wait behind others.
    # Read by segmentation_service_client.py.
    segment_timeout_s: float = 10.0

    # ---- S2 detection filtering -------------------------------------------
    bg_classes: Tuple[str, ...] = ("wall", "floor", "ceiling", "carpet", "rug", "bath mat")
    skip_bg: bool = True
    # A box smaller than this fraction of the image area is dropped.
    min_box_area_ratio: float = 0.0001
    # Below this confidence a detection is dropped, unless its label is a target.
    confidence_threshold: float = 0.3

    # ---- S3 anchor gate ---------------------------------------------------
    # Upstream hardcodes 1 m and 45 degrees (map.py:513).
    gate_translation_m: float = 1.0
    gate_rotation_rad: float = math.pi / 4

    # ---- S4 and S5 masks --------------------------------------------------
    # Erode each mask by one pixel (keep a pixel only if its 3x3 block is set).
    erode_masks: bool = True
    # A mask is dropped if its area is below min(ratio * H * W, threshold px).
    mask_area_threshold_px: int = 25
    mask_area_ratio: float = 0.0001
    # A mask is dropped if its IoU with an already kept mask is above this.
    mask_iou_threshold: float = 0.9
    # Box j counts as inside box i when overlap / area_j > inner and
    # overlap / area_i < outer. Then mask j is cut out of mask i.
    # Upstream hardcodes 0.8 and 0.7 (map_utils.py:295).
    contain_inner_ratio: float = 0.8
    contain_outer_ratio: float = 0.7
    # Then a pixel still in two masks stays only in the more confident one.
    # Not upstream. Chosen 2026-10-21 (Zongzhe, T6.3), see masks.one_owner_per_pixel.
    mask_one_owner_per_pixel: bool = True

    # ---- S6 image feature -------------------------------------------------
    # Crop padding per side as a fraction of the box's width and height.
    # Not upstream: upstream pads a fixed 20 px, which does not scale with
    # resolution. 0.1 is a starting guess, tuned in T6.4.
    crop_pad_ratio: float = 0.1
    # The encoder, read by clip_encoder.py. Upstream's model (map/map.py:96),
    # D-MG7. Vectors from different models cannot be mixed in one graph.
    clip_model: str = "ViT-B-32"
    clip_pretrained: str = "laion2b_s34b_b79k"
    # "auto" is the GPU if there is one, else the CPU. Or "cuda", "cpu".
    clip_device: str = "auto"
    # Crops encoded per model call, so a busy photo cannot fill the GPU.
    clip_batch_size: int = 64

    # ---- S7 back-projection -----------------------------------------------
    # A mask with fewer valid depth pixels than this gives no object.
    min_points: int = 16
    # Cap on points per object before the pose transform (every k-th point).
    max_points: int = 5000

    # ---- S8 point-cloud cleanup and 3D box --------------------------------
    voxel_size_m: float = 0.02
    dbscan_remove_noise: bool = True
    dbscan_eps_m: float = 0.1
    dbscan_min_points: int = 10
    # If the largest cluster has fewer points than this, keep the cloud as is.
    dbscan_min_cluster_keep: int = 5
    # A candidate whose box is smaller than this is dropped (pointcloud.py:138).
    min_box_volume_m3: float = 1e-6

    # ---- S9 range filter --------------------------------------------------
    # Objects whose box centre is further than this from the camera are dropped.
    # Upstream's 6 m comes from simulated depth. Check it against the D455.
    max_object_distance_m: float = 6.0

    # ---- S10 association --------------------------------------------------
    # A candidate point "overlaps" an object if the object has a point this close.
    # Upstream hardcodes 2.5 cm (pointcloud.py:672). 10 cm since 2026-10-22 (Zongzhe,
    # T6.4): with sparse LiDAR depth and two views of one object 4 to 9 cm apart, 2.5 cm
    # left most real objects as several entries. On the handdriven1 drive 10 cm cut
    # duplicates from 8 to 3 with no false merges and no new misses. On a second drive
    # it also cut them, and 15 cm started merging a chair into the desk beside it.
    # docs/bench-runs/2026-10-21-labbox-t6.4-drive-run.txt, D-MG2.
    match_radius_m: float = 0.10
    # score = (1 + phys_bias) * overlap + (1 - phys_bias) * appearance
    phys_bias: float = 0.5
    # A candidate merges into its best object only above this score.
    sim_threshold: float = 0.6
    # "greedy": upstream. Each candidate takes its best object, so two
    #           candidates from one photo can merge into the same object.
    # "one_to_one": each object takes at most one candidate per photo.
    # Decided 2026-10-07: greedy (D-MG8 in docs/MEMORY_GRAPH_DESIGN.md). T6.4 may
    # compare the two on the recorded drive.
    association_mode: str = "greedy"

    # ---- S12 anchor storage -----------------------------------------------
    # The size a photo is stored at, upstream's prompt_h and prompt_w. 448x448
    # squashes a 16:9 D455 image. The intrinsics are rescaled to match, so the
    # geometry stays right. 0 keeps the camera's own size on that side.
    anchor_height: int = 448
    anchor_width: int = 448

    # ---- S13 periodic clean-up --------------------------------------------
    # Run the clean-up after this many stored photos. Upstream hardcodes 10
    # (map.py:899).
    cleanup_every_photos: int = 10
    # kappa: how many photos to keep per object when pruning, if it has that
    # many. Upstream's 1 keeps a single view of each object, so one bad view
    # leaves the object with no usable photo. TENTATIVE 3 (Zongzhe, 2026-10-21,
    # D-MG1 in docs/MEMORY_GRAPH_DESIGN.md): about 2.6 times the photos of
    # kappa 1 on the section 6 benchmark. Check it on the recorded drive (T6.4).
    prune_kappa: int = 3
    # An object's cloud is left as it was if denoising would leave fewer points
    # than this (pointcloud.py:787).
    denoise_min_points: int = 4

    # ---- Reasoning layer: instruction -> target and related classes (T6.7b)
    # A local text model, decided in T6.6. 1.5B (Zongzhe, 2026-10-23, T6.7): on the
    # 22 written instructions it named the right class 20 times by hand, 0.5B 12
    # times as scored (docs/bench-runs/2026-10-23-labbox-t6.7-reasoning-check.txt).
    # About 3 GB of GPU memory in float16 and 0.3 s per reply, once per task. The
    # voice path still loads 0.5B (aria/aria_app/services/prompt_extractor.py).
    reasoning_model: str = "Qwen/Qwen2.5-1.5B-Instruct"
    # "auto" is cuda if torch sees a GPU, else cpu.
    reasoning_device: str = "auto"
    # How long to wait for the reply before falling back to CLIP. Upstream waits
    # with no limit. TENTATIVE 10 s (Zongzhe, 2026-10-22): the call runs once, at
    # the start of a task, so a few seconds is fine. A hang is not.
    reasoning_timeout_s: float = 10.0
    reasoning_max_new_tokens: int = 96
    # At most this many classes are taken from the reply. Every class added to
    # the vocabulary costs SAM 3 about 0.04 s per photo (T6.3c), so a reply that
    # lists the whole vocabulary must not be taken as it is.
    reasoning_max_targets: int = 3
    reasoning_max_related: int = 5
    # A name the model gives that means a class already in the list is read as that
    # class, so one kind of object keeps one name (T6.7: 1.5B added couch and bin as
    # new classes). name -> list class. The class must be in base_vocabulary, so a
    # typo is an error, not a silent new class. A name may not be a list class itself.
    # A config that changes base_vocabulary sets this to match, () for none.
    class_synonyms: Tuple[Tuple[str, str], ...] = (
        ("couch", "sofa"), ("settee", "sofa"),
        ("bin", "trash can"), ("trash bin", "trash can"), ("rubbish bin", "trash can"),
        ("garbage can", "trash can"), ("wastebasket", "trash can"),
        ("tv", "tv_monitor"), ("television", "tv_monitor"), ("monitor", "tv_monitor"),
        ("screen", "tv_monitor"), ("pc", "computer tower"),
    )
    # The fall-back when the reply is unusable, after upstream's rule (map/map.py:193):
    # the vocabulary classes within this fraction of the best text similarity to
    # the instruction, at most top_k of them, best first. Upstream makes them all
    # targets. Here only the best is the target and the rest are related (Zongzhe,
    # 2026-10-23, T6.7): "take me to the door" gave door and window as targets, so
    # the robot would have searched for windows too.
    fallback_ratio: float = 0.95
    fallback_top_k: int = 5

    def __post_init__(self) -> None:
        if self.association_mode not in ("greedy", "one_to_one"):
            raise ValueError(f"association_mode must be 'greedy' or 'one_to_one', got {self.association_mode!r}")
        if not 0.0 <= self.phys_bias <= 1.0:
            raise ValueError("phys_bias must be in [0, 1]")
        if self.segment_words_per_request < 1 or self.segment_timeout_s <= 0:
            raise ValueError("segment_words_per_request must be at least 1 and segment_timeout_s positive")
        if self.clip_batch_size < 1:
            raise ValueError("clip_batch_size must be at least 1")
        if self.cleanup_every_photos < 1 or self.prune_kappa < 1:
            raise ValueError("cleanup_every_photos and prune_kappa must be at least 1")
        if self.anchor_height < 0 or self.anchor_width < 0:
            raise ValueError("anchor_height and anchor_width must be 0 or more")
        from memory_graph.vocabulary import name_key, normalise   # the spellings Vocabulary compares under

        phrases = [normalise(p) for p in self.base_vocabulary]
        if any(not p for p in phrases):
            raise ValueError("base_vocabulary has an empty phrase")
        # Compared with "_" read as a space, as a model's reply is: "tv monitor" and
        # "tv_monitor" in one list would leave a reply unable to tell them apart.
        keys = [name_key(p) for p in phrases]
        repeated = sorted({k for k in keys if keys.count(k) > 1})
        if repeated:
            raise ValueError(f"base_vocabulary repeats {repeated}")
        background = sorted(set(phrases) & {normalise(b) for b in self.bg_classes})
        if background:
            raise ValueError(f"base_vocabulary has background classes {background}, which S2 drops")
        if self.reasoning_timeout_s <= 0 or self.reasoning_max_new_tokens < 1:
            raise ValueError("reasoning_timeout_s and reasoning_max_new_tokens must be positive")
        if self.reasoning_max_targets < 1 or self.reasoning_max_related < 0 or self.fallback_top_k < 1:
            raise ValueError("reasoning_max_targets and fallback_top_k must be at least 1, "
                             "reasoning_max_related at least 0")
        if not 0.0 < self.fallback_ratio <= 1.0:
            raise ValueError("fallback_ratio must be in (0, 1]")
        base_keys = set(keys)
        names = [name_key(name) for name, _ in self.class_synonyms]
        if any(not n for n in names) or len(set(names)) != len(names):
            raise ValueError("class_synonyms has an empty or repeated name")
        missing = sorted({cls for _, cls in self.class_synonyms if name_key(cls) not in base_keys})
        if missing:
            raise ValueError(f"class_synonyms points at classes not in base_vocabulary: {missing}. "
                             "A config that changes base_vocabulary must set class_synonyms to match")
        shadowed = sorted(set(names) & base_keys)
        if shadowed:
            raise ValueError(f"class_synonyms renames classes that are in base_vocabulary: {shadowed}")
        for name in ("voxel_size_m", "dbscan_eps_m", "match_radius_m", "gate_translation_m"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive")

    @classmethod
    def from_dict(cls, values: Mapping[str, Any]) -> "MemoryGraphConfig":
        known = {f.name for f in fields(cls)}
        unknown = sorted(set(values) - known)
        if unknown:
            raise KeyError(f"unknown memory graph config keys: {unknown}")
        values = dict(values)
        for name in ("bg_classes", "base_vocabulary"):
            if name in values:
                values[name] = tuple(values[name])
        if "class_synonyms" in values:  # a mapping or a list of pairs, as YAML gives either
            pairs = values["class_synonyms"]
            pairs = pairs.items() if isinstance(pairs, Mapping) else pairs
            values["class_synonyms"] = tuple((str(a), str(b)) for a, b in pairs)
        return replace(cls(), **values)

    @classmethod
    def load(cls, path: str) -> "MemoryGraphConfig":
        import yaml  # only needed for this path

        with open(path) as f:
            return cls.from_dict(yaml.safe_load(f) or {})
