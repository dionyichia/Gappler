"""The memory graph's client of the segmentation service (T6.13).

Stands where BatchedSam3 stands: process_text_prompts(image, prompts) returns one dict per
phrase, in order, with "masks", "boxes" and "scores", so sam3_adapter.detect reads either. The
live graph uses this one, so it loads no SAM 3 of its own. The offline scripts (run_photo.py,
run_drive.py) run without ROS and keep loading theirs.

The phrases go out cfg.segment_words_per_request at a time, each request after the last reply. The
service answers in order, so a request from the glasses waits for one of these at most, not for
the whole vocabulary.

If any request fails or gets no reply in time, process_text_prompts raises and the caller drops
the whole photo: a missing answer must never look like "nothing found". Do not commit a dropped
photo to the AnchorGate.

ROS is imported only when a client is made, so this module imports and is tested anywhere.
"""

from __future__ import annotations

from typing import Any, Dict, List, Sequence

import numpy as np

from memory_graph.config import MemoryGraphConfig

# The most the request's uint8 max_detections holds. SAM 3 itself gives at most 200 per phrase
# (its query count), so nothing is cut.
MAX_DETECTIONS = 255


def results_per_word(response: Any, n_words: int, image_shape: tuple) -> List[Dict[str, np.ndarray]]:
    """A successful Segment reply as one result dict per word, in the order they were asked."""
    per_word: List[list] = [[] for _ in range(n_words)]
    for det in response.detections:
        if det.prompt_index >= n_words:
            raise RuntimeError(f"a detection for word {det.prompt_index}, but {n_words} were asked")
        per_word[det.prompt_index].append(det)
    return [
        {
            "masks": np.array([_mask(d.mask) for d in dets], dtype=bool).reshape(-1, *image_shape),
            # x, y, width, height in the message, corners here
            "boxes": np.array([(d.bbox.x_offset, d.bbox.y_offset,
                                d.bbox.x_offset + d.bbox.width, d.bbox.y_offset + d.bbox.height)
                               for d in dets], dtype=np.float32).reshape(-1, 4),
            "scores": np.array([d.score for d in dets], dtype=np.float32),
        }
        for dets in per_word
    ]


def _mask(msg: Any) -> np.ndarray:
    """A Detection's mono8 mask as bool H x W."""
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    return rows[:, :msg.width] > 0


class SegmentationServiceClient:
    """Asks the shared SAM 3 for every phrase of a photo.

    `node` is the caller's ROS node. The wait for a reply spins it, so call this from outside a
    callback: inside one it can lock up the node (T7.2 decides where the graph's work runs).
    """

    def __init__(self, node: Any, cfg: MemoryGraphConfig) -> None:
        from segmentation_interfaces.srv import Segment

        from gappler_common import config

        self.node, self.cfg = node, cfg
        self.service = node.create_client(Segment, config()["services"]["segmentation_segment"])

    def process_text_prompts(self, image: np.ndarray, prompts: Sequence[str]) -> List[Dict[str, np.ndarray]]:
        """RGB uint8 image and N phrases -> N result dicts, in order. Raises if any request fails."""
        prompts, step = list(prompts), self.cfg.segment_words_per_request
        results: List[Dict[str, np.ndarray]] = []
        for start in range(0, len(prompts), step):
            words = prompts[start:start + step]
            response = self._ask(image, words)
            if not response.success:
                raise RuntimeError(f"segmentation failed: {response.message}")
            results += results_per_word(response, len(words), image.shape[:2])
        return results

    def _ask(self, image: np.ndarray, words: List[str]) -> Any:
        """One Segment request and its reply. TimeoutError if none comes in cfg.segment_timeout_s."""
        import rclpy
        from segmentation_interfaces.srv import Segment
        from sensor_msgs.msg import Image

        if not self.service.wait_for_service(timeout_sec=self.cfg.segment_timeout_s):
            raise TimeoutError(f"{self.service.srv_name} is not up")
        pixels = np.ascontiguousarray(image, dtype=np.uint8)
        request = Segment.Request(
            image=Image(height=pixels.shape[0], width=pixels.shape[1], encoding="rgb8",
                        step=pixels.strides[0], data=pixels.tobytes()),
            prompts=words, min_score=self.cfg.sam3_min_score, max_detections=MAX_DETECTIONS)
        future = self.service.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=self.cfg.segment_timeout_s)
        if not future.done():
            self.service.remove_pending_request(future)   # a late reply is ignored
            raise TimeoutError(f"no segmentation reply in {self.cfg.segment_timeout_s:g} s")
        return future.result()
