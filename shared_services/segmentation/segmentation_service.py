#!/usr/bin/env python3
"""The segmentation service: owns the only SAM 3 and answers Segment requests (T2.1).

A caller sends one rgb8 image and one prompt or a list of them, optionally with aligned depth and
CameraInfo. The reply lists every detection, best score first, each with the word it answers
(segmentation_interfaces/srv/Segment.srv). The same request always gets the same answer, whoever
asked before: the last photos' and words' features are kept only to save time (sam3_batched.py). The service
knows nothing about the arm, the glasses or the base: picking one detection is the caller's job.

    source shared_services/shared_services_env.sh
    python shared_services/segmentation/segmentation_service.py

It refuses to start if another segmentation service is already on the same ROS channel, loading
or serving, so SAM 3 is never loaded twice. Start it once, on its own: launchers start only their client.

Requests are answered one at a time, in order (one thread), so the GPU runs one SAM 3 call at
a time. The maths is in segmentation_logic.py. How many words share one SAM 3 pass can change while
it runs: fewer take less GPU memory. The change waits for the request being answered:

    ros2 param set /segmentation_service max_prompts_per_pass 1

Settings: shared_services_config.yaml, and the
service name in shared/global_config.yaml `services:`.
"""

import sys
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Point
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from segmentation_interfaces.msg import Detection as DetectionMsg
from segmentation_interfaces.srv import Segment
from sensor_msgs.msg import Image, RegionOfInterest

from gappler_common import config, path
from sam3_batched import BatchedSam3
from segmentation_logic import (DEPTH_ENCODINGS, Detection, centroid_on_mask, cutoff,
                                depth_in_metres, detections_for_words, requested_words)

CFG = config("shared_services", "segmentation_service")
SERVICE_NAME = CFG["services"]["segmentation_segment"]
NODE_NAME = "segmentation_service"

def image_to_array(msg: Image, dtype, channels: int) -> np.ndarray:
    """An Image message's pixels as an array, H x W (x channels). Copes with padded rows."""
    itemsize = np.dtype(dtype).itemsize
    if msg.is_bigendian and itemsize > 1:
        raise ValueError(f"{msg.encoding} image is big-endian, which is not supported")
    row_bytes = msg.width * channels * itemsize
    if msg.step < row_bytes or len(msg.data) < msg.step * msg.height:
        raise ValueError(
            f"{msg.encoding} image data is too short for {msg.width}x{msg.height} "
            f"(step {msg.step}, {len(msg.data)} bytes)"
        )
    rows = np.frombuffer(msg.data, np.uint8, msg.step * msg.height).reshape(msg.height, msg.step)
    pixels = np.ascontiguousarray(rows[:, :row_bytes]).view(dtype)
    shape = (msg.height, msg.width, channels) if channels > 1 else (msg.height, msg.width)
    return pixels.reshape(shape)


def read_request(request: Segment.Request):
    """The request's words, rgb array, depth in metres (or None) and K. Raises on bad input."""
    words = requested_words(request.prompt, request.prompts)
    image = request.image
    if image.encoding != "rgb8":
        raise ValueError(f"image encoding {image.encoding!r} not supported, send rgb8")
    rgb = image_to_array(image, np.uint8, 3)

    depth_m = None
    depth = request.depth
    if depth.width:
        if depth.encoding not in DEPTH_ENCODINGS:
            raise ValueError(
                f"depth encoding {depth.encoding!r} not supported, "
                f"expected one of {sorted(DEPTH_ENCODINGS)}"
            )
        if (depth.width, depth.height) != (image.width, image.height):
            raise ValueError(
                f"depth is {depth.width}x{depth.height} but the image is "
                f"{image.width}x{image.height}: send depth aligned to the image"
            )
        dtype = DEPTH_ENCODINGS[depth.encoding][0]
        depth_m = depth_in_metres(image_to_array(depth, dtype, 1), depth.encoding)
    k = list(request.camera_info.k)
    return words, rgb, depth_m, k


def detection_to_msg(det: Detection, header) -> DetectionMsg:
    msg = DetectionMsg()
    msg.mask = Image(header=header, height=det.mask.shape[0], width=det.mask.shape[1],
                     encoding="mono8", step=det.mask.shape[1],
                     data=det.mask.astype(np.uint8).tobytes())
    msg.score = det.score
    x, y, w, h = det.bbox
    msg.bbox = RegionOfInterest(x_offset=x, y_offset=y, width=w, height=h)
    msg.area_px = det.area_px
    msg.u, msg.v = det.u, det.v
    msg.depth_m = det.depth_m
    msg.has_point = det.point is not None
    if det.point is not None:
        msg.point = Point(x=det.point[0], y=det.point[1], z=det.point[2])
    msg.prompt_index = det.prompt_index
    return msg


class Sam3(BatchedSam3):
    """SAM 3 for still images, one word or many (sam3_batched.py), built here so the service does
    not depend on any subsystem.
    Same settings as aria's wrapper (aria/aria_app/services/object_recognition/sam3_model.py),
    which goes once aria calls this service. Imported inside, so tests with a stand-in need
    neither torch nor SAM 3."""

    def __init__(self, weights: str, min_score: float, precision: str, max_prompts_per_pass: int,
                 remembered_photos: int, remembered_words: int, compile_mask_head: bool):
        import os

        import sam3
        import torch
        from sam3 import build_sam3_image_model
        from sam3.model.sam3_image_processor import Sam3Processor

        if torch.cuda.is_available():
            torch.backends.cuda.matmul.allow_tf32 = True
            torch.backends.cudnn.allow_tf32 = True
            # model_precision (shared_services_config.yaml), switched on once and never off. A
            # `with` block per call was tried (2026-10-13) and cost ~30% throughput: leaving it clears
            # autocast's cache of bfloat16 weights, so every call re-casts all of SAM 3.
            # ponytail: autocast is per thread. It covers the main thread, where rclpy.spin runs
            # every callback. With a MultiThreadedExecutor, enter it in each worker thread too.
            # It also applies to anything else this process runs on the GPU.
            if precision != "float32":
                torch.autocast("cuda", dtype=getattr(torch, precision)).__enter__()
        bpe = os.path.join(os.path.dirname(sam3.__file__), "assets/bpe_simple_vocab_16e6.txt.gz")
        model = build_sam3_image_model(bpe_path=bpe, load_from_HF=False, checkpoint_path=weights)
        # SAM 3 drops results below its own threshold, so a request can raise min_score above this
        # but not lower it.
        super().__init__(Sam3Processor(model, confidence_threshold=min_score), max_prompts_per_pass,
                         remembered_photos, remembered_words)
        if compile_mask_head:
            head = model.segmentation_head
            head.forward = torch.compile(head.forward)
            # The compiling happens on the first calls, once per number of words in a pass. Do it now, on an
            # empty photo, so no caller waits. [unverified] above 1: a smaller last pass may compile again.
            blank = np.zeros((480, 640, 3), np.uint8)
            for _ in range(2):
                self.process_text_prompt(blank, "box")
                self.process_text_prompts(blank, ["box"] * max_prompts_per_pass)
            self._photos.clear()


def another_server_running(node: Node, timeout_sec: float = 3.0, name: str = NODE_NAME) -> bool:
    """True if a segmentation service node is already on the channel, loading or serving.

    Looks for the node name, not the service: the node appears before SAM 3 loads (~20 s) and the
    service only after, so a second start during loading is refused too. The service still
    appears only once it can answer, so wait_for_service keeps meaning "ready" for clients.
    Waits up to timeout_sec for discovery.
    """
    # ponytail: two starts within the same timeout_sec can both pass. An OS file lock would close
    # that, but only on one machine. Add one if it ever happens.
    deadline = time.monotonic() + timeout_sec
    while True:
        if any(n == name for n, _ in node.get_node_names_and_namespaces()):
            return True
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.1)


class SegmentationService(Node):
    def __init__(self, model=None, min_score=None, max_detections=None, lowest_min_score=None):
        super().__init__(NODE_NAME)   # visible from here on, which the start-up guard relies on
        self.min_score = CFG["min_score"] if min_score is None else min_score
        self.max_detections = CFG["max_detections"] if max_detections is None else max_detections
        self.lowest_min_score = CFG["lowest_min_score"] if lowest_min_score is None else lowest_min_score
        if self.min_score < self.lowest_min_score:
            raise ValueError(f"min_score {self.min_score:g} is under lowest_min_score "
                             f"{self.lowest_min_score:g}, where SAM 3 drops everything")
        words_per_pass = self.declare_parameter("max_prompts_per_pass", CFG["max_prompts_per_pass"]).value
        if model is None:
            self.get_logger().info("Loading SAM 3...")
            model = Sam3(str(path("sam3_weights")), self.lowest_min_score, CFG["model_precision"],
                         words_per_pass, CFG["remembered_photos"], CFG["remembered_words"],
                         CFG["compile_mask_head"])
        self.model = model
        self.add_on_set_parameters_callback(self.on_parameters)
        self.create_service(Segment, SERVICE_NAME, self.segment)
        self.get_logger().info(f"Segmentation service ready on {SERVICE_NAME}")

    def on_parameters(self, parameters) -> SetParametersResult:
        """max_prompts_per_pass changed while running. A value the model refuses is refused here."""
        for p in parameters:
            if p.name == "max_prompts_per_pass":
                try:
                    self.model.set_max_prompts_per_pass(p.value)
                except (TypeError, ValueError) as e:
                    return SetParametersResult(successful=False, reason=str(e))
                self.get_logger().info(f"Now {p.value} words per SAM 3 pass")
        return SetParametersResult(successful=True)

    def segment(self, request: Segment.Request, response: Segment.Response) -> Segment.Response:
        start = time.monotonic()
        response.header = request.image.header
        try:
            min_score = cutoff(request.min_score, self.min_score, self.lowest_min_score)
            words, rgb, depth_m, k = read_request(request)
            if request.prompts:
                states = self.model.process_text_prompts(rgb, words)
            else:
                states = [self.model.process_text_prompt(rgb, words[0])]
            found = detections_for_words(
                states,
                min_score,
                request.max_detections or self.max_detections,
                depth_m,
                k,
                CFG["min_valid_depth_fraction"],
            )
        except Exception as e:  # a bad request or a model failure is an answer, never a crash
            response.success = False
            response.message = f"{type(e).__name__}: {e}"
            self.get_logger().warn(f"Segment failed: {response.message}")
        else:
            for d in found:
                if not centroid_on_mask(d):
                    self.get_logger().warn(
                        f"'{words[d.prompt_index]}': centroid ({d.u:.0f}, {d.v:.0f}) is off the "
                        "mask (ring or L shape?), so its 3D point is not on the object. "
                        "Callers that aim at the centroid may aim at empty space.",
                        throttle_duration_sec=5.0)
            response.detections = [detection_to_msg(d, request.image.header) for d in found]
            response.success = True
        response.inference_ms = (time.monotonic() - start) * 1000.0   # failures are timed too
        return response


def main():
    rclpy.init()
    # One service, one SAM 3: refuse before loading the model if another copy is loading or serving.
    probe = rclpy.create_node("segmentation_service_guard")
    running = another_server_running(probe)
    probe.destroy_node()
    if running:
        print(f"Not starting: a {NODE_NAME} node is already on this ROS channel, loading or "
              f"answering on {SERVICE_NAME}. Its callers use that one.", file=sys.stderr)
        rclpy.try_shutdown()
        sys.exit(1)
    node = SegmentationService()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl-C
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
