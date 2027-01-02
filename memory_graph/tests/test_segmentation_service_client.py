"""The graph's client of the segmentation service, with a stand-in reply: no ROS, no SAM 3 (T6.13).

The same client against the real service node is in
shared_services/segmentation/test_segmentation_service.py, which needs ROS.
"""

import unittest
from types import SimpleNamespace as Msg

from memory_graph.tests import _requires_numpy  # noqa: F401  (skips without numpy)

import numpy as np

from memory_graph.config import MemoryGraphConfig
from memory_graph.sam3_adapter import detect
from memory_graph.segmentation_service_client import SegmentationServiceClient

H, W = 40, 60
RGB = np.zeros((H, W, 3), np.uint8)


def found(prompt_index, score, x=10, y=5, w=8, h=6, pad=0):
    """A Detection message whose mask is the box. pad adds bytes at the end of each row."""
    mask = np.zeros((H, W + pad), np.uint8)
    mask[y:y + h, x:x + w] = 1
    return Msg(prompt_index=prompt_index, score=score,
               mask=Msg(height=H, width=W, step=W + pad, data=mask.tobytes()),
               bbox=Msg(x_offset=x, y_offset=y, width=w, height=h))


def reply(*detections, success=True, message=""):
    return Msg(success=success, message=message, detections=list(detections))


class FakeClient(SegmentationServiceClient):
    """The real splitting and reading, with the ROS call replaced by `answer(words)`."""

    def __init__(self, answer, **cfg):
        self.cfg = MemoryGraphConfig(**cfg)
        self.answer, self.requests = answer, []

    def _ask(self, rgb, words):
        self.requests.append(list(words))
        return self.answer(words)


class SplittingTest(unittest.TestCase):
    def test_30_words_are_4_requests_and_answers_stay_in_word_order(self):
        words = [f"word {i}" for i in range(30)]
        # each word finds one object whose score says which word it was
        client = FakeClient(lambda ws: reply(*[found(i, int(w.split()[1]) / 100)
                                               for i, w in enumerate(ws)]))
        results = client.process_text_prompts(RGB, words)
        self.assertEqual([len(r) for r in client.requests], [8, 8, 8, 6])
        self.assertEqual([round(float(r["scores"][0]) * 100) for r in results], list(range(30)))

    def test_words_per_request_comes_from_the_config(self):
        client = FakeClient(lambda ws: reply(), segment_words_per_request=2)
        client.process_text_prompts(RGB, ["a", "b", "c"])
        self.assertEqual(client.requests, [["a", "b"], ["c"]])

    def test_no_words_no_request(self):
        client = FakeClient(lambda ws: reply())
        self.assertEqual(client.process_text_prompts(RGB, []), [])
        self.assertEqual(client.requests, [])


class ReadingTest(unittest.TestCase):
    def test_a_word_with_no_match_in_the_middle(self):
        client = FakeClient(lambda ws: reply(found(2, 0.9), found(0, 0.8), found(0, 0.4)))
        results = client.process_text_prompts(RGB, ["cup", "sofa", "table"])
        self.assertEqual([len(r["scores"]) for r in results], [2, 0, 1])
        self.assertEqual(results[1]["masks"].shape, (0, H, W))

    def test_boxes_are_pixel_corners_and_masks_bool(self):
        client = FakeClient(lambda ws: reply(found(0, 0.9, x=10, y=5, w=8, h=6, pad=4)))
        [r] = client.process_text_prompts(RGB, ["cup"])
        np.testing.assert_array_equal(r["boxes"], [[10, 5, 18, 11]])
        self.assertEqual((r["masks"].dtype, r["masks"].shape), (np.dtype(bool), (1, H, W)))
        self.assertTrue(r["masks"][0, 5:11, 10:18].all())
        self.assertEqual(r["masks"].sum(), 48)

    def test_detect_reads_it_unchanged(self):
        client = FakeClient(lambda ws: reply(found(1, 0.9), found(0, 0.2)))
        dets = detect(client, RGB, ["cup", "table"])
        self.assertEqual(dets.label, ["cup", "table"])
        np.testing.assert_allclose(dets.conf, [0.2, 0.9])

    def test_an_answer_for_a_word_not_asked_is_an_error(self):
        client = FakeClient(lambda ws: reply(found(1, 0.9)))
        with self.assertRaises(RuntimeError):
            client.process_text_prompts(RGB, ["cup"])


class FailureTest(unittest.TestCase):
    """A failed request drops the photo. It must never look like "nothing found"."""

    def test_one_refused_request_drops_the_photo(self):
        def answer(words):
            return reply(success=False, message="CUDA out of memory") if "c" in words else reply()

        client = FakeClient(answer, segment_words_per_request=2)
        with self.assertRaisesRegex(RuntimeError, "CUDA out of memory"):
            client.process_text_prompts(RGB, ["a", "b", "c", "d", "e", "f"])
        self.assertEqual(client.requests, [["a", "b"], ["c", "d"]])   # and asks no more

    def test_a_timeout_drops_the_photo(self):
        def answer(words):
            raise TimeoutError("no reply")

        with self.assertRaises(TimeoutError):
            FakeClient(answer).process_text_prompts(RGB, ["a"])


if __name__ == "__main__":
    unittest.main()
