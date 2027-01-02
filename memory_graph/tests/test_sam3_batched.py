"""The batched SAM 3 path's own logic (shared_services/segmentation/sam3_batched.py), without SAM 3.

split_outputs gets made-up forward_grounding outputs. The pass splitting is
checked with a stand-in processor and a stand-in forward. Needs torch, so it is
skipped where torch is missing. The real model runs only on the lab box (T6.3c).
"""

import unittest
import weakref

try:
    import numpy as np
    import torch
except ImportError as exc:  # pragma: no cover - depends on the machine
    raise unittest.SkipTest(f"needs numpy and torch: {exc}")

from shared_services.segmentation.sam3_batched import BatchedSam3, split_outputs

H, W = 40, 80      # the image
MH, MW = 10, 20    # the mask grid SAM 3 predicts on


def logit(p):
    return torch.logit(torch.tensor(p))


def outputs(scores, presence, boxes):
    """forward_grounding outputs for N queries with Q slots each.
    scores (N, Q) and presence (N,) are probabilities, boxes (N, Q, 4) are
    centre and size in 0 to 1. Every mask is the left half of the grid."""
    n, q = len(scores), len(scores[0])
    masks = torch.full((n, q, MH, MW), -10.0)
    masks[..., : MW // 2] = 10.0
    return {
        "pred_logits": logit(scores).reshape(n, q, 1),
        "presence_logit_dec": logit(presence).reshape(n, 1),
        "pred_boxes": torch.tensor(boxes, dtype=torch.float32),
        "pred_masks": masks,
    }


BOX = [0.5, 0.25, 0.5, 0.5]          # centred at (40, 10) px, 40 x 20 px


class SplitOutputsTest(unittest.TestCase):
    def test_one_result_per_query_in_order(self):
        out = outputs([[0.9, 0.2], [0.1, 0.1], [0.8, 0.7]], [0.99, 0.99, 0.99], [[BOX, BOX]] * 3)
        results = split_outputs(out, 0.5, (H, W))
        self.assertEqual([len(r["scores"]) for r in results], [1, 0, 2])

    def test_score_is_logit_times_presence(self):
        # 0.9 x 0.5 = 0.45 is under 0.5: the phrase is judged absent, as the processor does
        out = outputs([[0.9], [0.9]], [0.5, 0.99], [[BOX], [BOX]])
        results = split_outputs(out, 0.5, (H, W))
        self.assertEqual(len(results[0]["scores"]), 0)
        self.assertAlmostEqual(float(results[1]["scores"][0]), 0.9 * 0.99, places=5)

    def test_boxes_are_pixel_corners(self):
        results = split_outputs(outputs([[0.9]], [0.99], [[BOX]]), 0.5, (H, W))
        torch.testing.assert_close(results[0]["boxes"], torch.tensor([[20.0, 0.0, 60.0, 20.0]]))

    def test_masks_are_resized_to_the_image_and_bool(self):
        masks = split_outputs(outputs([[0.9]], [0.99], [[BOX]]), 0.5, (H, W))[0]["masks"]
        self.assertEqual(tuple(masks.shape), (1, 1, H, W))
        self.assertEqual(masks.dtype, torch.bool)
        self.assertTrue(bool(masks[0, 0, :, : W // 2 - 2].all()))
        self.assertFalse(bool(masks[0, 0, :, W // 2 + 2 :].any()))

    def test_nothing_kept_gives_empty_results_of_the_right_shape(self):
        r = split_outputs(outputs([[0.1]], [0.99], [[BOX]]), 0.5, (H, W))[0]
        self.assertEqual(tuple(r["masks"].shape), (0, 1, H, W))
        self.assertEqual(tuple(r["boxes"].shape), (0, 4))


class FakeProcessor:
    confidence_threshold = 0.5

    def __init__(self):
        self.images = 0

    def set_image(self, image):
        self.images += 1
        return {"original_height": H, "original_width": W, "backbone_out": {}, "image": image}

    def set_text_prompt(self, state, prompt):
        """Writes into the state and returns it, as Sam3Processor does. The answer depends on
        the photo and the word, and an earlier word left behind is an error."""
        assert "scores" not in state, "the state still holds an earlier word"
        value = float(np.sum(state["image"])) + len(prompt)
        state.update(masks=torch.ones(1, 1, H, W, dtype=torch.bool), boxes=torch.zeros(1, 4),
                     scores=torch.tensor([value]), masks_logits="big")
        return state

    def reset_all_prompts(self, state):
        for key in ("masks", "boxes", "scores", "masks_logits"):
            state.pop(key, None)


class CountingBatchedSam3(BatchedSam3):
    """The real pass splitting, with a stand-in forward: query i finds one
    object with score 0.6 + i / 100, so the order can be read back."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **{"max_prompts_per_pass": 16, "remembered_photos": 3,
                                   "remembered_words": 64, **kwargs})
        self.passes = []

    def _forward(self, state, prompts):
        self.passes.append(list(prompts))
        start = sum(len(p) for p in self.passes[:-1])
        scores = [[0.6 + (start + i) / 100] for i in range(len(prompts))]
        return outputs(scores, [0.999] * len(prompts), [[BOX]] * len(prompts))


class PassesTest(unittest.TestCase):
    def test_the_image_is_encoded_once_and_phrases_go_in_passes(self):
        sam = CountingBatchedSam3(FakeProcessor(), max_prompts_per_pass=2)
        results = sam.process_text_prompts("image", ["a", "b", "c", "d", "e"])
        self.assertEqual(sam.processor.images, 1)
        self.assertEqual(sam.passes, [["a", "b"], ["c", "d"], ["e"]])
        scores = [round(float(r["scores"][0]) / 0.999, 4) for r in results]
        self.assertEqual(scores, [0.6, 0.61, 0.62, 0.63, 0.64])      # results stay in phrase order

    def test_no_phrases_no_work(self):
        sam = CountingBatchedSam3(FakeProcessor())
        self.assertEqual(sam.process_text_prompts("image", []), [])
        self.assertEqual(sam.processor.images, 0)

    def test_a_pass_needs_at_least_one_phrase(self):
        with self.assertRaises(ValueError):
            BatchedSam3(FakeProcessor(), max_prompts_per_pass=0, remembered_photos=1, remembered_words=1)


def photo(value=0):
    return np.full((H, W, 3), value, np.uint8)


class RememberedPhotoTest(unittest.TestCase):
    """A photo's features are reused only for the very same pixels (T6.13)."""

    def setUp(self):
        self.sam = CountingBatchedSam3(FakeProcessor(), max_prompts_per_pass=8)

    def test_same_pixels_are_encoded_once(self):
        self.sam.process_text_prompts(photo(), ["a"])
        self.sam.process_text_prompts(photo(), ["b"])      # another array, equal pixels
        self.sam.process_text_prompt(photo(), "c")
        self.assertEqual(self.sam.processor.images, 1)

    def test_one_changed_pixel_encodes_again(self):
        changed = photo()
        changed[H - 1, W - 1, 2] = 1
        self.sam.process_text_prompts(photo(), ["a"])
        self.sam.process_text_prompts(changed, ["a"])
        self.assertEqual(self.sam.processor.images, 2)

    def test_same_pixels_in_another_shape_encode_again(self):
        self.sam.process_text_prompts(photo(), ["a"])
        self.sam.process_text_prompts(photo().reshape(W, H, 3), ["a"])
        self.assertEqual(self.sam.processor.images, 2)

    def test_a_photo_changed_in_place_encodes_again(self):
        image = photo()
        self.sam.process_text_prompts(image, ["a"])
        image[0, 0, 0] = 9
        self.sam.process_text_prompts(image, ["a"])
        self.assertEqual(self.sam.processor.images, 2)

    def test_a_b_a_gives_the_same_answers_as_fresh_calls(self):
        asked = [(photo(1), "cup"), (photo(1), "table"), (photo(2), "cup"), (photo(1), "cup")]
        shared = [self.sam.process_text_prompt(i, p) for i, p in asked]
        for (image, prompt), got in zip(asked, shared):
            fresh = BatchedSam3(FakeProcessor(), 16, 1, 1).process_text_prompt(image, prompt)
            self.assertEqual(float(got["scores"][0]), float(fresh["scores"][0]))

    def test_a_result_holds_only_the_answer(self):
        result = self.sam.process_text_prompt(photo(), "cup")
        self.assertEqual(set(result), {"masks", "boxes", "scores"})   # no image features kept alive

    def test_a_failed_word_leaves_nothing_behind(self):
        real, fake = self.sam.processor.set_text_prompt, self.sam.processor

        def fail(state, prompt):
            real(state, prompt)
            raise RuntimeError("CUDA out of memory")

        fake.set_text_prompt = fail
        with self.assertRaises(RuntimeError):
            self.sam.process_text_prompt(photo(), "cup")
        fake.set_text_prompt = real
        self.assertEqual(len(self.sam.process_text_prompt(photo(), "cup")["scores"]), 1)

    def test_a_photo_that_failed_to_encode_is_not_remembered(self):
        self.sam.process_text_prompts(photo(1), ["a"])
        real = self.sam.processor.set_image

        def fail(image):
            raise RuntimeError("CUDA out of memory")

        self.sam.processor.set_image = fail
        with self.assertRaises(RuntimeError):
            self.sam.process_text_prompts(photo(2), ["a"])
        self.sam.processor.set_image = real
        self.sam.process_text_prompts(photo(1), ["a"])      # the others are kept
        self.assertEqual(self.sam.processor.images, 1)
        self.sam.process_text_prompts(photo(2), ["a"])
        self.assertEqual(self.sam.processor.images, 2)

    def ask(self, *values):
        for value in values:
            self.sam.process_text_prompts(photo(value), ["a"])
        return self.sam.processor.images

    def test_three_photos_are_remembered_at_once(self):
        self.assertEqual(self.ask(1, 2, 3, 1, 2, 3), 3)

    def test_a_fourth_photo_drops_the_one_used_longest_ago(self):
        self.assertEqual(self.ask(1, 2, 3, 1, 4), 4)         # 1 was used again, so 2 goes
        self.assertEqual(self.ask(1, 3, 4), 4)
        self.assertEqual(self.ask(2), 5)

    def test_the_oldest_is_freed_before_a_new_one_is_encoded(self):
        held, real = [], self.sam.processor.set_image

        def set_image(image):
            held.append(len(self.sam._photos))
            return real(image)

        self.sam.processor.set_image = set_image
        self.ask(1, 2, 3, 4)
        self.assertEqual(held, [0, 1, 2, 2])                 # never four on the GPU

    def test_with_one_photo_the_old_features_are_gone_before_the_new_ones_come(self):
        class State(dict):                                   # a plain dict has no weak references
            pass

        sam = CountingBatchedSam3(FakeProcessor(), remembered_photos=1)
        real, old, alive = sam.processor.set_image, [], []

        def set_image(image):
            alive.append([ref() is not None for ref in old])
            state = State(real(image))
            old.append(weakref.ref(state))
            return state

        sam.processor.set_image = set_image
        sam.process_text_prompts(photo(1), ["a"])
        sam.process_text_prompts(photo(2), ["a"])
        self.assertEqual(alive, [[], [False]])

    def test_at_least_one_photo_is_remembered(self):
        with self.assertRaises(ValueError):
            BatchedSam3(FakeProcessor(), 16, 0, 1)


class FakeTextProcessor(FakeProcessor):
    """Its text encoder gives each word its length, in the shapes SAM 3 uses: 4 tokens, 3 features."""
    device = "cpu"

    def __init__(self):
        super().__init__()
        self.encoded = []
        self.model = self.backbone = self

    def forward_text(self, words, device):
        self.encoded.append(list(words))
        size = torch.tensor([float(len(w)) for w in words])
        return {"language_features": size[None, :, None].expand(4, -1, 3),
                "language_mask": size[:, None].expand(-1, 4),
                "language_embeds": size[None, :, None].expand(4, -1, 5)}


class RememberedWordsTest(unittest.TestCase):
    def sam(self, words):
        return BatchedSam3(FakeTextProcessor(), 8, 1, words)

    def test_each_word_is_encoded_once_and_alone(self):
        sam = self.sam(64)
        sam._word_features(["cup", "table"])
        sam._word_features(["table", "cup", "box"])
        self.assertEqual(sam.processor.encoded, [["cup"], ["table"], ["box"]])

    def test_the_batch_is_what_the_text_encoder_gives_in_order(self):
        words = ["table", "cup", "sofa"]
        got, want = self.sam(64)._word_features(words), FakeTextProcessor().forward_text(words, "cpu")
        self.assertEqual(set(got), set(want))
        for key in want:
            torch.testing.assert_close(got[key], want[key])

    def test_a_full_memory_drops_the_word_used_longest_ago(self):
        sam = self.sam(2)
        for word in ("cup", "table", "cup", "sofa", "cup"):     # sofa pushes out table
            sam._word_features([word])
        self.assertEqual(len(sam.processor.encoded), 3)
        sam._word_features(["table"])
        self.assertEqual(len(sam.processor.encoded), 4)


class LiveSettingTest(unittest.TestCase):
    def test_lowering_words_per_pass_splits_smaller_and_forgets_every_photo(self):
        sam = CountingBatchedSam3(FakeProcessor(), max_prompts_per_pass=8)
        sam.process_text_prompts(photo(1), ["a", "b"])
        sam.process_text_prompts(photo(), ["a", "b"])
        sam.passes.clear()
        sam.set_max_prompts_per_pass(1)
        self.assertEqual(sam._photos, [])                   # their GPU memory is given back
        sam.process_text_prompts(photo(), ["a", "b"])
        self.assertEqual(sam.passes, [["a"], ["b"]])

    def test_raising_it_keeps_the_photo(self):
        sam = CountingBatchedSam3(FakeProcessor(), max_prompts_per_pass=1)
        sam.process_text_prompts(photo(), ["a"])
        sam.set_max_prompts_per_pass(8)
        sam.process_text_prompts(photo(), ["a"])
        self.assertEqual(sam.processor.images, 1)

    def test_under_one_is_refused_and_changes_nothing(self):
        sam = CountingBatchedSam3(FakeProcessor(), max_prompts_per_pass=4)
        with self.assertRaises(ValueError):
            sam.set_max_prompts_per_pass(0)
        self.assertEqual(sam.max_prompts_per_pass, 4)


if __name__ == "__main__":
    unittest.main()
