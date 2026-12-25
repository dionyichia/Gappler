"""L0: the decision after the wrist look (shared/look_decision.py, T12.3). No ROS, no robot."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "shared"))
from look_decision import MAX_LOOKS, Next, decide  # noqa: E402


class LookDecision(unittest.TestCase):
    def test_in_reach_with_the_surface_measured_is_ready(self):
        self.assertEqual(decide(0.04, True, 1), Next.READY)

    def test_out_of_reach_goes_to_the_next_spot(self):
        self.assertEqual(decide(-0.02, True, 1), Next.NEXT_SPOT)

    def test_object_not_seen_looks_again(self):
        self.assertEqual(decide(None, True, 1), Next.LOOK_AGAIN)

    def test_no_surface_looks_again_even_when_in_reach(self):
        self.assertEqual(decide(0.04, False, 1), Next.LOOK_AGAIN)

    def test_gives_up_on_this_spot_after_the_last_look(self):
        self.assertEqual(decide(None, True, MAX_LOOKS), Next.NEXT_SPOT)
        self.assertEqual(decide(0.04, False, MAX_LOOKS), Next.NEXT_SPOT)

    def test_a_broken_measurement_is_never_ready(self):
        self.assertEqual(decide(float("nan"), True, 1), Next.LOOK_AGAIN)


if __name__ == "__main__":
    unittest.main()
