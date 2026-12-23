"""Ask the graph (T6.8), with a stand-in language model and a stand-in encoder.
The room is test_target_finder's: two chairs and a table."""

from memory_graph.tests import _requires_numpy  # noqa: F401  (skips without numpy)

import unittest

import numpy as np

from memory_graph.config import MemoryGraphConfig
from memory_graph.query import GraphQuery
from memory_graph.reasoning import ClassExpander
from memory_graph.target_finder import RELATED, TARGET
from memory_graph.tests.test_target_finder import CHAIR, GOOD_CHAIR, ODD_CHAIR, PLANT, SOFA, TABLE, room
from memory_graph.vocabulary import Vocabulary

CFG = MemoryGraphConfig(base_vocabulary=("chair", "sofa", "table"), reasoning_timeout_s=1.0, class_synonyms=())
AXES = {"chair": CHAIR, "sofa": SOFA, "table": PLANT}      # the room's table has PLANT's feature

REPLIES = {
    "find a chair": '{"targets": ["chair"], "related": ["table"]}',
    "find the sofa-like chair": '{"targets": ["chair"], "related": []}',
    "find a table": '{"targets": ["table"], "related": ["chair"]}',
    "find a lamp": '{"targets": ["lamp"], "related": ["table"]}',
}


class Encoder:
    """A sentence is the sum of the axes of the class names in it."""

    def encode_text(self, texts):
        rows = [sum((axis for name, axis in AXES.items() if name in text), np.zeros(3)) for text in texts]
        return np.array([row if row.any() else np.ones(3) for row in rows])


class Model:
    def reply(self, messages, max_new_tokens, max_time):
        instruction = messages[-1]["content"].rsplit('Instruction: "', 1)[1].split('"')[0]
        return REPLIES.get(instruction, "I do not know")


def ids(answer):
    return [h.object_id for h in answer.hits]


class QueryTest(unittest.TestCase):
    def setUp(self):
        self.objects, _, finder = room()
        self.objects.set_task(None)
        self.vocab = Vocabulary.from_config(CFG)
        self.query = GraphQuery(finder, ClassExpander(Model(), Encoder(), CFG), self.vocab)

    def test_a_sentence_gives_ranked_objects_with_positions(self):
        answer = self.query.ask("find a chair")
        self.assertEqual(ids(answer), [GOOD_CHAIR, ODD_CHAIR])
        self.assertEqual((answer.source, answer.targets, answer.related), ("model", ("chair",), ("table",)))
        np.testing.assert_allclose(answer.hits[0].position, self.objects.get(GOOD_CHAIR).box.center)

    def test_the_sentence_picks_between_objects_of_one_class(self):
        self.assertEqual(ids(self.query.ask("find the sofa-like chair")), [ODD_CHAIR, GOOD_CHAIR])

    def test_related_only_when_asked_and_after_the_targets(self):
        answer = self.query.ask("find a chair", include_related=True)
        self.assertEqual(ids(answer), [GOOD_CHAIR, ODD_CHAIR, TABLE])
        self.assertEqual([h.kind for h in answer.hits], [TARGET, TARGET, RELATED])

    def test_max_hits(self):
        self.assertEqual(ids(self.query.ask("find a chair", max_hits=1)), [GOOD_CHAIR])
        with self.assertRaises(ValueError):
            self.query.ask("find a chair", max_hits=-1)

    def test_a_rejected_object_is_not_offered_again(self):
        self.query.ask("find a chair")
        self.query.reject(GOOD_CHAIR)
        self.assertEqual(ids(self.query.ask("find a chair")), [ODD_CHAIR])
        self.query.reject(ODD_CHAIR)
        self.assertEqual(ids(self.query.ask("find a chair")), [])

    def test_a_new_task_empties_the_rejected_list(self):
        self.query.ask("find a chair")
        self.query.reject(GOOD_CHAIR)
        self.assertEqual(ids(self.query.ask("find the sofa-like chair")), [ODD_CHAIR, GOOD_CHAIR])

    def test_rejecting_an_unknown_object_is_an_error(self):
        with self.assertRaises(KeyError):
            self.query.reject(99)

    def test_a_one_off_search_changes_nothing(self):
        self.query.ask("find a chair")
        self.query.reject(GOOD_CHAIR)
        task, scores = self.objects.task, [e.task_score for e in self.objects.entries()]
        self.assertEqual(ids(self.query.ask("find a table", start_task=False)), [TABLE])
        self.query.ask("find a lamp", start_task=False)
        self.assertIs(self.objects.task, task)
        self.assertEqual([e.task_score for e in self.objects.entries()], scores)
        self.assertEqual(self.vocab.phrases, CFG.base_vocabulary)
        self.assertEqual(ids(self.query.ask("find a chair")), [ODD_CHAIR])

    def test_a_one_off_search_ranks_by_its_own_sentence_and_skips_rejected(self):
        self.query.ask("find a table")
        answer = self.query.ask("find the sofa-like chair", start_task=False)
        self.assertEqual(ids(answer), [ODD_CHAIR, GOOD_CHAIR])
        self.assertAlmostEqual(answer.hits[0].task_score, 1.0)
        self.query.reject(ODD_CHAIR)
        self.assertEqual(ids(self.query.ask("find the sofa-like chair", start_task=False)), [GOOD_CHAIR])

    def test_a_one_off_search_works_before_any_task(self):
        self.assertEqual(ids(self.query.ask("find a chair", start_task=False)), [GOOD_CHAIR, ODD_CHAIR])
        self.assertIsNone(self.objects.task)

    def test_a_class_not_in_the_graph_gives_no_hits_and_joins_the_vocabulary(self):
        answer = self.query.ask("find a lamp")
        self.assertEqual((ids(answer), answer.targets), ([], ("lamp",)))
        self.assertEqual(self.vocab.phrases, CFG.base_vocabulary + ("lamp",))

    def test_an_unusable_reply_falls_back_to_clip(self):
        answer = self.query.ask("bring me the table")
        self.assertEqual((answer.source, answer.targets, ids(answer)), ("fallback", ("table",), [TABLE]))
        self.assertTrue(answer.why)

    def test_an_empty_sentence_is_an_error(self):
        with self.assertRaises(ValueError):
            self.query.ask("  ")


if __name__ == "__main__":
    unittest.main()
