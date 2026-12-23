"""T6.8's check script (memory_graph/check_queries.py), with test_query's room and
stand-in models. The real run is on the lab box, its record in docs/bench-runs/."""

from memory_graph.tests import _requires_numpy  # noqa: F401  (skips without numpy)

import json
import tempfile
import unittest
from pathlib import Path

from memory_graph.check_queries import (
    DEFAULT_SET, FAIL, NOT_STORED, PASS, QueryItem, QuerySet, load_set, markdown, run_set, verdict)
from memory_graph.reasoning import ClassExpander
from memory_graph.score_drive import load_ground_truth
from memory_graph.tests.test_query import CFG, Encoder, Model
from memory_graph.tests.test_target_finder import GOOD_CHAIR, ODD_CHAIR, TABLE, room


def marked(gid, cls, centre, half=0.15):
    x, y, z = (float(v) for v in centre)
    return {"id": gid, "class": cls, "z_bottom_above_floor": z - 0.2, "z_top_above_floor": z + 0.2,
            "corners": [[x - half, y - half], [x + half, y - half], [x + half, y + half], [x - half, y + half]]}


class CheckQueriesTest(unittest.TestCase):
    """Ground truth: 101 the good chair, 102 the odd chair, 103 the table, and
    104 a sofa the graph never stored."""

    def setUp(self):
        self.objects, _, self.finder = room()
        at = {i: self.objects.get(i).box.center for i in (GOOD_CHAIR, ODD_CHAIR, TABLE)}
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.gt = Path(tmp.name) / "gt.json"
        self.gt.write_text(json.dumps({"floor_z": 0.0, "classes": ["chair", "table", "sofa"], "objects": [
            marked(101, "chair", at[GOOD_CHAIR]), marked(102, "chair", at[ODD_CHAIR]),
            marked(103, "table", at[TABLE]), marked(104, "sofa", (20.0, 20.0, 0.5))]}))

    def run_items(self, *items, must_pass=("plain",)):
        qs = QuerySet("test", tuple(QueryItem(*i) for i in items), must_pass, 0.05, 0.05, self.gt)
        return qs, run_set(qs, self.finder, ClassExpander(Model(), Encoder(), CFG), CFG)

    def test_the_first_hit_decides(self):
        _, rows = self.run_items(("find a chair", "plain", (101, 102)), ("find a chair", "plain", (101,)),
                                 ("find a chair", "plain", (102,)))
        self.assertEqual([r["result"] for r in rows], [PASS, PASS, FAIL])
        self.assertEqual([(r["right"], r["hits"]) for r in rows], [(2, 2), (1, 2), (1, 2)])
        self.assertEqual(rows[0]["landed_on"], 101)
        self.assertAlmostEqual(rows[0]["distance_m"], 0.0, places=2)
        self.assertIsNone(rows[2]["landed_on"])

    def test_nothing_to_find(self):
        _, rows = self.run_items(("find a lamp", "none", ()), ("find a chair", "none", ()), must_pass=("none",))
        self.assertEqual([r["result"] for r in rows], [PASS, FAIL])

    def test_an_object_the_graph_never_stored_is_listed_apart(self):
        _, rows = self.run_items(("find a chair", "plain", (101,)), ("find a lamp", "plain", (104,)))
        self.assertEqual([r["result"] for r in rows], [PASS, NOT_STORED])
        self.assertTrue(verdict(rows, ("plain",))["met"])

    def test_a_stored_object_the_query_misses_is_a_fail(self):
        """The table is in the graph and the model asks for a lamp."""
        _, rows = self.run_items(("find a lamp", "plain", (103,)))
        self.assertEqual(rows[0]["result"], FAIL)

    def test_the_pass_mark(self):
        def row(kind, result):
            return {"kind": kind, "result": result}
        self.assertTrue(verdict([row("plain", PASS), row("extra", FAIL)], ("plain",))["met"])
        self.assertFalse(verdict([row("plain", PASS), row("plain", FAIL)], ("plain",))["met"])
        self.assertFalse(verdict([row("plain", NOT_STORED)], ("plain",))["met"])

    def test_the_report_has_every_row_and_the_verdict(self):
        qs, rows = self.run_items(("find a chair", "plain", (102,)), ("find a table", "plain", (103,)))
        text = markdown(qs, rows)
        self.assertIn("Pass mark NOT MET", text)
        self.assertIn("| FAIL | find a chair |", text)
        self.assertIn("| pass | find a table |", text)
        json.dumps(rows)

    def test_the_frozen_set_matches_the_ground_truth(self):
        qs = load_set(DEFAULT_SET)
        gt = {g.id: g for g in load_ground_truth(qs.ground_truth)[0]}
        self.assertIn("frozen", qs.status)
        self.assertEqual(len(qs.items), 17)
        self.assertEqual(len({i.query for i in qs.items}), 17)
        self.assertEqual(sum(i.kind in qs.must_pass for i in qs.items), 10)
        for item in qs.items:
            self.assertLessEqual(set(item.accept), set(gt), item.query)
        chairs = {g.id for g in gt.values() if g.cls == "chair"}
        by_query = {i.query: set(i.accept) for i in qs.items}
        self.assertEqual(by_query["find a chair"], chairs)
        self.assertEqual(by_query["find the small wooden chair"] | by_query["find the rolling office chair"], chairs)

    def test_a_set_whose_must_pass_kind_has_no_query_is_refused(self):
        data = json.loads(DEFAULT_SET.read_text())
        data["must_pass"].append("typo")
        path = self.gt.with_name("set.json")
        path.write_text(json.dumps(data))
        with self.assertRaises(ValueError):
            load_set(path)


if __name__ == "__main__":
    unittest.main()
