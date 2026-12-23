"""M6's acceptance test (T6.8): ask the graph sentences and check where it points.

Replays a saved drive into a graph (score_drive.replay_stores), asks every sentence
of the frozen set (memory_graph/eval/queries_t6_8.json) through GraphQuery, and
compares the first hit's position with the real objects marked by hand (T6.4e).
The rule for a pass and the pass mark are written in the set's file, so they are
frozen with it.

Each row gets one result:

    pass         the first hit lies on an accepted object, or nothing was found
                 and nothing should be
    FAIL         anything else
    not stored   the row did not pass, and the graph holds no object of the right
                 kind on any accepted one. The graph missed it, not the query

`right` counts the hits that are correct out of all hits. It shows how much a pass
says: with 5 of 7 right, a random pick passes most of the time.

Every sentence is asked as a new task with its own copy of the base vocabulary, so
no row depends on the one before it.

On the lab box, from the repo root (check the GPU is free first):

    .venv/bin/python -m memory_graph.check_queries <drive_dir> --out <dir>

writes <dir>/check_queries.md and <dir>/check_queries.json. Exit 0 if the pass
mark is met, 1 if not.
"""

from __future__ import annotations

import argparse
import dataclasses
import json
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from memory_graph.config import MemoryGraphConfig
from memory_graph.query import GraphQuery
from memory_graph.reasoning import ClassExpander
from memory_graph.score_drive import GtObject, load_drive, load_ground_truth, on_object, replay_stores, same_kind
from memory_graph.target_finder import TargetFinder
from memory_graph.vocabulary import Vocabulary

DEFAULT_SET = Path(__file__).resolve().parent / "eval" / "queries_t6_8.json"
PASS, FAIL, NOT_STORED = "pass", "FAIL", "not stored"


@dataclasses.dataclass(frozen=True)
class QueryItem:
    query: str
    kind: str
    accept: Tuple[int, ...]


@dataclasses.dataclass(frozen=True)
class QuerySet:
    status: str
    items: Tuple[QueryItem, ...]
    must_pass: Tuple[str, ...]
    margin: float
    z_margin: float
    ground_truth: Path


def load_set(path=DEFAULT_SET) -> QuerySet:
    path = Path(path)
    data = json.loads(path.read_text())
    items = tuple(QueryItem(q["query"], q["kind"], tuple(q["accept"])) for q in data["queries"])
    unknown = set(data["must_pass"]) - {i.kind for i in items}
    if not items or unknown:
        raise ValueError(f"{path}: no queries, or no query of the must_pass kinds {sorted(unknown)}")
    return QuerySet(data["status"], items, tuple(data["must_pass"]), float(data["margin_m"]),
                    float(data["z_margin_m"]), path.parent / data["ground_truth"])


def landed_on(position, accepted: Sequence[GtObject], qs: QuerySet) -> Optional[GtObject]:
    """The accepted real object this position lies on, the nearest centre if there
    are two, or None."""
    p = np.asarray(position, dtype=float).reshape(3)
    on = [g for g in accepted if on_object(p[None], g, qs.margin, qs.z_margin)[0]]
    return min(on, key=lambda g: np.linalg.norm(g.centre[:2] - p[:2])) if on else None


def ask_one(item: QueryItem, query: GraphQuery, gt: Dict[int, GtObject], qs: QuerySet) -> Dict:
    accepted = [gt[i] for i in item.accept]
    answer = query.ask(item.query)
    on = [landed_on(h.position, accepted, qs) for h in answer.hits]
    first, first_on = (answer.hits[0], on[0]) if answer.hits else (None, None)
    stored = any(same_kind(e.label, g.cls) and landed_on(e.box.center, [g], qs)
                 for e in query.finder.objects.entries() for g in accepted)
    if first_on is not None or (not accepted and first is None):
        result = PASS
    else:
        result = NOT_STORED if accepted and not stored else FAIL
    return {
        "query": item.query, "kind": item.kind, "accept": list(item.accept), "result": result,
        "source": answer.source, "why": answer.why, "seconds": round(answer.seconds, 3),
        "targets": list(answer.targets), "related": list(answer.related),
        "right": sum(g is not None for g in on), "hits": len(answer.hits),
        "landed_on": None if first_on is None else first_on.id,
        # On the floor plan: marked heights are only good to about 10 cm bands.
        "distance_m": None if first_on is None else round(
            float(np.linalg.norm(first_on.centre[:2] - np.asarray(first.position)[:2])), 2),
        "all_hits": [{"object_id": int(h.object_id), "label": h.label, "task_score": round(h.task_score, 4),
                      "position": np.round(h.position, 2).tolist(), "sightings": h.sightings,
                      "on": None if g is None else g.id} for h, g in zip(answer.hits, on)],
    }


def run_set(qs: QuerySet, finder: TargetFinder, expander: ClassExpander, cfg: MemoryGraphConfig) -> List[Dict]:
    gt = {g.id: g for g in load_ground_truth(qs.ground_truth)[0]}
    return [ask_one(item, GraphQuery(finder, expander, Vocabulary.from_config(cfg)), gt, qs) for item in qs.items]


def verdict(rows: Sequence[Dict], must_pass: Sequence[str]) -> Dict:
    """The pass mark: no FAIL among the must_pass kinds, and at least one pass."""
    must = [r for r in rows if r["kind"] in must_pass]
    count = {result: sum(r["result"] == result for r in must) for result in (PASS, FAIL, NOT_STORED)}
    return {"met": count[FAIL] == 0 and count[PASS] > 0, "must_pass_rows": len(must), **count}


def markdown(qs: QuerySet, rows: Sequence[Dict]) -> str:
    v = verdict(rows, qs.must_pass)
    lines = ["# T6.8 query check", "", f"Query set: {qs.status}", "",
             f"**Pass mark {'MET' if v['met'] else 'NOT MET'}.** Of {v['must_pass_rows']} queries that must pass: "
             f"{v[PASS]} pass, {v[FAIL]} fail, {v[NOT_STORED]} not stored by the graph.", "",
             "| | Query | Kind | Must pass | Source | Targets | First hit | On | Metres off | Right |",
             "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        first = r["all_hits"][0] if r["all_hits"] else None
        hit = "none" if first is None else f"{first['label']} {first['object_id']} ({first['task_score']:.3f})"
        lines.append(
            f"| {r['result']} | {r['query']} | {r['kind']} | {'yes' if r['kind'] in qs.must_pass else 'no'} | "
            f"{r['source']}{': ' + r['why'] if r['why'] else ''} | {', '.join(r['targets'])} | {hit} | "
            f"{'' if r['landed_on'] is None else r['landed_on']} | "
            f"{'' if r['distance_m'] is None else r['distance_m']} | {r['right']} of {r['hits']} |")
    return "\n".join(lines) + "\n"


def main(argv: Optional[Sequence[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("drive", help="folder written by run_drive")
    ap.add_argument("--set", default=str(DEFAULT_SET), help="query set file")
    ap.add_argument("--out", required=True, help="folder for the report")
    args = ap.parse_args(argv)

    from memory_graph.clip_encoder import OpenClipEncoder
    from memory_graph.reasoning import QwenModel

    cfg = MemoryGraphConfig()
    qs = load_set(args.set)
    finder = TargetFinder(*replay_stores(load_drive(args.drive), cfg))
    rows = run_set(qs, finder, ClassExpander(QwenModel(cfg), OpenClipEncoder.from_config(cfg), cfg), cfg)

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    report = markdown(qs, rows)
    result = verdict(rows, qs.must_pass)
    (out / "check_queries.md").write_text(report)
    (out / "check_queries.json").write_text(
        json.dumps({"status": qs.status, "verdict": result, "rows": rows}, indent=1) + "\n")
    print(report)
    return 0 if result["met"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
