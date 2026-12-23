"""Ask the graph (T6.8): a sentence in, ranked objects with their positions out.

This joins the parts built before it, so a caller needs one object:

    query = GraphQuery(finder, expander, vocab)
    answer = query.ask("find the small wooden chair")
    answer.hits[0].position                        # best guess, map frame, metres
    ...the robot goes there and it is the wrong chair...
    query.reject(answer.hits[0].object_id)
    answer = query.ask("find the small wooden chair")   # same sentence: that chair is gone

What `ask` does:
  1. Embed the sentence with CLIP (task.py, T6.7a).
  2. Turn it into target and related classes (reasoning.py, T6.7b).
  3. Rank the stored objects of those classes (target_finder.py, T6.8a).

Two ways to ask, because the graph holds one task at a time:
  start_task=True   the sentence becomes the graph's task. A different sentence
                    from the last task's empties the rejected list, and new
                    target classes join the vocabulary, so SAM 3 looks for them.
  start_task=False  a one-off search, for the clarification node (T11.8). The
                    task, the rejected list and the vocabulary stay as they are.

The names follow the planned ROS service, channel P2 in docs/CHANNEL_CONTRACT.md
(T6.8b, not agreed yet). This file has no ROS in it: a node wraps it later.
Not safe to call from two threads at once.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple

from memory_graph.anchor_object_graph import ObjectId
from memory_graph.reasoning import ClassExpander
from memory_graph.target_finder import TargetFinder, TargetHit
from memory_graph.task import TaskContext
from memory_graph.vocabulary import Vocabulary


@dataclass(frozen=True)
class Answer:
    """What the graph says to one sentence. No hits is a valid answer: the graph
    holds nothing of the target classes, or only rejected objects."""

    hits: Tuple[TargetHit, ...]      # targets first, then related, each best score first
    targets: Tuple[str, ...]         # the classes searched for, best first
    related: Tuple[str, ...]
    source: str                      # who chose the classes: "model" or "fallback"
    why: str = ""                    # why the fall-back was used, "" for "model"
    seconds: float = 0.0             # time spent waiting for the language model


class GraphQuery:
    """Answers sentences from the object store behind `finder`."""

    def __init__(self, finder: TargetFinder, expander: ClassExpander, vocab: Vocabulary) -> None:
        self.finder = finder
        self.expander = expander
        self.vocab = vocab

    def ask(
        self,
        instruction: str,
        start_task: bool = True,
        include_related: bool = False,
        max_hits: int = 0,
    ) -> Answer:
        """The objects that answer `instruction`, best first. Targets only unless
        `include_related`: a desk is where to look for a cup, not the cup.
        `max_hits` 0 means all. ValueError for an empty sentence."""
        instruction = " ".join(instruction.split())
        if not instruction:
            raise ValueError("the instruction is empty")
        if max_hits < 0:
            raise ValueError("max_hits must be 0 (all) or more")
        # The expander must share the image features' encoder, so use its own.
        task = TaskContext.from_text(instruction, self.expander.encoder)
        # expand appends new targets to the list it is given. A one-off search
        # gets a copy, so SAM 3 is not prompted with its classes from then on.
        vocab = self.vocab if start_task else Vocabulary(self.vocab, self.vocab.background)
        found = self.expander.expand(task, vocab)
        if start_task:
            self.finder.objects.set_task(found.task)
        hits = self.finder.find(include_related, task=found.task)
        return Answer(tuple(hits[:max_hits] if max_hits else hits), found.ranked,
                      found.ranked_related, found.source, found.why, found.seconds)

    def reject(self, object_id: ObjectId) -> None:
        """The robot went to this object and it was the wrong one. Later answers
        leave it out until a different task starts. KeyError for an unknown id."""
        self.finder.reject(object_id)
