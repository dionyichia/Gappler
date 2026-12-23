"""The roadmap (docs/roadmap.html) and the task log (docs/task-log.html) must agree. T0.26.

python3 bench/test_roadmap.py        check
python3 bench/test_roadmap.py sync   copy milestones, done marks and hours from the task log to the roadmap
python3 bench/test_roadmap.py port [COMMIT]
    For a branch from before 2026-12-23, which edited docs/task-tree.html. Takes the task rows that
    COMMIT (default HEAD) changed there and puts them into the newest docs/task-log.html on origin/dev.
    Run it while `git merge origin/dev` is stopped on the conflict, or give the commit from before the merge.
"""
from collections import Counter
from pathlib import Path
import json
import re
import subprocess
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"
PORT = "python3 bench/test_roadmap.py port"
FACTS = re.compile(r'(<script type="application/json" id="facts">\n)(.*?)(\n</script>)', re.S)


def rows(log: str, name: str, unreadable: list[str] | None = None) -> list[list]:
    """The rows of the MS or T array in the task log. One row is one line.
    A broken row is an error, unless the caller passes a list to collect it in."""
    start = log.index(f"var {name} = [\n") + len(f"var {name} = [\n")
    lines = [line.strip().rstrip(",") for line in log[start:log.index("\n];", start)].split("\n")]
    found = []
    for line in lines:
        if not line or line.startswith("//"):
            continue
        try:
            found.append(json.loads(line))
        except ValueError as error:
            if unreadable is not None:
                unreadable.append(line)
                continue
            raise ValueError(f"this {name} row is not one valid line: {line[:60]}... ({error}). "
                             f"If it is a merge conflict with an old branch, run: {PORT}")
    return found


def facts_from(log: str) -> str:
    """What the roadmap shows but does not own: milestones, and each task's milestone, done mark and hours."""
    milestones = [json.dumps([m[0], m[1], m[2], m[3], m[4]], ensure_ascii=False) for m in rows(log, "MS")]
    tasks = [f'"{t[0]}": ' + json.dumps([t[1], int(is_done(t)), t[3]]) for t in rows(log, "T")]
    return '{"milestones": [\n' + ",\n".join(milestones) + '\n],\n"tasks": {\n' + ",\n".join(tasks) + "\n}}"


def is_done(task: list) -> bool:
    return bool(re.match(r"DONE\b", task[5]))


def problems(tasks: list[tuple[str, bool]], boxes: list[dict]) -> list[str]:
    found = [f"{t} has {n} rows in task-log.html, keep one"
             for t, n in Counter(t for t, _ in tasks).items() if n > 1]
    done = dict(tasks)
    by_id = {b["id"]: b for b in boxes}
    home = Counter(t for b in boxes for t in b["tasks"])
    found += [f"open task {t} is in {home[t]} roadmap boxes, put it in exactly one"
              for t, finished in done.items() if not finished and home[t] != 1]
    for b in boxes:
        name = f'roadmap box "{b["id"]}"'
        found += [f"{name} lists {t}, which is not in task-log.html" for t in b["tasks"] if t not in done]
        found += [f"{name} needs unknown box {n}" for n in b["needs"] if n not in by_id]
        still_open = [t for t in b["tasks"] if not done.get(t)]
        if b["state"] == "done" and still_open:
            found.append(f"{name} says done, but {', '.join(still_open)} is open")
        if b["state"] != "done" and not still_open:
            found.append(f"{name} has no open task left, set its state to done")
    # Drop boxes whose needs are all settled. Whatever is left waits on itself.
    left = {b["id"]: set(b["needs"]) & set(by_id) for b in boxes}
    while ready := [i for i, needs in left.items() if not needs & set(left)]:
        for i in ready:
            del left[i]
    if left:
        found.append(f"these roadmap boxes wait on each other: {', '.join(sorted(left))}")
    return found


def merge_rows(base: list[list], ours: list[list], theirs: list[list]) -> tuple[list[list], list[str]]:
    """Put the rows and fields that ours changed since base into theirs. Where both changed the same
    field differently, theirs stays and the clash is reported with our text."""
    merged, clashes = [list(r) for r in theirs], []
    old, now = {r[0]: r for r in reversed(base)}, {r[0]: r for r in merged}
    for row in ours:
        if row in base or row in theirs:
            continue
        if row[0] not in now:
            if row[0] in old:
                clashes.append(f"{row[0]} was removed on dev but changed here: {json.dumps(row, ensure_ascii=False)}")
                continue
            same = [i for i, r in enumerate(merged) if r[1] == row[1]]
            merged.insert(same[-1] + 1 if same else len(merged), row)
            now[row[0]] = row
            continue
        target, before = now[row[0]], old.get(row[0], [])
        for i in range(len(row)):
            was, dev = (r[i] if i < len(r) else None for r in (before, target))
            if row[i] in (was, dev):
                continue
            if dev == was:
                target[i:i + 1] = [row[i]]
            else:
                clashes.append(f"{row[0]} field {i + 1} changed on both sides, dev's text is kept. "
                               f"Work this branch's text in by hand:\n{row[i]}")
    kept = {r[0] for r in ours}
    clashes += [f"{i} was deleted on this branch but is kept" for i in old if i not in kept and i in now]
    return merged, clashes


def port(commit: str) -> int:
    def git(*args: str) -> str:
        return subprocess.run(["git", *args], cwd=ROOT, check=True, capture_output=True, text=True).stdout

    base = git("merge-base", commit, "origin/dev").strip()
    if not git("ls-tree", base, "docs/task-tree.html"):
        print("nothing to port: this commit already contains the new task log")
        return 0
    before, ours = (git("show", f"{c}:docs/task-tree.html") for c in (base, commit))
    log = git("show", "origin/dev:docs/task-log.html")
    clashes = []
    for name in ("MS", "T"):
        theirs = rows(log, name)
        broken: list[str] = []
        merged, found = merge_rows(rows(before, name, []), rows(ours, name, broken), theirs)
        clashes += [c for c in found if not any(f'"{c.split()[0]}"' in b[:12] for b in broken)]
        clashes += [f"this row is not valid (often a double quote inside the text), work it in by hand:\n{b}"
                    for b in broken if b not in before]
        changed = [r for r in merged if r not in theirs]
        print(f"{name}: moved {', '.join(r[0] for r in changed) or 'nothing'}")
        # Untouched rows keep their exact text, so the diff shows only what moved.
        start = log.index(f"var {name} = [\n") + len(f"var {name} = [\n")
        end = log.index("\n];", start)
        text = {json.loads(x.strip().rstrip(","))[0]: x.strip().rstrip(",") for x in log[start:end].split("\n") if x.strip()}
        text.update((r[0], json.dumps(r, ensure_ascii=False)) for r in changed)
        log = log[:start] + ",\n".join(" " + text[r[0]] for r in merged) + log[end:]
    (DOCS / "task-log.html").write_text(log)
    (DOCS / "task-tree.html").unlink(missing_ok=True)
    print("docs/task-log.html written, docs/task-tree.html removed. Old changelog comments are not moved, git has them.")
    print("\n".join(["", "TO DO BY HAND:", *clashes] if clashes else ["No clashes."]))
    print("\nNext: update docs/roadmap.html (a box for each new task), then run sync, then the check.")
    return 1 if clashes else 0


class RoadmapTests(unittest.TestCase):
    def test_roadmap_and_task_log_agree(self) -> None:
        log = (DOCS / "task-log.html").read_text()
        page = (DOCS / "roadmap.html").read_text()
        data = json.loads(re.search(r'<script type="application/json" id="data">(.*?)</script>', page, re.S)[1])
        tasks = [(t[0], is_done(t)) for t in rows(log, "T")]
        self.assertEqual({b["zone"] for b in data["boxes"]}, {z["id"] for z in data["zones"]})
        self.assertLessEqual({b["state"] for b in data["boxes"]}, {"done", "now", "todo", "later"})
        self.assertEqual(problems(tasks, data["boxes"]), [])
        self.assertTrue(FACTS.search(page)[2] == facts_from(log),
                        "the roadmap's task facts are old, run: python3 bench/test_roadmap.py sync")

    def test_old_task_tree_is_gone(self) -> None:
        self.assertFalse((DOCS / "task-tree.html").exists(),
                         f"docs/task-tree.html was split into roadmap.html and task-log.html. Run: {PORT}")

    def test_port_moves_only_what_the_branch_changed(self) -> None:
        base = [["T1", "M1", "a"], ["T2", "M1", "b"], ["T3", "M2", "c"]]
        dev = [["T1", "M1", "a dev"], ["T2", "M1", "b"], ["T3", "M2", "c"]]
        ours = [["T1", "M1", "a", "note"], ["T2", "M1", "b ours"], ["T3", "M2", "c"], ["T4", "M1", "new"]]
        merged, clashes = merge_rows(base, ours, dev)
        self.assertEqual(merged, [["T1", "M1", "a dev", "note"], ["T2", "M1", "b ours"], ["T4", "M1", "new"], ["T3", "M2", "c"]])
        self.assertEqual(clashes, [])
        merged, clashes = merge_rows(base, [["T1", "M1", "a ours"], *base[1:]], dev)
        self.assertEqual(merged, dev)
        self.assertIn("a ours", clashes[0])

    def test_the_check_catches_drift(self) -> None:
        def box(name, state, tasks, needs=()):
            return {"id": name, "state": state, "tasks": tasks, "needs": list(needs)}
        self.assertEqual(problems([("T1", True), ("T2", False)], [box("a", "done", ["T1"]), box("b", "now", ["T2"], ["a"])]), [])
        self.assertIn("in 0 roadmap boxes", problems([("T1", False)], [])[0])
        self.assertIn("says done", problems([("T1", False)], [box("a", "done", ["T1"])])[0])
        self.assertIn("no open task left", problems([("T1", True)], [box("a", "now", ["T1"])])[0])
        self.assertIn("2 rows", problems([("T1", True), ("T1", True)], [])[0])
        loop = [box("a", "todo", ["T1"], ["b"]), box("b", "todo", ["T2"], ["a"])]
        self.assertIn("wait on each other", problems([("T1", False), ("T2", False)], loop)[0])


if __name__ == "__main__":
    if sys.argv[1:2] == ["port"]:
        sys.exit(port(sys.argv[2] if len(sys.argv) > 2 else "HEAD"))
    elif sys.argv[1:] == ["sync"]:
        page = DOCS / "roadmap.html"
        facts = facts_from((DOCS / "task-log.html").read_text())
        page.write_text(FACTS.sub(lambda m: m[1] + facts + m[3], page.read_text()))
        print("roadmap.html now matches task-log.html")
    else:
        unittest.main()
