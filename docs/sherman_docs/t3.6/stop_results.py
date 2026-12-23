#!/usr/bin/env python3
"""T3.6 stopping test: turn the readings from the video into speed, stop time, stop distance and a verdict.

  python3 stop_results.py trials.csv
CSV columns: kind (power, x or release), fps, frames (command frame to rest frame), before_cm (pointer one second
before the command), command_cm (pointer at the command), rest_cm (pointer at rest). Exit 0 only if every kind passes.
"""
import csv
import math
import sys

# Limits proposed in T3.6_STOP_TEST.html, agreed by the operators before the first trial.
MAX_TIME_S = 1.0
MAX_DISTANCE_CM = 5.0  # full speed (5 cm/s) for the whole of MAX_TIME_S
MIN_SPEED_CM_S = 4.0  # slower than this and the base was not at test speed
TRIALS = 5
REACTION_S = 1.5  # assumed time for the operator to notice and press
MARGIN = 1.5  # on the worst stop distance
KINDS = ("power", "x", "release")


def analyse(rows: list) -> tuple:
    """Return (report lines, passed)."""
    lines, passed, worst, fastest = [], True, 0.0, 0.0
    counts = dict.fromkeys(KINDS, 0)
    for number, row in enumerate(rows, 1):
        kind = row["kind"].strip()
        fps, frames, before, command, rest = (float(row[k]) for k in ("fps", "frames", "before_cm", "command_cm", "rest_cm"))
        if kind not in counts or not all(map(math.isfinite, (fps, frames, before, command, rest))) or fps <= 0 or frames < 0:
            raise ValueError(f"trial {number}: bad row {row}")
        speed, seconds, distance = abs(command - before), frames / fps, abs(rest - command)
        problems = [text for bad, text in ((speed < MIN_SPEED_CM_S, "too slow, repeat it"), (seconds > MAX_TIME_S, "time over limit"),
                                           (distance > MAX_DISTANCE_CM, "distance over limit")) if bad]
        passed &= not problems
        counts[kind] += speed >= MIN_SPEED_CM_S
        fastest = max(fastest, speed)
        if kind == "power":
            worst = max(worst, distance)
        lines.append(f"{number:2} {kind:8} speed {speed:4.1f} cm/s  time {seconds:5.2f} s  distance {distance:4.1f} cm  "
                     + (", ".join(problems) or "ok"))
    for kind, count in counts.items():
        if count < TRIALS:
            passed = False
            lines.append(f"{kind}: {count} good trials, {TRIALS} needed")
    if counts["power"]:
        lines.append(f"clear space for T3.6: at least {fastest * REACTION_S + worst * MARGIN:.0f} cm around the base, at this speed")
    lines.append("PASS" if passed else "FAIL: no commanded driving yet")
    return lines, passed


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    with open(sys.argv[1], newline="") as handle:
        report, ok = analyse(list(csv.DictReader(handle)))
    print("\n".join(report))
    sys.exit(0 if ok else 1)
