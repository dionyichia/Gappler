"""Options and result text of ./bench/robot_sim.sh state-machine (T0.25j). Stdlib only, so bench L0 can test it.

Run directly it only checks the options, then prints "<runs> <hands_on>" for robot_sim.sh.
"""
import argparse
import math
import os
import re
import sys

LIMIT_DEG = (177.6, 129.9, 134.9, 177.6, 127.9, 359.8)  # RM65 joint limits, joint1 to joint6
POSES_DEG = {"look": (0, -60, 70, 0, 110, 90)}  # Dion's look pose, not in grasp_config.yaml yet
BOX_M = (0.40, 0.70)  # nearer, the table would touch the robot; further is out of the arm's reach


def start_pose(value):
    """None for home, else six angles in degrees."""
    if value == "home":
        return None
    try:
        angles = POSES_DEG.get(value) or tuple(float(v) for v in value.split())
    except ValueError:
        angles = ()
    if len(angles) != 6 or not all(abs(a) <= limit for a, limit in zip(angles, LIMIT_DEG)):
        raise argparse.ArgumentTypeError(f"home, look, or six angles in degrees within +-{LIMIT_DEG}")
    return angles


def box_distance(value):
    distance = float(value)
    if not BOX_M[0] <= distance <= BOX_M[1]:
        raise argparse.ArgumentTypeError(f"{BOX_M[0]} to {BOX_M[1]} m from the arm's base")
    return distance


def run_count(value):
    if not 1 <= int(value) <= 50:
        raise argparse.ArgumentTypeError("1 to 50")
    return int(value)


def parse(argv, env=os.environ):
    p = argparse.ArgumentParser(prog="./bench/robot_sim.sh state-machine", allow_abbrev=False, description=(
        "Runs the grasp code in this checkout on the simulated arm. Without options: the committed settings."))
    p.add_argument("--box", type=box_distance, metavar="METRES", help="box centre ahead of the arm's base (as the world file: 0.50)")
    p.add_argument("--start", type=start_pose, metavar="POSE", help='home (home_joints_rad), look (0 -60 70 0 110 90), or six '
                   'angles: --start "0 -10 70 0 90 90". Replaces home_joints_rad for this run, so the return pose follows it')
    p.add_argument("--mode", choices=("simple", "anygrasp"), help="default: use_simple_execute in grasp_config.yaml",
                   default="anygrasp" if env.get("BENCH_SM_PATH") == "candidates" else None)
    p.add_argument("--glasses", choices=("brown", "blue"), help="add a second box and simulated glasses. The user looks at "
                   'this box and says "box", so the glasses program picks the target and sends the grasp request')
    p.add_argument("--runs", type=run_count, default=1, help="repeat this many times, each in a fresh simulation")
    p.add_argument("--windows", action="store_true", help="show Gazebo and RViz (needs a desktop)")
    p.add_argument("--hands-on", action="store_true", help="start everything except the state machine and leave it running")
    options = p.parse_args(argv)
    if options.hands_on and options.runs != 1:
        p.error("--hands-on is one session, it takes no --runs")
    return options


def params_yaml(options):
    """Parameters read after grasp_config.yaml, "" when nothing differs from the committed settings."""
    lines = []
    if options.mode:
        lines.append(f"use_simple_execute: {'true' if options.mode == 'simple' else 'false'}")
    if options.start:
        lines.append(f"home_joints_rad: [{', '.join(f'{math.radians(a):.6f}' for a in options.start)}]")
    return "grasp_state_machine:\n  ros__parameters:\n" + "".join(f"    {l}\n" for l in lines) if lines else ""


class MoveMeter:
    """The most any one joint turned within one move, per state. A move is one goal of the arm controller."""
    def __init__(self):
        self.span, self.largest = {}, {}

    def new_move(self):
        self.span = {}

    def joints(self, state, degrees):
        for name, value in degrees.items():
            low, high = self.span.get(name, (value, value))
            self.span[name] = low, high = min(low, value), max(high, value)
            self.largest[state] = max(self.largest.get(state, (0, name)), (high - low, name))


def last_problem(node_log):
    """The state machine's own last three different warnings or errors since the grasp request, oldest first."""
    after = node_log[max(node_log.rfind("Grasp request: "), 0):]
    found = re.findall(r"\[(?:WARN|ERROR)\] \[[\d.]+\] \[grasp_state_machine\]: (.*)", after)
    return "\n    ".join(list(dict.fromkeys(found))[-3:]) if found else "no warning from the state machine"


def box_at(at, outlines):
    """Which box a wrist camera pixel is on. outlines: name -> ((left, top), (right, bottom))."""
    return next((name for name, (low, high) in outlines.items()
                 if all(a <= p <= b for a, p, b in zip(low, at, high))), None)


def result(*, lifted_m, lifted, ended, states, node_log, largest, folder, looked_at=None, picked=None):
    busy = [s for s in states if s != "IDLE"]
    lines = [f"RESULT: {'LIFTED' if lifted else 'NOT LIFTED'}, the box rose {lifted_m * 100:.1f} cm ({ended})",
             f"  last state: {busy[-1] if busy else 'IDLE'}   (all: {' > '.join(states) or 'none'})"]
    if looked_at:
        lines.append(f"  glasses: looked at the {looked_at} box, the wrist camera picked " + {
            "grasp_box": "the right box", "second_box": "the WRONG box"}.get(picked, "nothing that is a box"
                                                                              if picked else "nothing"))
    if not lifted:
        lines.append(f"  step that failed: {last_problem(node_log)}")
    lines += [f"  largest joint turn in one move, {state}: {turn:.0f} deg ({joint})" for state, (turn, joint) in largest.items()]
    return "\n".join(lines + [f"  logs: {folder}"])


if __name__ == "__main__":
    chosen = parse(sys.argv[1:])
    print(chosen.runs, "yes" if chosen.hands_on else "no")
