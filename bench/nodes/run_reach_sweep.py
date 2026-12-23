"""Ask MoveIt which grasps of the reach sweep (T12.1) are free of collisions. Run by bench/reach_sweep.sh.

For every point, table height, tilt and yaw it takes the roomiest way in that touches nothing with the gripper open:
10 cm straight in, else 5 cm, else only the grasp itself (approach_m). It knows the arm, the robot's own frame and a table right in front of the robot. It does NOT know the object,
things beside it, or whether the arm can get from its driving pose to the start of the way in.
Usage: run_reach_sweep.py OUT.csv [quick]
"""
from collections import Counter
import csv
import math
from pathlib import Path
import random
import sys
import time

import rclpy
from rclpy.node import Node
from moveit_msgs.srv import ApplyPlanningScene, GetPositionFK, GetPositionIK, GetStateValidity

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import reach_sweep as rs  # noqa: E402
import test_robot_sim_park_reach as pr  # noqa: E402

JOINTS = pr.JOINTS
EDGE = 0.23 + 0.03 - pr.ARM_XYZ[0]  # the table as close as the robot's padded front allows, metres from the arm axis
FIELDS = ["table_m", "ahead_m", "left_m", "tilt_deg", "yaw_deg", "result", "approach_m", "margin_rad", *JOINTS]


class Checker(Node):
    def __init__(self):
        super().__init__("reach_sweep")
        self.valid = self.create_client(GetStateValidity, "/check_state_validity")
        self.scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.fk = self.create_client(GetPositionFK, "/compute_fk")
        self.ik = self.create_client(GetPositionIK, "/compute_ik")
        self.hits = Counter()

    def call(self, client, request, what):
        if not client.wait_for_service(timeout_sec=60):
            raise SystemExit(f"FAIL: {what} never came up")
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=30)
        if not future.done():
            raise SystemExit(f"FAIL: {what} did not answer in 30 s")
        return future.result()

    def free(self, joints):
        request = GetStateValidity.Request(group_name="rm_group")
        request.robot_state.is_diff = True
        request.robot_state.joint_state.name = JOINTS
        request.robot_state.joint_state.position = [float(q) for q in joints]
        answer = self.call(self.valid, request, "/check_state_validity")
        if not answer.valid:
            self.hits.update({" / ".join(sorted((c.contact_body_1, c.contact_body_2))) for c in answer.contacts})
        return answer.valid

    def table(self, height):
        top = height - pr.ARM_XYZ[2]
        thick = pr.ps.TABLE_THICK
        pr.add_obstacles(self, [pr.obstacle("table", (-(EDGE + 0.5), 0.0, top - thick / 2), (1.0, 1.8, thick))])


def check_model(n):
    """The formula and MoveIt must describe the same arm, and MoveIt must notice a collision."""
    dice = random.Random(0)
    for _ in range(50):
        q = [dice.uniform(-limit, limit) for *_, limit in rs.CHAIN]
        request = GetPositionFK.Request(fk_link_names=["Link6", "grasp_frame"])
        request.header.frame_id = "base_link"
        request.robot_state.joint_state.name, request.robot_state.joint_state.position = JOINTS, q
        answer = n.call(n.fk, request, "/compute_fk")
        position, rows = rs.fk(q)
        for pose, want in zip(answer.pose_stamped, (position, [p + rs.TIP * r[2] for p, r in zip(position, rows)])):
            p = pose.pose.position
            assert math.dist((p.x, p.y, p.z), want) < 1e-4, f"FAIL: MoveIt puts the hand elsewhere at {q}"
    n.table(rs.TABLES[0])
    assert n.free(pr.HOME), "FAIL: MoveIt calls the home pose a collision"
    low = (0.35, 0.0, rs.TABLES[0] - pr.ARM_XYZ[2] - 0.05)  # fingertips 5 cm under the table top
    ways = rs.ways_in(low, 90, 0)
    assert ways, "FAIL: the table check has no grasp to try"
    seen = [n.free(steps[-1]) for _, steps in ways]
    assert not any(seen), f"FAIL: MoveIt calls {sum(seen)} of {len(seen)} grasps through the table free"
    n.hits.clear()
    # MoveIt's own solver, given 5 tries each, must not reach a grasp that the formula calls impossible.
    asked = 0
    while asked < 60:
        point = (dice.choice(rs.AHEAD), dice.choice(rs.LEFT), 0.2)
        position, rows = rs.grasp(point, dice.choice(rs.TILTS), dice.choice(rs.YAWS), 1)
        if rs.ik(position, rows):
            continue
        asked += 1
        seeds = [[dice.uniform(-2, 2) for _ in JOINTS] for _ in range(5)]
        assert pr.solve_ik(n, pr.pose_of(position, rows), seeds) is None, f"FAIL: MoveIt reaches {point}, the formula does not"
    print("model check OK: same hand positions, home is free, the table is seen, 60 impossible grasps confirmed", flush=True)


def main():
    out, quick = Path(sys.argv[1]), "quick" in sys.argv[2:]
    rclpy.init()
    n = Checker()
    pr.add_body(n)
    check_model(n)
    aheads, lefts, tables = (rs.AHEAD[::3], (0.0,), (0.70,)) if quick else (rs.AHEAD, rs.LEFT, rs.TABLES)
    count, start = Counter(), time.time()
    with out.open("w", newline="") as file:
        rows = csv.writer(file)
        rows.writerow(FIELDS)
        for table in tables:
            n.table(table)
            for ahead in aheads:
                for left in lefts:
                    for tilt in rs.TILTS:
                        for yaw in rs.YAWS:
                            point = (ahead, left, table + rs.ABOVE_TABLE - pr.ARM_XYZ[2])
                            for approach in rs.APPROACHES:
                                ways = rs.ways_in(point, tilt, yaw, approach)
                                # The grasp itself first: it is what most often touches something.
                                good = next(((m, s) for m, s in ways if all(n.free(q) for q in reversed(s))), None)
                                if good:
                                    break
                            result = "ok" if good else "hits" if ways else "cannot"
                            count[result] += 1
                            joints = [f"{q:.4f}" for q in good[1][-1]] if good else [""] * 6
                            rows.writerow([table, ahead, left, tilt, yaw, result, approach if good else "", f"{good[0]:.3f}" if good else "", *joints])
            file.flush()
            print(f"table {table} m done, {time.time() - start:.0f} s, {dict(count)}", flush=True)
    print("what was touched most:", n.hits.most_common(12))
    print(f"SWEEP DONE: {sum(count.values())} grasps in {time.time() - start:.0f} s -> {out}")


if __name__ == "__main__":
    main()
