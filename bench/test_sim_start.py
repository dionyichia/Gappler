#!/usr/bin/env python3
"""L0: the sim start-up retry (bench/nodes/sim_start.py) on log lines saved from real good and failed starts. No sim, no ROS."""
from pathlib import Path
import sys
import tempfile
import unittest

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "bench/nodes"))
import sim_start  # noqa: E402

LOST = "failed to send response to %s (timeout): client will not receive response, at ./src/rmw_response.cpp:154, at ./src/rcl/service.c:314"
ACTIVE = "[lifecycle_manager-26] [INFO] [1798362934.765992562] [lifecycle_manager_navigation]: \x1b[34m\x1b[1mManaged nodes are active\x1b[0m\x1b[0m"
STOPPING = "[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)"
# Lines from failed starts on the lab box, 27 December 2026: each of these starts never became ready.
FAILED = {
    "robot description": "[robot_state_publisher-2] [WARN] [1798364786.897250054] [robot_state_publisher.rclcpp]: " + LOST % "/robot_state_publisher/get_parameters",
    "Nav2 step": "[smoother_server-20] [WARN] [1798363103.923875788] [smoother_server.rclcpp]: " + LOST % "/smoother_server/change_state",
    "Nav2 gave up": "[lifecycle_manager-26] [ERROR] [1798384411.324104697] [lifecycle_manager_navigation]: Failed to bring up all requested nodes. Aborting bringup.",
}
# The same kind of warning, seen in starts that worked.
HARMLESS = "[ign-1] [WARN] [1798362909.851237070] [controller_manager.rclcpp]: " + LOST % "/controller_manager/list_controllers"


class Detect(unittest.TestCase):
    def test_failed_starts_are_seen(self):
        for name, line in FAILED.items():
            self.assertTrue(sim_start.failure(f"a\n{line}\nb"), name)

    def test_good_start_is_not(self):
        self.assertIsNone(sim_start.failure(f"{HARMLESS}\n{ACTIVE}\n"))

    def test_lines_after_the_stop_signal_mean_nothing(self):
        self.assertIsNone(sim_start.failure(f"{ACTIVE}\n{STOPPING}\n{FAILED['Nav2 step']}\n"))


class Probe:
    """What sim_start needs of a ROS probe."""

    def __init__(self, spins=1):
        self.launch, self.destroyed, self.spins = None, False, spins
        self.node = self

    def destroy_node(self):
        self.destroyed = True

    def wait_until(self, done, wall_limit, what):
        assert any(done() for _ in range(self.spins)), f"timed out waiting for {what}"


class Retry(unittest.TestCase):
    def run_start(self, logs, args=("nav2:=true",), ready=lambda probe: True, then=None, helpers=None, spins=1):
        """logs: what each launch writes, in turn."""
        self.probes, self.stopped, self.printed, launched = [], [], [], iter(logs)

        def spawn(command, log):
            log.write(next(launched))
            return len(self.probes)

        def make_probe():
            self.probes.append(Probe(spins))
            return self.probes[-1]

        with tempfile.TemporaryDirectory() as folder:
            self.log, self.count = Path(folder) / "run.log", Path(folder) / "failed.log"
            try:
                return sim_start.start(make_probe, list(args), self.log, ready, 60, spawn=spawn, stop=self.stopped.append,
                                       then=then, helpers=helpers, settings={"retries": 2, "nav2_active_s": 120}, say=self.printed.append, count=self.count)
            finally:
                self.kept = sorted(p.name for p in Path(folder).iterdir())
                self.counted = self.count.read_text().splitlines() if self.count.exists() else []

    def test_good_first_try(self):
        process, probe = self.run_start([ACTIVE])
        self.assertEqual((process, len(self.probes), self.counted, self.stopped), (1, 1, [], []))
        self.assertIs(probe.launch, process)

    def test_failed_then_good_is_printed_and_counted(self):
        process, probe = self.run_start([FAILED["Nav2 step"], ACTIVE])
        self.assertEqual((process, self.stopped), (2, [1]))
        self.assertTrue(self.probes[0].destroyed)
        self.assertEqual(len(self.counted), 1)
        self.assertIn("FAILED START 1 of 3", self.printed[0])
        self.assertIn("run.log.start1", self.kept)  # the failed launch log is not written over

    def test_two_retries_then_it_raises(self):
        with self.assertRaisesRegex(AssertionError, "3 times"):
            self.run_start([FAILED["robot description"]] * 3)
        self.assertEqual((self.stopped, len(self.counted), [p.destroyed for p in self.probes]), ([1, 2, 3], 3, [True] * 3))

    def test_nav2_waits_for_active(self):
        with self.assertRaises(AssertionError):
            self.run_start([""] * 3)

    def test_without_nav2_the_callers_ready_is_enough(self):
        self.assertEqual(self.run_start([""], args=())[0], 1)
        with self.assertRaises(AssertionError):
            self.run_start([""] * 3, args=(), ready=lambda probe: False)

    def test_helper_runs_before_the_nav2_wait_and_is_stopped_with_a_failed_try(self):
        """In fastlivo mode Nav2 only becomes active once the stand-in publishes, so it must start first."""
        helpers, launched = [], []

        def then():  # stands for the stand-in: the second try's log becomes active only once it runs
            helpers.append(f"standin{len(self.probes)}")
            launched.append(helpers[-1])
            with self.log.open("a") as log:
                log.write((FAILED["Nav2 step"] if len(self.probes) == 1 else ACTIVE) + "\n")

        def ready(probe):
            return True

        process, _ = self.run_start(["", ""], ready=ready, then=then, helpers=helpers, spins=2)
        self.assertEqual((process, launched, helpers), (2, ["standin1", "standin2"], ["standin2"]))
        self.assertEqual(self.stopped, ["standin1", 1])

    def test_nothing_else_is_retried(self):
        with self.assertRaises(KeyboardInterrupt):
            self.run_start([ACTIVE], ready=lambda probe: (_ for _ in ()).throw(KeyboardInterrupt()))
        self.assertEqual((self.stopped, len(self.probes)), ([1], 1))


class HeldLock(unittest.TestCase):
    def test_only_a_held_lock_of_this_domain(self):
        with tempfile.TemporaryDirectory() as folder:
            def lock(domain, participant, value):
                port = 7400 + 250 * domain + 11 + 2 * participant
                Path(folder, f"sem.fastrtps_port{port}_mutex").write_bytes(value.to_bytes(4, "little") + bytes(28))
                return port
            held = lock(131, 17, 0)
            lock(131, 1, 1)
            lock(137, 1, 0)
            self.assertEqual(sim_start.held_locks(131, Path(folder)), [f"sem.fastrtps_port{held}_mutex"])
            self.assertEqual(sim_start.held_locks(139, Path(folder)), [])


class OnePlace(unittest.TestCase):
    def test_no_sim_test_launches_the_sim_itself(self):
        own = [p.name for p in (REPO / "bench/nodes").glob("test_robot_sim_*.py") if '"ros2", "launch", "robot_sim"' in p.read_text()]
        self.assertEqual(own, [])


if __name__ == "__main__":
    unittest.main()
