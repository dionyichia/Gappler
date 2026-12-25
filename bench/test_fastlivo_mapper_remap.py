"""The live mapper container must keep the mapper's own /tf off the shared tree (stdlib, static).

FAST-LIVO2 always broadcasts camera_init -> aft_mapped on /tf (LIVMapper.cpp:1574, no switch). With odom_source:=fastlivo the
bridge owns odom -> robot_base_link, so that extra tree must go to /fastlivo/tf. The probe script from T3.5d is frozen evidence
(its hash is recorded) and ran in a private domain, so it is exempt; every other live script that starts fastlivo_mapping must remap.
"""
from pathlib import Path
import re
import signal
import subprocess
import tempfile
import time
import unittest

REPO = Path(__file__).resolve().parents[1]
LIVE = REPO / "docs/sherman_docs/tools/fastlivo/live"
FROZEN = {"t35d_probe_container.sh"}
REMAPS = ("-r /tf:=/fastlivo/tf", "-r /tf_static:=/fastlivo/tf_static")


def mapper_command(text):
    """The fastlivo_mapping ros2 command as one logical line (backslash continuations joined)."""
    joined = re.sub(r"\\\n\s*", " ", text)
    return next(line for line in joined.splitlines() if "fastlivo_mapping" in line and "--ros-args" in line)


class MapperRemapTests(unittest.TestCase):
    def test_the_live_mapper_script_exists_and_remaps_both_tf_topics(self):
        script = LIVE / "t35e_mapper_container.sh"
        self.assertTrue(script.is_file())
        command = mapper_command(script.read_text())
        for remap in REMAPS:
            self.assertIn(remap, command)

    def test_every_non_frozen_live_script_that_starts_the_mapper_remaps(self):
        checked = []
        for script in sorted(LIVE.glob("*.sh")):
            text = script.read_text()
            if "fastlivo_mapping" not in text or script.name in FROZEN:
                continue
            checked.append(script.name)
            for remap in REMAPS:
                self.assertIn(remap, mapper_command(text), script.name)
        self.assertIn("t35e_mapper_container.sh", checked)

    def test_the_frozen_probe_is_unchanged_evidence(self):
        text = (LIVE / "t35d_probe_container.sh").read_text()
        self.assertNotIn("/fastlivo/tf", text, "the T3.5d probe script is recorded by hash and must not be edited")

    def test_the_new_script_keeps_the_safety_limits_of_the_probe(self):
        text = (LIVE / "t35e_mapper_container.sh").read_text()
        for needle in ("--cap-drop ALL", "no-new-privileges:true", "--user \"$(id -u):$(id -g)\"", "--memory 8g", "--pids-limit 512", "ROS_LOCALHOST_ONLY=1"):
            self.assertIn(needle, text)
        self.assertIn("ROS_DOMAIN_ID=${T35_ROS_DOMAIN_ID:-174}", text, "isolated domain 174 unless the operator chooses another")
        self.assertNotIn("--gpus", text)
        self.assertNotIn("--device", text)
        self.assertNotIn("docker.sock", text)


# Stands in for fastlivo_mapping. Counts its starts, then does what the file "plan" says for this start:
# camera = the known abort, other = another abort, late = runs and then aborts, up = runs until Ctrl-C.
FAKE_MAPPER = """#!/usr/bin/env python3
import pathlib, signal, sys, time
signal.signal(signal.SIGINT, lambda *_: sys.exit(0))
here = pathlib.Path(__file__).parent; starts = here / "starts"
n = len(starts.read_text()) if starts.exists() else 0
starts.write_text("x" * (n + 1))
plan = (here / "plan").read_text().split(); do = plan[min(n, len(plan) - 1)]
if do == "late": time.sleep(1.5)
if do == "up": time.sleep(30)
print("terminate called", file=sys.stderr)
print("  what():  " + ("Bad file" if do == "other" else "Camera model not correctly specified."), file=sys.stderr)
sys.exit(134)
"""


class StartRetryTests(unittest.TestCase):
    """Runs the part of the script that runs in the container, with fake programs instead of ROS. No Docker."""

    def start(self, plan):
        tmp = tempfile.TemporaryDirectory(); self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        text = (LIVE / "t35e_mapper_container.sh").read_text()
        inner = text[text.index("-c '") + 4:text.rindex("'")]
        self.assertIn("sleep 3", inner, "the start check waits 3 s")
        inner = inner.replace("sleep 3", "sleep 0.7")
        for real, fake in (("/fast_livo_ws/install/fast_livo/lib/fast_livo/", ""), ("/opt/ros/humble/lib/demo_nodes_cpp/", ""),
                           ("/opt/ros/humble/", ""), ("/fast_livo_ws/install/", ""), ("/out/", "")):
            inner = inner.replace(real, f"{self.dir}/{fake}")
        programs = {"fastlivo_mapping": FAKE_MAPPER, "parameter_blackboard": "#!/bin/sh\nexec sleep 1\n", "ros2": "#!/bin/sh\necho Pinhole\n"}
        for name, body in programs.items():
            (self.dir / name).write_text(body); (self.dir / name).chmod(0o755)
        (self.dir / "setup.bash").write_text(""); (self.dir / "plan").write_text(plan)
        return subprocess.Popen(["bash", "-c", inner], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True,
                                env={"PATH": f"{self.dir}:/usr/bin:/bin:/usr/local/bin", "CAMERA_CONFIG": "c", "MAPPER_CONFIG": "m", "SIM_TIME": "false"})

    def starts(self):
        file = self.dir / "starts"
        return len(file.read_text()) if file.exists() else 0

    def wait_for_starts(self, count):
        end = time.time() + 10
        while self.starts() < count and time.time() < end:
            time.sleep(0.05)

    def test_the_camera_abort_is_tried_again_and_its_message_kept(self):
        run = self.start("camera camera up")
        self.wait_for_starts(3); time.sleep(1.2)
        run.send_signal(signal.SIGTERM); out = run.communicate(timeout=10)[0]
        self.assertEqual(self.starts(), 3, out)
        self.assertIn("probe up", out)
        self.assertIn("Camera model not correctly specified", (self.dir / "mapper.stderr.try1.log").read_text())

    def test_five_aborts_end_with_a_clear_error(self):
        run = self.start("camera"); out = run.communicate(timeout=20)[0]
        self.assertEqual(self.starts(), 5, out)
        self.assertNotEqual(run.returncode, 0)
        self.assertNotIn("probe up", out)
        self.assertIn("FAST-LIVO2 DID NOT START", out)

    def test_another_abort_is_not_tried_again(self):
        run = self.start("other up"); out = run.communicate(timeout=10)[0]
        self.assertEqual(self.starts(), 1, out)
        self.assertNotEqual(run.returncode, 0)
        self.assertIn("Bad file", out)

    def test_a_crash_after_the_start_is_never_restarted(self):
        """A restart would put the robot's position back to zero while it may be driving."""
        run = self.start("late up"); out = run.communicate(timeout=10)[0]
        self.assertIn("probe up", out)
        self.assertEqual(self.starts(), 1, out)
        self.assertNotEqual(run.returncode, 0)

    def test_ctrl_c_between_tries_stops_everything(self):
        run = self.start("camera"); self.wait_for_starts(1)  # SIGTERM takes the same path as Ctrl-C, and works in a background job too
        run.send_signal(signal.SIGTERM); out = run.communicate(timeout=10)[0]
        self.assertLessEqual(self.starts(), 2, out)
        self.assertNotIn("DID NOT START", out)


if __name__ == "__main__":
    unittest.main()
