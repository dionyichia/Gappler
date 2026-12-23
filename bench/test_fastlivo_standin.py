"""L0: the bench-only FAST-LIVO2 stand-in and the real odom bridge on it (T0.25g). Stdlib only, runs nothing."""
import importlib.util
import math
from pathlib import Path
import unittest

REPO = Path(__file__).resolve().parents[1]
STANDIN = REPO / "bench/nodes/fastlivo_standin.py"
STANDIN_YAML = REPO / "bench/nodes/fastlivo_standin.yaml"
IMU_IN_BASE = (0.191, 0.02329, 0.15588)  # written out here: the check must not read the number it tests
IDENTITY = (0.0, 0.0, 0.0, 1.0)
CFG = {"partial_offset_m": 0.005, "drift_amplitude_m": 0.067, "drift_period_s": 20.0, "lag_s": 0.15,
       "fault_after_s": 5.0, "dropout_s": 0.8, "jump_m": 0.8}


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def yaw_pose(x, y, yaw):
    return (x, y, 0.0), (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))


def angle_between(standin, a, b):
    """Rotation angle of b relative to a, rad."""
    _, q = standin.compose(standin.inverse(a), b)
    return 2 * math.atan2(math.sqrt(sum(c * c for c in q[:3])), abs(q[3]))


class StandinTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.standin = load(STANDIN, "fastlivo_standin")
        cls.bridge = load(REPO / "nav/robot_slam/scripts/fastlivo_odom_bridge.py", "fastlivo_odom_bridge")

    def test_compose_and_inverse(self):
        base = yaw_pose(1.0, 2.0, math.pi / 2)
        imu = self.standin.compose(base, (IMU_IN_BASE, IDENTITY))
        for got, want in zip(imu[0], (1 - 0.02329, 2 + 0.191, 0.15588)):
            self.assertAlmostEqual(got, want, delta=1e-9)
        pos, quat = self.standin.compose(base, self.standin.inverse(base))
        for got, want in zip(pos + quat, (0, 0, 0, 0, 0, 0, 1)):
            self.assertAlmostEqual(got, want, delta=1e-9)

    def track(self, offset_in_bridge):
        """Truth poses of the base through a drive and a turn, run through the stand-in math and the real bridge."""
        start = yaw_pose(1.0, 2.0, math.radians(30))
        truths = [start]
        for k in range(1, 11):  # 1 m forward along the start heading
            truths.append(self.standin.compose(start, ((0.1 * k, 0.0, 0.0), IDENTITY)))
        end = truths[-1]
        for k in range(1, 10):  # then 90 degrees left in place
            truths.append(self.standin.compose(end, yaw_pose(0.0, 0.0, math.radians(10 * k))))
        imu0 = self.standin.compose(start, (IMU_IN_BASE, IDENTITY))
        core = self.bridge.OdomFromMapper(offset_in_bridge)
        errors = []
        for truth in truths:
            imu = self.standin.compose(truth, (IMU_IN_BASE, IDENTITY))
            pose = self.standin.compose(self.standin.inverse(imu0), imu)
            got = core.update(*pose)
            want = self.standin.compose(self.standin.inverse(start), truth)
            errors.append((math.dist(got[0], want[0]), angle_between(self.standin, want, got)))
        return errors

    def test_bridge_follows_truth_with_the_right_offset(self):
        for position, heading in self.track(IMU_IN_BASE):
            self.assertLess(position, 1e-6)
            self.assertLess(heading, 1e-6)

    def test_bridge_with_a_wrong_offset_is_caught(self):
        errors = self.track((0.191, 0.0, 0.15588))
        self.assertGreater(max(position for position, _ in errors[11:]), 0.01, "the check cannot fail")

    def scan(self, profile, t, pose=None):
        pose = pose or yaw_pose(1.0, 2.0, 0.3)
        return self.standin.poses_for_scan(t, (100, 0), pose, profile, CFG), pose

    def test_two_poses_per_scan_the_later_is_final(self):
        out, pose = self.scan([], 1.0)
        self.assertEqual(len(out), 2)
        (stamp_a, partial), (stamp_b, final) = out
        self.assertEqual(stamp_a, stamp_b)
        self.assertAlmostEqual(partial[0][0] - pose[0][0], 0.005, delta=1e-12)
        self.assertEqual(partial[0][1:], pose[0][1:])
        self.assertEqual(final, pose)

    def test_lag_moves_stamps_later(self):
        out, _ = self.scan(["lag"], 1.0)
        self.assertEqual({stamp for stamp, _ in out}, {(100, 150_000_000)})

    def test_drift_is_a_bounded_sinusoid_along_x(self):
        base = yaw_pose(0.0, 0.0, 0.0)
        x = lambda t: self.scan(["drift"], t, base)[0][1][1][0][0]
        self.assertAlmostEqual(x(0.0), 0.0, delta=1e-12)
        self.assertAlmostEqual(x(5.0), 0.067, delta=1e-9)
        self.assertLessEqual(max(abs(x(k * 0.1)) for k in range(401)), 0.067 + 1e-12)

    def test_dropout_publishes_nothing_for_its_window(self):
        for t in (5.0, 5.4, 5.79):
            self.assertEqual(self.scan(["dropout"], t)[0], [])
        for t in (4.9, 5.9):
            self.assertEqual(len(self.scan(["dropout"], t)[0]), 2)

    def test_jump_adds_x_from_the_fault_time(self):
        base = yaw_pose(0.0, 0.0, 0.0)
        final = lambda t: self.scan(["jump"], t, base)[0][1][1][0][0]
        self.assertEqual(final(4.9), 0.0)
        self.assertAlmostEqual(final(5.0), 0.8, delta=1e-12)
        self.assertAlmostEqual(final(30.0), 0.8, delta=1e-12)

    def test_yaml_has_the_profiles_and_numbers(self):
        text = STANDIN_YAML.read_text()
        for line in ('profile_none: ""', 'profile_corrected: "drift"', 'profile_uncorrected: "drift,lag"',
                     'profile_dropout: "dropout"', 'profile_jump: "jump"', "partial_offset_m: 0.005",
                     "drift_amplitude_m: 0.067", "drift_period_s: 20.0", "lag_s: 0.15", "fault_after_s: 5.0",
                     "dropout_s: 0.8", "jump_m: 0.8"):
            self.assertIn(line, text)

    def test_standin_never_reads_the_bridge_offset(self):
        self.assertNotIn("body_in_base", STANDIN.read_text())


if __name__ == "__main__":
    unittest.main()
