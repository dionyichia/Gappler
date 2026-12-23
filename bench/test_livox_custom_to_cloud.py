"""CustomMsg to PointCloud2 converter: the decoder against real bytes (stdlib, no ROS). The numpy fast path runs when numpy exists.

Why a hand decoder: decoding one 19,968-point CustomMsg with rclpy takes 110.6 ms on the box, longer than the LiDAR period,
while the numpy decode takes 0.38 ms and equals rclpy field for field (T3.5e write-up, Phase 1).
"""
import importlib.util
import json
import math
from pathlib import Path
import struct
import unittest

REPO = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("livox_custom_to_cloud", REPO / "nav/robot_slam/scripts/livox_custom_to_cloud.py")
conv = importlib.util.module_from_spec(spec)
spec.loader.exec_module(conv)
FIXTURES = json.loads((REPO / "bench/golden/livox_custom_msg.json").read_text())["fixtures"]


def point_tuples(fixture):
    return [tuple(p) for p in fixture["points"]]


class DecoderTests(unittest.TestCase):
    def test_reference_decoder_equals_what_rclpy_decodes_from_the_same_bytes(self):
        for fx in FIXTURES:
            msg = conv.decode_custom_msg(bytes.fromhex(fx["cdr_hex"]))
            self.assertEqual((msg["sec"], msg["nanosec"], msg["frame_id"]), (fx["sec"], fx["nanosec"], fx["frame_id"]))
            self.assertEqual((msg["timebase"], msg["point_num"], msg["lidar_id"]), (fx["timebase"], fx["point_num"], fx["lidar_id"]))
            self.assertEqual(msg["points"], point_tuples(fx), "%d points" % fx["points_wanted"])

    def test_fixtures_cover_many_one_and_zero_points(self):
        self.assertEqual(sorted(f["points_wanted"] for f in FIXTURES), [0, 1, 40])

    def test_truncated_or_short_buffers_are_refused(self):
        raw = bytes.fromhex(FIXTURES[0]["cdr_hex"])
        for cut in (3, 20, len(raw) - 25, len(raw) - 2):
            with self.assertRaises(ValueError, msg="cut to %d bytes" % cut):
                conv.decode_custom_msg(raw[:cut])

    def test_cloud_bytes_are_x_y_z_intensity_float32_in_16_byte_points(self):
        points = [(0, 1.5, -2.0, 0.25, 200, 0, 1), (0, 3.0, 4.0, 5.0, 7, 0, 2)]
        data = conv.cloud_bytes(points)
        self.assertEqual(len(data), 2 * conv.POINT_STEP)
        self.assertEqual(conv.POINT_STEP, 16)
        self.assertEqual(struct.unpack_from("<ffff", data, 0), (1.5, -2.0, 0.25, 200.0))
        self.assertEqual(struct.unpack_from("<ffff", data, 16), (3.0, 4.0, 5.0, 7.0))
        self.assertEqual([(f[0], f[1]) for f in conv.FIELDS], [("x", 0), ("y", 4), ("z", 8), ("intensity", 12)])

    def test_non_finite_points_are_dropped_not_passed_on(self):
        points = [(0, math.nan, 0.0, 0.0, 1, 0, 0), (0, 1.0, 2.0, 3.0, 9, 0, 0), (0, math.inf, 0.0, 0.0, 1, 0, 0)]
        data = conv.cloud_bytes(points)
        self.assertEqual(len(data), conv.POINT_STEP)
        self.assertEqual(struct.unpack("<ffff", data), (1.0, 2.0, 3.0, 9.0))

    def test_frame_id_lengths_that_need_alignment_padding(self):
        """Build CDR by hand for frame_id lengths 1 to 9 (the real one, livox_frame, happens to need no padding)."""
        points = [(7, 1.0, 2.0, 3.0, 4, 5, 6), (8, -1.0, -2.0, -3.0, 9, 10, 11), (9, 0.5, 0.25, 0.125, 1, 2, 3)]
        for length in range(1, 10):
            frame = "f" * length
            raw = bytearray(b"\x00\x01\x00\x00")  # encapsulation header, little endian
            body = bytearray(struct.pack("<iII", 12, 345, length + 1) + frame.encode() + b"\0")
            body += b"\0" * (-len(body) % 8)  # timebase is 8-byte aligned
            body += struct.pack("<QIB3x", 1234567890123, len(points), 3)
            body += struct.pack("<I", len(points))
            for i, pt in enumerate(points):
                body += struct.pack("<IfffBBB", *pt) + (b"\0" if i < len(points) - 1 else b"")  # no pad after the last point
            msg = conv.decode_custom_msg(bytes(raw + body))
            self.assertEqual((msg["frame_id"], msg["sec"], msg["nanosec"], msg["timebase"], msg["lidar_id"]), (frame, 12, 345, 1234567890123, 3), length)
            self.assertEqual(msg["points"], points, "frame_id length %d" % length)

    def test_numpy_fast_path_equals_the_reference_on_every_fixture(self):
        try:
            import numpy  # noqa: F401
        except ImportError:
            self.skipTest("numpy not installed here; runs on the lab box")
        for fx in FIXTURES:
            raw = bytes.fromhex(fx["cdr_hex"])
            ref = conv.decode_custom_msg(raw)
            fast = conv.decode_custom_msg_numpy(raw)
            self.assertEqual((fast["sec"], fast["nanosec"], fast["frame_id"], fast["timebase"], fast["point_num"]),
                             (ref["sec"], ref["nanosec"], ref["frame_id"], ref["timebase"], ref["point_num"]))
            self.assertEqual([tuple(float(v) for v in row) for row in fast["array"].tolist()], [tuple(float(v) for v in p) for p in ref["points"]])
            self.assertEqual(conv.cloud_bytes_numpy(fast["array"]), conv.cloud_bytes(ref["points"]))


class DeskewTests(unittest.TestCase):
    """Gyro deskew: put every point of one scan back into the pose the sensor had at scan start (T3.5h).

    The scene is built in the scan-start frame (what deskew must return). Each point is then "measured" the way a
    turning LiDAR would: at time t the sensor has rotated by omega*t, so the point is seen in the rotated sensor frame.
    """

    @classmethod
    def setUpClass(cls):
        try:
            import numpy
        except ImportError:
            raise unittest.SkipTest("numpy not installed here; runs on the lab box")
        cls.np = numpy

    @staticmethod
    def rot(np, rotvec):
        """Rodrigues rotation matrix for a rotation vector (test-side reference, independent of the node code)."""
        angle = np.linalg.norm(rotvec)
        if angle < 1e-12:
            return np.eye(3)
        k = rotvec / angle
        kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        return np.eye(3) + np.sin(angle) * kx + (1 - np.cos(angle)) * kx @ kx

    def scan(self, omega, n=400, period=0.1, wall_x=3.0, shuffle=False):
        """A flat wall 3 m ahead, y from -1.5 to 1.5, swept over one 0.1 s scan while the sensor turns at omega (rad/s, 3-vector)."""
        np = self.np
        omega = np.asarray(omega, float)
        t = np.linspace(0.0, period, n)
        truth = np.stack([np.full(n, wall_x), np.linspace(-1.5, 1.5, n), np.linspace(-0.3, 0.3, n)], 1)
        raw = np.stack([self.rot(np, omega * ti).T @ p for ti, p in zip(t, truth)])  # sensor turned by omega*t sees the point rotated back
        if shuffle:
            order = np.random.RandomState(0).permutation(n)
            t, truth, raw = t[order], truth[order], raw[order]
        gyro_t = np.arange(-0.02, period + 0.02, 0.005)  # 200 Hz, one sample either side of the scan
        gyro = np.tile(omega, (len(gyro_t), 1))
        return raw, t, truth, gyro_t, gyro

    def test_turning_wall_comes_back_flat_in_the_scan_start_frame(self):
        np = self.np
        raw, t, truth, gt, g = self.scan([0.0, 0.0, 0.5])
        self.assertGreater(np.abs(raw - truth).max(), 0.1, "the scenario must smear by more than 10 cm or the test proves nothing")
        out = conv.deskew_rotation(raw, t, gt, g)
        self.assertLess(np.abs(out - truth).max(), 1e-3)

    def test_rotation_about_a_tilted_axis_is_undone_too(self):
        np = self.np
        raw, t, truth, gt, g = self.scan([0.2, -0.15, 0.4])
        out = conv.deskew_rotation(raw, t, gt, g)
        self.assertLess(np.abs(out - truth).max(), 1e-3)

    def test_points_may_arrive_out_of_time_order(self):
        np = self.np
        raw, t, truth, gt, g = self.scan([0.0, 0.0, 0.5], shuffle=True)
        out = conv.deskew_rotation(raw, t, gt, g)
        self.assertLess(np.abs(out - truth).max(), 1e-3)

    def test_wrong_gyro_sign_makes_the_smear_worse_not_better(self):
        np = self.np
        raw, t, truth, gt, g = self.scan([0.0, 0.0, 0.5])
        out = conv.deskew_rotation(raw, t, gt, -g)
        self.assertGreater(np.abs(out - truth).max(), np.abs(raw - truth).max())

    def test_still_sensor_and_first_point_are_left_alone(self):
        np = self.np
        raw, t, truth, gt, g = self.scan([0.0, 0.0, 0.0])
        self.assertTrue(np.allclose(conv.deskew_rotation(raw, t, gt, g), raw, atol=1e-9))
        raw, t, truth, gt, g = self.scan([0.0, 0.0, 0.5])
        self.assertTrue(np.allclose(conv.deskew_rotation(raw, t, gt, g)[0], raw[0], atol=1e-9), "t=0 is the reference pose")

    def test_deskew_array_moves_only_xyz_and_leaves_the_input_alone(self):
        """The node deskews the decoded structured array, then the existing cloud_bytes_numpy writes it out."""
        np = self.np
        fx = next(f for f in FIXTURES if f["points_wanted"] == 40)
        array = conv.decode_custom_msg_numpy(bytes.fromhex(fx["cdr_hex"]))["array"]
        before = array.copy()
        end = float(array["t"].max()) * 1e-9
        gt = np.arange(-0.02, end + 0.02, 0.005)
        g = np.tile([0.0, 0.0, 0.5], (len(gt), 1))
        out = conv.deskew_array(array, gt, g)
        self.assertTrue((array == before).all(), "the decoded array must not be modified in place")
        for name in ("t", "refl", "tag", "line"):
            self.assertTrue((out[name] == array[name]).all(), name)
        xyz = np.stack([array["x"], array["y"], array["z"]], 1).astype(float)
        expect = conv.deskew_rotation(xyz, array["t"] * 1e-9, gt, g)
        self.assertTrue(np.allclose(np.stack([out["x"], out["y"], out["z"]], 1), expect, atol=1e-5))
        self.assertEqual(out.dtype, array.dtype)
        self.assertIsNone(conv.deskew_array(array, gt[:1], g[:1]), "no usable gyro means the caller publishes the raw cloud")

    def test_gyro_stamps_are_made_relative_to_the_scan_stamp_without_losing_microseconds(self):
        """Real stamps are epoch seconds (about 1.78e9): one float64 of them resolves only 2.4e-7 s, so subtract whole seconds first."""
        np = self.np
        sec, nsec = 1781000000, 999_000_000  # scan stamp 0.999 s past a whole second, so the IMU rows cross a second boundary
        rows = []
        for offset_ms in (-20, -5, 5, 20):  # the last two fall in the next second
            total = nsec + offset_ms * 1_000_000
            rows.append((sec + total // 1_000_000_000, total % 1_000_000_000, 0.1, 0.2, 0.3))
        gyro_t, gyro = conv.relative_gyro(rows, sec, nsec)
        self.assertEqual(rows[-1][0], sec + 1)
        self.assertTrue(np.allclose(gyro_t, [-0.020, -0.005, 0.005, 0.020], atol=1e-9))
        self.assertTrue(np.allclose(gyro, [[0.1, 0.2, 0.3]] * 4))
        later = [(sec + 1, 4_000_000, 0, 0, 1.0)]  # 5 ms after the scan stamp, across a second boundary
        self.assertAlmostEqual(float(conv.relative_gyro(later, sec, nsec)[0][0]), 0.005, places=9)
        self.assertEqual(conv.relative_gyro([], sec, nsec)[0].shape, (0,))

    def test_gyro_that_does_not_cover_the_scan_means_no_deskew(self):
        np = self.np
        raw, t, truth, gt, g = self.scan([0.0, 0.0, 0.5])
        late = gt + 0.05  # first sample 30 ms after scan start, past the 10 ms tolerance
        self.assertIsNone(conv.deskew_rotation(raw, t, late, g))
        self.assertIsNone(conv.deskew_rotation(raw, t, gt[:1], g[:1]), "one sample cannot be integrated")
        near = gt + 0.005  # 5 ms late is inside the tolerance
        self.assertIsNotNone(conv.deskew_rotation(raw, t, near, g))
        self.assertTrue(np.isfinite(conv.deskew_rotation(raw, t, near, g)).all())


if __name__ == "__main__":
    unittest.main()
