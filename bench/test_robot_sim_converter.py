"""L0: the sim's PointCloud2 to Livox CustomMsg encoder (T0.25g). Stdlib only, runs nothing."""
import importlib.util
from pathlib import Path
import struct
import unittest

REPO = Path(__file__).resolve().parents[1]
HAS_NUMPY = importlib.util.find_spec("numpy") is not None
INF, NAN = float("inf"), float("nan")


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, REPO / path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def f32(value):
    return struct.unpack("<f", struct.pack("<f", value))[0]


def make_cloud():
    """24 organized points, width 3 and height 8, with the awkward ones at fixed places."""
    rows = [(0.1 * i + 0.01, -0.2 * i, 0.3 * i + 0.5, float(i)) for i in range(24)]
    rows[1] = (INF, 0.0, 0.0, 5.0)
    rows[2] = (NAN, 1.0, 2.0, 3.0)
    rows[4] = (1.0, 2.0, 3.0, 300.0)
    rows[5] = (1.0, 2.0, 3.0, -5.0)
    rows[7] = (1.0, 2.0, 3.0, 2.5)  # rounds half to even: 2 in both encoders
    return rows


class EncoderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.sim = load("nav/robot_sim/scripts/cloud_to_livox_custom.py", "cloud_to_livox_custom")
        cls.real = load("nav/robot_slam/scripts/livox_custom_to_cloud.py", "livox_custom_to_cloud")

    def encode(self, rows, width=3, lines=4):
        return self.sim.custom_msg_cdr(12, 345, "livox_frame", self.sim.custom_points(rows, width, lines))

    def test_round_trip_through_the_real_decoder(self):
        rows = make_cloud()
        msg = self.real.decode_custom_msg(self.encode(rows))
        self.assertEqual((msg["sec"], msg["nanosec"], msg["frame_id"]), (12, 345, "livox_frame"))
        self.assertEqual(msg["timebase"], 12_000_000_345)
        self.assertEqual((msg["point_num"], len(msg["points"]), msg["lidar_id"]), (24, 24, 0))
        for i, (offset, x, y, z, refl, tag, line) in enumerate(msg["points"]):
            with self.subTest(point=i):
                self.assertEqual((offset, tag, line), (0, 0, (i // 3) % 4))
                if i in (1, 2):
                    self.assertEqual((x, y, z, refl), (0.0, 0.0, 0.0, 0))
                else:
                    self.assertEqual((x, y, z), tuple(f32(v) for v in rows[i][:3]))
        self.assertEqual(msg["points"][4][4], 255)  # 300 clips
        self.assertEqual(msg["points"][5][4], 0)    # -5 clips
        self.assertEqual(msg["points"][7][4], 2)    # 2.5 rounds half to even
        self.assertEqual(msg["points"][3][4], 3)

    def test_empty_cloud(self):
        msg = self.real.decode_custom_msg(self.encode([]))
        self.assertEqual((msg["point_num"], msg["points"]), (0, []))

    @unittest.skipUnless(HAS_NUMPY, "needs numpy (present on pluto)")
    def test_numpy_encoder_is_byte_identical(self):
        import numpy as np
        for rows in (make_cloud(), []):
            with self.subTest(points=len(rows)):
                xyzi = np.array(rows, dtype=np.float32).reshape(-1, 4)
                fast = self.sim.custom_msg_cdr_numpy(12, 345, "livox_frame", xyzi, 3, 4)
                self.assertEqual(bytes(fast), self.encode(rows))


if __name__ == "__main__":
    unittest.main()
