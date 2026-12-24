#!/usr/bin/env python3
"""Stand-in for the Aria glasses in Gazebo (T0.25l). Simulation only, started by robot_sim.launch.py glasses:=...

Publishes what the glasses app publishes and aria_segmentation_client reads: the undistorted image as JPEG, and the
gaze as a pixel in it. The gaze is the true centre of the model named by the look_at parameter, which can be changed
while it runs. No eye-tracking error, head movement, blur or delay. The spoken word is not sent here.
"""
import math


def pixel(point, pose, size_px, focal_px):
    """Where a world point is in the picture, (u, v), or None outside it.
    pose is x y z roll pitch yaw with roll 0. Gazebo cameras look along +x, y left, z up."""
    dx, dy, dz = (p - q for p, q in zip(point, pose[:3]))
    pitch, yaw = pose[4], pose[5]
    level = math.cos(yaw) * dx + math.sin(yaw) * dy
    left = -math.sin(yaw) * dx + math.cos(yaw) * dy
    ahead = math.cos(pitch) * level - math.sin(pitch) * dz
    up = math.sin(pitch) * level + math.cos(pitch) * dz
    if ahead <= 0:
        return None
    u, v = size_px / 2 - focal_px * left / ahead, size_px / 2 - focal_px * up / ahead
    return (u, v) if 0 <= u < size_px and 0 <= v < size_px else None


def main():
    import cv2
    import numpy as np
    import rclpy
    from geometry_msgs.msg import PointStamped
    from rclpy.clock import Clock, ClockType
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Image
    from tf2_msgs.msg import TFMessage

    from gappler_common import config

    class SimGlasses(Node):
        def __init__(self):
            super().__init__("sim_glasses")
            topics = config("aria")["topics"]
            self.declare_parameter("look_at", "")
            self.pose = self.declare_parameter("pose", [0.0]).value
            self.size_px = self.declare_parameter("size_px", 0).value
            self.focal_px = self.declare_parameter("focal_px", 0.0).value
            self.places = {}
            self.image_pub = self.create_publisher(CompressedImage, topics["rgb_camera_undistorted"], 10)
            self.gaze_pub = self.create_publisher(PointStamped, topics["eye_tracking_gaze_estimate"], 10)
            self.create_subscription(Image, "/sim/glasses/image", self.on_image, qos_profile_sensor_data)
            self.create_subscription(TFMessage, "/sim/ground_truth/poses", self.on_truth, 10)
            # on the wall clock: the client counts gaze by arrival time, and the simulation may run slowly
            self.create_timer(0.1, self.send_gaze, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def on_image(self, msg):
            rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            rgb = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
            # The glasses app encodes its RGB array as if it were BGR, and the client relies on that.
            out = CompressedImage(header=msg.header, format="jpeg")
            out.data = cv2.imencode(".jpg", rgb)[1].tobytes()
            self.image_pub.publish(out)

        def on_truth(self, msg):
            for t in msg.transforms:
                p = t.transform.translation
                self.places[t.child_frame_id] = (p.x, p.y, p.z)

        def send_gaze(self):
            place = self.places.get(self.get_parameter("look_at").value)
            at = place and pixel(place, self.pose, self.size_px, self.focal_px)
            if at:
                gaze = PointStamped()
                gaze.header.stamp = self.get_clock().now().to_msg()
                gaze.point.x, gaze.point.y = at
                self.gaze_pub.publish(gaze)

    rclpy.init()
    node = SimGlasses()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
