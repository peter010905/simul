"""Optional CLAHE proposals at low-FPS stops, validated on the original image."""
import math

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool

from osp_mission import detector
from osp_mission.dwell_peek import ExposureMotion
from osp_mission.marker_pair import printed_pattern_matches


def retry_original(ordinary, clahe, image, dictionary, *args, **kwargs):
    corners, ids = ordinary(image, dictionary, *args, **kwargs)
    if ids is not None:
        return corners, ids
    proposals, proposed_ids = ordinary(clahe.apply(image), dictionary)
    if proposed_ids is None:
        return corners, ids
    checked = [(quad, ident) for quad, ident in zip(proposals, proposed_ids)
               if printed_pattern_matches(image, quad, int(ident[0]), dictionary)]
    if not checked:
        return corners, ids
    return [quad for quad, _ in checked], np.array([ident for _, ident in checked])


class GuardDetector(detector.Detector):
    def __init__(self):
        super().__init__()
        self.motion = ExposureMotion()
        self.stop_signal = False
        self.stop_stamp = -math.inf
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
        self.create_subscription(Odometry, 'odom', self.odom, qos_profile_sensor_data)
        self.create_subscription(Bool, 'mission/guard_camera_stop', self.stopped, 5)

    def odom(self, msg):
        twist = msg.twist.twist
        self.motion.add(Time.from_msg(msg.header.stamp).nanoseconds/1e9,
                        math.hypot(twist.linear.x, twist.linear.y), twist.angular.z)

    def stopped(self, msg):
        self.stop_signal = msg.data
        self.stop_stamp = self.get_clock().now().nanoseconds/1e9

    def on_rgb(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds/1e9
        linear, omega = self.motion.at(stamp)
        stationary = abs(linear) <= .025 and abs(omega) <= .12
        if (not self.stop_signal or not -.4 <= stamp-self.stop_stamp <= .5
                or self.rate.fps > 6.5 or not stationary):
            return super().on_rgb(msg)
        # The stock node uses a single-threaded executor. Restore its symbol
        # immediately after returning from this frame's detector callback.
        original = detector.decode
        try:
            detector.decode = lambda *args, **kwargs: retry_original(original, self.clahe, *args, **kwargs)
            return super().on_rgb(msg)
        finally:
            detector.decode = original


def main(args=None):
    rclpy.init(args=args)
    node = GuardDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
