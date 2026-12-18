"""Publish one unambiguous palm with metric depth. No camera or motor access."""

import cv2
import numpy as np
from message_filters import Subscriber, TimeSynchronizer
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from soarm_interfaces.msg import HandTarget

from ..utils.common import run
from ..utils.palm import PalmDetector, measure_palm


class HandDetectorNode(Node):
    def __init__(self):
        super().__init__('hand_detector')
        cv2.setNumThreads(2)
        self.model = PalmDetector(self.declare_parameter('model', '').value)
        self.targets = self.create_publisher(HandTarget, '/cv/hand_target', qos_profile_sensor_data)
        inputs = [
            Subscriber(self, kind, '/camera/wrist/' + name, qos_profile=qos_profile_sensor_data)
            for name, kind in [('image_raw', Image), ('depth_aligned', Image), ('camera_info', CameraInfo)]
        ]
        self.sync = TimeSynchronizer(inputs, 5)
        self.sync.registerCallback(self.detect)

    def detect(self, image, depth, info):
        msg = HandTarget(status='invalid_frame')
        msg.header = info.header
        msg.flipped = image.header.frame_id == 'wrist_camera_display_rot180_optical_frame'
        h, w = image.height, image.width
        age = self.get_clock().now().nanoseconds / 1e9 - info.header.stamp.sec - info.header.stamp.nanosec / 1e9
        if not (
            0 <= age < 0.2
            and info.header.frame_id == 'wrist_camera_sensor_optical_frame'
            and image.step == 3 * w
            and depth.step == 4 * w
            and image.encoding == 'bgr8'
            and depth.encoding == '32FC1'
            and depth.header.frame_id == image.header.frame_id
            and image.header.frame_id
            in ('wrist_camera_display_rot0_optical_frame', 'wrist_camera_display_rot180_optical_frame')
            and (w, h) == (depth.width, depth.height) == (info.width, info.height)
            and w
            and h
            and len(image.data) == w * h * 3
            and len(depth.data) == w * h * 4
            and not depth.is_bigendian
            and info.k[0] > 0
            and info.k[4] > 0
        ):
            self.targets.publish(msg)
            return
        try:
            frame = np.frombuffer(image.data, np.uint8).reshape(h, w, 3)
            palms = self.model.detect(frame)
            msg.status = 'multiple' if palms else 'absent'
            if len(palms) == 1:
                box, msg.confidence, landmarks = palms[0]
                msg.box = (box / [w, h, w, h]).tolist()
                msg.status, point = measure_palm(
                    box, np.frombuffer(depth.data, '<f4').reshape(h, w), info.k, msg.flipped
                )
                if point:
                    msg.xyz = list(point)
                    msg.status = self.model.pose_status(frame, landmarks) if msg.confidence >= 0.8 else 'uncertain'
                    msg.valid = msg.status == 'ok'
        except (ValueError, cv2.error, IndexError) as exc:
            msg.valid, msg.status = False, 'invalid_frame'
            self.get_logger().warning(str(exc), throttle_duration_sec=5)
        self.targets.publish(msg)


def main(args=None):
    run(HandDetectorNode, args)
