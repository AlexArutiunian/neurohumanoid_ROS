import time

import cv2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from soarm_interfaces.srv import GetSnapshot
from ..utils.common import run


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera')
        self.declare_parameter('device', '/dev/video0')
        self.declare_parameter('fps', 30)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 480)
        self.capture = cv2.VideoCapture(self.get_parameter('device').value, cv2.CAP_V4L2)
        for prop, name in [(cv2.CAP_PROP_FPS, 'fps'),
                           (cv2.CAP_PROP_FRAME_WIDTH, 'width'),
                           (cv2.CAP_PROP_FRAME_HEIGHT, 'height')]:
            self.capture.set(prop, self.get_parameter(name).value)
        self.publisher = self.create_publisher(Image, '/camera/wrist/image_raw', qos_profile_sensor_data)
        self.errors = self.create_publisher(String, '/camera/error', 10)
        self.latest = None
        self.failed = False
        self.create_service(GetSnapshot, '~/get_snapshot', self.snapshot)
        self.create_timer(1 / self.get_parameter('fps').value, self.read_frame)

    def read_frame(self):
        ok, frame = self.capture.read()
        if not ok:
            self.latest = None
            if not self.failed:
                self.errors.publish(String(data='wrist camera unavailable'))
            self.failed = True
            return
        self.failed = False
        stamp = self.get_clock().now().to_msg()
        self.latest = (time.monotonic(), stamp, frame)
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = 'wrist_camera_optical_frame'
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        msg.data = frame.tobytes()
        self.publisher.publish(msg)

    def snapshot(self, request, response):
        if self.latest is None or time.monotonic() - self.latest[0] > 1:
            response.status = 'camera_unavailable'
            return response
        _, stamp, frame = self.latest
        ok, jpeg = cv2.imencode('.jpg', frame)
        if ok:
            response.wrist.header.stamp = stamp
            response.wrist.header.frame_id = 'wrist_camera_optical_frame'
            response.wrist.format = 'jpeg'
            response.wrist.data = jpeg.tobytes()
        response.success = bool(ok)
        response.status = 'ok' if ok else 'encode_error'
        return response

    def destroy_node(self):
        self.capture.release()
        return super().destroy_node()


def main(args=None):
    run(CameraNode, args)
