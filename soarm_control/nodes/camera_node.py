import time
from array import array
import json
from pathlib import Path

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
        self.declare_parameter('backend', 'v4l2')
        self.declare_parameter('serial', '')
        self.declare_parameter('orientation_file', '')
        self.declare_parameter('initial_flip', False)
        self.orientation_file = self.get_parameter('orientation_file').value
        self.flip = self.get_parameter('initial_flip').value
        self.capture = None
        self.pipeline = None
        fps = self.get_parameter('fps').value
        if fps <= 0 or min(self.get_parameter('width').value, self.get_parameter('height').value) <= 0:
            raise ValueError('fps, width and height must be positive')
        backend = self.get_parameter('backend').value
        if backend == 'realsense':
            import pyrealsense2 as rs
            self.pipeline = rs.pipeline()
            config = rs.config()
            serial = self.get_parameter('serial').value
            if serial:
                config.enable_device(serial)
            config.enable_stream(rs.stream.color, self.get_parameter('width').value,
                                 self.get_parameter('height').value, rs.format.bgr8, fps)
            self.pipeline.start(config)
        elif backend == 'v4l2':
            self.capture = cv2.VideoCapture(self.get_parameter('device').value, cv2.CAP_V4L2)
        else:
            raise ValueError('backend must be v4l2 or realsense')
        if self.capture is not None:
            for prop, name in [(cv2.CAP_PROP_FPS, 'fps'),
                               (cv2.CAP_PROP_FRAME_WIDTH, 'width'),
                               (cv2.CAP_PROP_FRAME_HEIGHT, 'height')]:
                self.capture.set(prop, self.get_parameter(name).value)
        self.publisher = self.create_publisher(Image, '/camera/wrist/image_raw', qos_profile_sensor_data)
        self.sensor_publisher = self.create_publisher(Image, '/camera/wrist/image_sensor_raw', qos_profile_sensor_data)
        self.orientation_status = self.create_publisher(String, '/camera/wrist/orientation', 10)
        self.create_timer(.2, self.read_orientation)
        self.errors = self.create_publisher(String, '/camera/error', 10)
        self.latest = None
        self.failed = False
        self.create_service(GetSnapshot, '~/get_snapshot', self.snapshot)
        self.create_timer(1 / (fps * (2 if self.pipeline is not None else 1)), self.read_frame)

    def read_orientation(self):
        if not self.orientation_file:
            self.orientation_status.publish(String(data=json.dumps(dict(
                fresh=True, mode='fixed', applied_rotation=180 if self.flip else 0))))
            return
        try:
            data = json.loads(Path(self.orientation_file).read_text())
            fresh = (data.get('ok') is True and isinstance(data.get('flip_180'), bool)
                     and 0 <= time.time() - data['stamp'] < .7)
            if fresh:
                self.flip = bool(data['flip_180'])
            data.update(fresh=fresh, applied_rotation=180 if self.flip else 0)
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
            data = dict(fresh=False, error=str(exc), applied_rotation=180 if self.flip else 0)
        self.orientation_status.publish(String(data=json.dumps(data)))

    def read_frame(self):
        try:
            if self.pipeline is not None:
                import numpy as np
                frames = self.pipeline.poll_for_frames()
                if not frames:
                    return
                color = frames.get_color_frame()
                ok = bool(color)
                frame = np.asanyarray(color.get_data()) if ok else None
            else:
                ok, frame = self.capture.read()
        except RuntimeError as exc:
            self.get_logger().error(str(exc))
            ok, frame = False, None
        if not ok:
            self.latest = None
            if not self.failed:
                self.errors.publish(String(data='wrist camera unavailable'))
            self.failed = True
            return
        self.failed = False
        stamp = self.get_clock().now().to_msg()
        if self.sensor_publisher.get_subscription_count():
            sensor = Image()
            sensor.header.stamp = stamp
            sensor.header.frame_id = 'wrist_camera_sensor_optical_frame'
            sensor.height, sensor.width = frame.shape[:2]
            sensor.encoding = 'bgr8'
            sensor.step = sensor.width * 3
            sensor.data = array('B', frame.tobytes())
            self.sensor_publisher.publish(sensor)
        if self.flip:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        self.latest = (time.monotonic(), stamp, frame)
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = 'wrist_camera_display_optical_frame'
        msg.height, msg.width = frame.shape[:2]
        msg.encoding = 'bgr8'
        msg.step = msg.width * 3
        msg.data = array('B', frame.tobytes())
        self.publisher.publish(msg)

    def snapshot(self, request, response):
        if self.latest is None or time.monotonic() - self.latest[0] > 1:
            response.status = 'camera_unavailable'
            return response
        _, stamp, frame = self.latest
        ok, jpeg = cv2.imencode('.jpg', frame)
        if ok:
            response.wrist.header.stamp = stamp
            response.wrist.header.frame_id = 'wrist_camera_display_optical_frame'
            response.wrist.format = 'jpeg'
            response.wrist.data = array('B', jpeg.tobytes())
        response.success = bool(ok)
        response.status = 'ok' if ok else 'encode_error'
        return response

    def destroy_node(self):
        if self.capture is not None:
            self.capture.release()
        if self.pipeline is not None:
            self.pipeline.stop()
        return super().destroy_node()


def main(args=None):
    run(CameraNode, args)
