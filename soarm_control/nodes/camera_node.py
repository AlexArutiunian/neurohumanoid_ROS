import json
import time
from array import array
from pathlib import Path

import cv2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String

from soarm_interfaces.srv import GetSnapshot

from ..utils.common import run


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera')
        for name, value in dict(
            device='/dev/video0',
            fps=30,
            width=640,
            height=480,
            backend='v4l2',
            serial='',
            orientation_file='',
            initial_flip=False,
            reconnect_delay=2.0,
            frame_timeout=1.0,
        ).items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        if (
            min(
                self.p('fps'),
                self.p('width'),
                self.p('height'),
                self.p('reconnect_delay'),
                self.p('frame_timeout'),
            )
            <= 0
        ):
            raise ValueError('Camera profile and timeouts must be positive')
        if self.p('backend') not in ('v4l2', 'realsense'):
            raise ValueError('backend must be v4l2 or realsense')
        self.tracking_width = self.declare_parameter('tracking_width', 0).value
        if not 0 <= self.tracking_width <= self.p('width'):
            raise ValueError('Invalid tracking_width')
        self.depth_enabled = self.declare_parameter('hand_depth', False).value
        self.depth_pub = self.create_publisher(Image, '/camera/wrist/depth_aligned', qos_profile_sensor_data)
        self.align = None
        self.last_depth = 0.0
        self.orientation_file = self.p('orientation_file')
        self.flip = self.p('initial_flip')
        self.serial = self.p('serial')
        self.capture = self.pipeline = self.intrinsics = None
        self.latest = None
        self.failed = False
        self.last_frame = 0
        self.next_connect = 0
        self.publisher = self.create_publisher(Image, '/camera/wrist/image_raw', qos_profile_sensor_data)
        self.preview = self.create_publisher(
            CompressedImage, '/camera/wrist/preview/compressed', qos_profile_sensor_data
        )
        self.sensor_publisher = self.create_publisher(
            Image, '/camera/wrist/image_sensor_raw', qos_profile_sensor_data
        )
        self.camera_info = self.create_publisher(CameraInfo, '/camera/wrist/camera_info', qos_profile_sensor_data)
        self.orientation_status = self.create_publisher(String, '/camera/wrist/orientation', 10)
        self.errors = self.create_publisher(String, '/camera/error', 10)
        self.create_service(GetSnapshot, '~/get_snapshot', self.snapshot)
        self.create_timer(0.2, self.read_orientation)
        self.create_timer(1 / (self.p('fps') * 2), self.read_frame)

    def disconnect(self):
        self.latest = None
        if self.pipeline is not None:
            try:
                self.pipeline.stop()
            except RuntimeError:
                pass
        if self.capture is not None:
            self.capture.release()
        self.pipeline = self.capture = self.intrinsics = None

    def unavailable(self, reason):
        self.disconnect()
        self.next_connect = time.monotonic() + self.p('reconnect_delay')
        self.failed = True
        self.errors.publish(String(data=reason))
        self.get_logger().warning(reason + '; reconnect scheduled')

    def connect(self):
        if self.p('backend') == 'realsense':
            import pyrealsense2 as rs

            # Pin the first unique device so reconnect cannot select another camera.
            if not self.serial:
                devices = list(rs.context().query_devices())
                if len(devices) != 1:
                    raise RuntimeError('Specify serial, or connect exactly one RealSense')
                self.serial = devices[0].get_info(rs.camera_info.serial_number)
            self.pipeline = rs.pipeline()
            config = rs.config()
            config.enable_device(self.serial)
            config.enable_stream(rs.stream.color, self.p('width'), self.p('height'), rs.format.bgr8, self.p('fps'))
            self.align = None
            if self.depth_enabled:
                config.enable_stream(rs.stream.depth, 848, 480, rs.format.z16, self.p('fps'))
            try:
                profile = self.pipeline.start(config)
            except RuntimeError:
                if not self.depth_enabled:
                    raise
                self.get_logger().warning('Depth unavailable, using RGB only until reconnect')
                config.disable_stream(rs.stream.depth)
                self.pipeline = rs.pipeline()
                profile = self.pipeline.start(config)
            if self.depth_enabled and any(s.stream_type() == rs.stream.depth for s in profile.get_streams()):
                self.align = rs.align(rs.stream.color)
            self.intrinsics = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        else:
            self.capture = cv2.VideoCapture(self.p('device'), cv2.CAP_V4L2)
            if not self.capture.isOpened():
                raise RuntimeError('V4L2 camera unavailable')
            for prop, name in [
                (cv2.CAP_PROP_FPS, 'fps'),
                (cv2.CAP_PROP_FRAME_WIDTH, 'width'),
                (cv2.CAP_PROP_FRAME_HEIGHT, 'height'),
            ]:
                self.capture.set(prop, self.p(name))
        self.last_frame = time.monotonic()
        self.get_logger().info('Camera connected')

    def read_orientation(self):
        if not self.orientation_file:
            self.orientation_status.publish(
                String(data=json.dumps(dict(fresh=True, mode='fixed', applied_rotation=180 if self.flip else 0)))
            )
            return
        try:
            data = json.loads(Path(self.orientation_file).read_text())
            fresh = (
                data.get('ok') is True
                and isinstance(data.get('flip_180'), bool)
                and 0 <= time.time() - data['stamp'] < 0.7
            )
            if fresh:
                self.flip = data['flip_180']
            data.update(fresh=fresh, applied_rotation=180 if self.flip else 0)
        except (OSError, ValueError, KeyError, TypeError, AttributeError) as exc:
            data = dict(fresh=False, error=str(exc), applied_rotation=180 if self.flip else 0)
        self.orientation_status.publish(String(data=json.dumps(data)))

    def image_message(self, frame, stamp, frame_id):
        msg = Image()
        msg.header.stamp, msg.header.frame_id = stamp, frame_id
        msg.height, msg.width = frame.shape[:2]
        msg.encoding, msg.step = 'bgr8', msg.width * 3
        msg.data = array('B', frame.tobytes())
        return msg

    def read_frame(self):
        if self.pipeline is None and self.capture is None:
            if time.monotonic() >= self.next_connect:
                try:
                    self.connect()
                except Exception as exc:
                    self.unavailable(str(exc))
            return
        try:
            if self.pipeline is not None:
                import numpy as np

                frames = self.pipeline.poll_for_frames()
                color = frames.get_color_frame() if frames else None
                if not color:
                    if time.monotonic() - self.last_frame > self.p('frame_timeout'):
                        self.unavailable('No RealSense color frames')
                    return
                frame = np.asanyarray(color.get_data())
            else:
                ok, frame = self.capture.read()
                if not ok:
                    raise RuntimeError('No V4L2 frames')
        except Exception as exc:
            self.unavailable(str(exc))
            return
        self.last_frame = time.monotonic()
        if self.failed:
            self.get_logger().info('Camera stream recovered')
        self.failed = False
        stamp = self.get_clock().now().to_msg()
        self.publish_frame(frame, stamp)
        if self.align and self.depth_pub.get_subscription_count() and self.last_frame - self.last_depth >= 0.085:
            try:
                raw = frames.get_depth_frame()
                if not raw or raw.get_frame_timestamp_domain() != color.get_frame_timestamp_domain():
                    return
                if abs(raw.get_timestamp() - color.get_timestamp()) > 22:
                    return
                aligned = self.align.process(frames).get_depth_frame()
                if not aligned:
                    return
                h, w = self.latest[2].shape[:2]
                depth = cv2.resize(
                    np.asanyarray(aligned.get_data()), (w, h), interpolation=cv2.INTER_NEAREST_EXACT
                )
                if self.flip:
                    depth = cv2.rotate(depth, cv2.ROTATE_180)
                msg = Image(width=w, height=h, encoding='32FC1', step=w * 4)
                msg.header.stamp, msg.header.frame_id = stamp, self.latest[3]
                msg.data = array('B', (depth.astype('<f4') * raw.get_units()).tobytes())
                self.depth_pub.publish(msg)
                self.last_depth = self.last_frame
            except (RuntimeError, cv2.error) as exc:
                self.get_logger().warning(f'Depth skipped: {exc}', throttle_duration_sec=5)

    def publish_frame(self, full, stamp):
        frame = full
        if self.tracking_width and self.tracking_width < full.shape[1]:
            height = round(full.shape[0] * self.tracking_width / full.shape[1])
            frame = cv2.resize(full, (self.tracking_width, height), interpolation=cv2.INTER_AREA)
        if self.intrinsics is not None:
            intr = self.intrinsics
            info = CameraInfo()
            info.header.stamp, info.header.frame_id = stamp, 'wrist_camera_sensor_optical_frame'
            info.height, info.width = frame.shape[:2]
            # OpenCV resize maps pixel centres, including the half-pixel offset.
            sx, sy = info.width / intr.width, info.height / intr.height
            fx, fy = intr.fx * sx, intr.fy * sy
            cx, cy = (intr.ppx + 0.5) * sx - 0.5, (intr.ppy + 0.5) * sy - 0.5
            info.distortion_model, info.d = 'plumb_bob', list(intr.coeffs)
            info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            self.camera_info.publish(info)
        if self.sensor_publisher.get_subscription_count():
            self.sensor_publisher.publish(self.image_message(frame, stamp, 'wrist_camera_sensor_optical_frame'))
        if self.flip:
            frame = cv2.rotate(frame, cv2.ROTATE_180)
        frame_id = (
            'wrist_camera_display_rot180_optical_frame' if self.flip else 'wrist_camera_display_rot0_optical_frame'
        )
        self.latest = (time.monotonic(), stamp, frame, frame_id)
        self.publisher.publish(self.image_message(frame, stamp, frame_id))
        if self.preview.get_subscription_count():
            display = cv2.rotate(full, cv2.ROTATE_180) if self.flip else full
            ok, jpeg = cv2.imencode('.jpg', display, [cv2.IMWRITE_JPEG_QUALITY, 80])
            if ok:
                msg = CompressedImage()
                msg.header.stamp, msg.header.frame_id = stamp, frame_id
                msg.format, msg.data = 'jpeg', array('B', jpeg.tobytes())
                self.preview.publish(msg)

    def snapshot(self, request, response):
        if self.latest is None or time.monotonic() - self.latest[0] > self.p('frame_timeout'):
            response.status = 'camera_unavailable'
            return response
        _, stamp, frame, frame_id = self.latest
        ok, jpeg = cv2.imencode('.jpg', frame)
        if ok:
            response.wrist.header.stamp, response.wrist.header.frame_id = stamp, frame_id
            response.wrist.format, response.wrist.data = 'jpeg', array('B', jpeg.tobytes())
        response.success, response.status = bool(ok), 'ok' if ok else 'encode_error'
        return response

    def destroy_node(self):
        self.disconnect()
        return super().destroy_node()


def main(args=None):
    run(CameraNode, args)
