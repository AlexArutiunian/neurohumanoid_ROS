import time
from threading import Event, Lock, Thread

import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, CameraInfo, CompressedImage
from std_msgs.msg import String

from g1_interfaces.srv import GetSnapshot
from ..utils.common import run


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera')
        defaults = {
            'front_device': '/dev/v4l/by-path/platform-3610000.xhci-usb-0:2.3.2:1.0-video-index0',
            'down_serial': '253243061906',
            'front_width': 640,
            'front_height': 480,
            'down_width': 640,
            'down_height': 480,
            'depth_width': 640,
            'depth_height': 480,
            'fps': 30,
            'front_enabled': True,
            'down_enabled': True,
            'max_age_sec': 1.0,
        }
        self.config = {}
        for name, value in defaults.items():
            self.config[name] = self.declare_parameter(name, value).value

        self.lock = Lock()
        self.stop = Event()
        self.latest = {}
        self.errors = {}
        self.reported_errors = {}
        self.published = {}

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.front_pub = self.create_publisher(Image, '/camera/front/image_raw', qos)
        self.down_pub = self.create_publisher(Image, '/camera/down/image_raw', qos)
        self.depth_pub = self.create_publisher(Image, '/camera/down/depth/image_raw', qos)
        self.info_pub = self.create_publisher(CameraInfo, '/camera/down/camera_info', qos)
        self.error_pub = self.create_publisher(String, '/camera/error', 10)
        self.create_service(GetSnapshot, '/camera/get_snapshot', self.snapshot)
        self.create_timer(1 / self.config['fps'], self.publish_frames)

        self.workers = []
        for view, capture in [('front', self.capture_front), ('down', self.capture_down)]:
            if self.config[view + '_enabled']:
                worker = Thread(target=self.capture_loop, args=(view, capture), daemon=True)
                worker.start()
                self.workers.append(worker)

    def store(self, view, rgb, depth=None, intrinsics=None):
        # один свежий кадр на камеру, без очереди
        frame = (time.monotonic(), time.time_ns(), rgb, depth, intrinsics)
        with self.lock:
            self.latest[view] = frame
            self.errors.pop(view, None)

    def capture_loop(self, view, capture):
        while not self.stop.is_set():
            try:
                capture()
            except Exception as exc:
                with self.lock:
                    self.latest.pop(view, None)
                    self.errors[view] = str(exc)
                self.stop.wait(1.0)

    def capture_front(self):
        # физический USB-порт и MJPEG из проекта Сергея
        cap = cv2.VideoCapture(self.config['front_device'], cv2.CAP_V4L2)
        try:
            if not cap.isOpened():
                raise RuntimeError('cannot open front camera')
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.config['front_width'])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.config['front_height'])
            cap.set(cv2.CAP_PROP_FPS, self.config['fps'])
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

            while not self.stop.is_set():
                ok, rgb = cap.read()
                if not ok or rgb is None:
                    raise RuntimeError('front camera read failed')
                self.store('front', rgb)
        finally:
            cap.release()

    def capture_down(self):
        # прямой захват и выравнивание глубины из neurohumanoid_sensors/cv-sorter
        import pyrealsense2 as rs

        pipeline = rs.pipeline()
        config = rs.config()
        if self.config['down_serial']:
            config.enable_device(self.config['down_serial'])
        fps = self.config['fps']
        config.enable_stream(rs.stream.color, self.config['down_width'],
                             self.config['down_height'], rs.format.bgr8, fps)
        config.enable_stream(rs.stream.depth, self.config['depth_width'],
                             self.config['depth_height'], rs.format.z16, fps)
        profile = pipeline.start(config)
        try:
            align = rs.align(rs.stream.color)
            sensor = profile.get_device().first_depth_sensor()
            scale = sensor.get_depth_scale()
            if sensor.supports(rs.option.emitter_enabled):
                sensor.set_option(rs.option.emitter_enabled, 1)
            for _ in range(20):
                if self.stop.is_set():
                    return
                pipeline.wait_for_frames(timeout_ms=3000)

            while not self.stop.is_set():
                frames = align.process(pipeline.wait_for_frames(timeout_ms=3000))
                color = frames.get_color_frame()
                depth = frames.get_depth_frame()
                if not color or not depth:
                    continue
                rgb = np.asanyarray(color.get_data()).copy()
                raw_depth = np.asanyarray(depth.get_data())
                # 16UC1 в ROS означает глубину в миллиметрах, 0 - нет измерения
                depth_mm = np.clip(np.rint(raw_depth * scale * 1000), 0, 65535).astype('<u2')
                intr = color.profile.as_video_stream_profile().get_intrinsics()
                self.store('down', rgb, depth_mm, intr)
        finally:
            pipeline.stop()

    def header(self, message, view, stamp_ns):
        message.header.frame_id = 'camera_' + view + '_optical_frame'
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(stamp_ns, 10**9)

    def image_message(self, view, stamp_ns, array, encoding):
        msg = Image()
        self.header(msg, view, stamp_ns)
        msg.height, msg.width = array.shape[:2]
        msg.encoding = encoding
        msg.is_bigendian = 0
        msg.step = array.nbytes // msg.height
        msg.data = array.tobytes()
        return msg

    def camera_info(self, stamp_ns, intr):
        msg = CameraInfo()
        self.header(msg, 'down', stamp_ns)
        msg.width, msg.height = intr.width, intr.height
        msg.k = [intr.fx, 0., intr.ppx, 0., intr.fy, intr.ppy, 0., 0., 1.]
        msg.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
        msg.p = [intr.fx, 0., intr.ppx, 0., 0., intr.fy, intr.ppy, 0., 0., 0., 1., 0.]
        model = str(intr.model).split('.')[-1]
        msg.distortion_model = {'brown_conrady': 'plumb_bob',
                                'none': 'plumb_bob'}.get(model, model)
        msg.d = [float(v) for v in intr.coeffs]
        return msg

    def fresh_frames(self):
        now = time.monotonic()
        with self.lock:
            return {view: frame for view, frame in self.latest.items()
                    if now - frame[0] <= self.config['max_age_sec']}

    def publish_frames(self):
        for view, frame in self.fresh_frames().items():
            if self.published.get(view) is frame:
                continue
            _, stamp, rgb, depth, intr = frame
            msg = self.image_message(view, stamp, rgb, 'bgr8')
            if view == 'front':
                self.front_pub.publish(msg)
            else:
                self.down_pub.publish(msg)
                self.depth_pub.publish(self.image_message(view, stamp, depth, '16UC1'))
                self.info_pub.publish(self.camera_info(stamp, intr))
            self.published[view] = frame

        with self.lock:
            errors = self.errors.copy()
        for view, message in errors.items():
            if self.reported_errors.get(view) != message:
                self.error_pub.publish(String(data=view + ': ' + message))
                self.get_logger().error(view + ': ' + message)
        self.reported_errors = errors

    def snapshot(self, request, response):
        if request.view not in ('front', 'down', 'both'):
            response.status = 'invalid_view'
            return response

        views = ('front', 'down') if request.view == 'both' else (request.view,)
        frames = self.fresh_frames()
        count = 0
        for view in views:
            if view not in frames:
                continue
            _, stamp, rgb, _, _ = frames[view]
            ok, jpeg = cv2.imencode('.jpg', rgb, [cv2.IMWRITE_JPEG_QUALITY, 90])
            if not ok:
                continue
            msg = CompressedImage()
            self.header(msg, view, stamp)
            msg.format = 'jpeg'
            msg.data = jpeg.tobytes()
            setattr(response, view, msg)
            count += 1
        response.success = count > 0
        response.status = 'ok' if count == len(views) else 'partial' if count else 'camera_unavailable'
        return response

    def destroy_node(self):
        self.stop.set()
        for worker in self.workers:
            worker.join(timeout=3.5)
        return super().destroy_node()


def main(args=None):
    run(CameraNode, args)
