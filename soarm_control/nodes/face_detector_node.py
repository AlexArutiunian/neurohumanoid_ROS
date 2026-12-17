"""YuNet face detections on the displayed image. No motor commands."""

import json
import time
from array import array
from pathlib import Path

import cv2
import numpy as np
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

from soarm_interfaces.msg import FaceTarget

from ..utils.common import run
from ..utils.face_identity import FaceGallery


class FaceDetectorNode(Node):
    def __init__(self):
        super().__init__('face_detector')
        self.declare_parameter('model', '')
        self.declare_parameter('score_threshold', 0.8)
        self.declare_parameter('min_face_px', 30)
        self.declare_parameter('max_fps', 10.0)
        self.declare_parameter('max_frame_age', 0.5)
        model = Path(self.get_parameter('model').value).expanduser()
        if not model.is_file():
            raise ValueError('Set model to a local YuNet ONNX file compatible with installed OpenCV')
        threshold = self.get_parameter('score_threshold').value
        fps = self.get_parameter('max_fps').value
        self.min_face_px = self.get_parameter('min_face_px').value
        self.max_age = self.get_parameter('max_frame_age').value
        if not 0 < threshold <= 1 or fps <= 0 or self.min_face_px <= 0 or self.max_age <= 0:
            raise ValueError('Invalid detector thresholds or rate')
        self.interval = 1 / fps
        self.detector = cv2.FaceDetectorYN.create(str(model), '', (640, 480), threshold, 0.3, 5000)
        gallery = self.declare_parameter('face_gallery', '').value
        self.gallery = None
        if gallery:
            try:
                self.gallery = FaceGallery(gallery)
                cv2.setNumThreads(2)
                self.get_logger().info(f'Local face labels enabled ({len(self.gallery.names)} references)')
            except (ImportError, OSError, ValueError, KeyError, cv2.error) as exc:
                self.get_logger().warning(f'Face labels disabled: {exc}')
        self.preview = self.create_publisher(Image, '/cv/face_preview', qos_profile_sensor_data)
        self.center = self.create_publisher(PointStamped, '/cv/face_center', qos_profile_sensor_data)
        self.status = self.create_publisher(String, '/cv/face_status', 10)
        self.target_publisher = self.create_publisher(FaceTarget, '/cv/face_target', qos_profile_sensor_data)
        self.orientation = dict(fresh=False)
        self.orientation_received = 0
        self.last = 0
        self.create_subscription(String, '/camera/wrist/orientation', self.on_orientation, 10)
        self.create_subscription(Image, '/camera/wrist/image_raw', self.on_frame, qos_profile_sensor_data)

    def on_orientation(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                raise ValueError('Expected JSON object')
            self.orientation = data
            self.orientation_received = time.monotonic()
        except (ValueError, TypeError):
            self.orientation = dict(fresh=False)

    def on_frame(self, msg):
        now = time.monotonic()
        if now - self.last < self.interval:
            return
        self.last = now
        age = (
            self.get_clock().now().nanoseconds - (msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec)
        ) / 1e9
        if (
            msg.encoding != 'bgr8'
            or not 0 <= age < self.max_age
            or not msg.width
            or not msg.height
            or msg.step < msg.width * 3
            or len(msg.data) != msg.height * msg.step
        ):
            return
        orientation_fresh = self.orientation.get('fresh') is True and now - self.orientation_received < 0.7
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        frame = frame[:, : msg.width * 3].reshape(msg.height, msg.width, 3).copy()
        self.detector.setInputSize((msg.width, msg.height))
        _, faces = self.detector.detect(frame)
        faces = [] if faces is None else [f for f in faces if min(f[2], f[3]) >= self.min_face_px]
        target = max(faces, key=lambda f: f[2] * f[3]) if len(faces) else None
        target_msg = FaceTarget()
        target_msg.header.stamp = msg.header.stamp
        target_msg.header.frame_id = 'wrist_camera_sensor_optical_frame'
        target_msg.image_width, target_msg.image_height = msg.width, msg.height
        known_rotation = msg.header.frame_id in (
            'wrist_camera_display_rot0_optical_frame',
            'wrist_camera_display_rot180_optical_frame',
        )
        target_msg.sensor_fault = not (orientation_fresh and known_rotation)
        if target is not None and not target_msg.sensor_fault:
            sx, sy = float(target[0] + target[2] / 2), float(target[1] + target[3] / 2)
            if msg.header.frame_id == 'wrist_camera_display_rot180_optical_frame':
                sx, sy = msg.width - 1 - sx, msg.height - 1 - sy
            target_msg.sensor_x, target_msg.sensor_y = sx, sy
            target_msg.confidence = float(target[14])
            target_msg.valid = 0 <= sx < msg.width and 0 <= sy < msg.height
        self.target_publisher.publish(target_msg)
        # Score the original display image before drawing markers or other faces.
        identities = {}
        if self.gallery and faces:
            try:
                for face in sorted(faces, key=lambda row: row[2] * row[3], reverse=True)[:3]:
                    identities[id(face)] = self.gallery.identify(frame, face)
            except (ValueError, cv2.error) as exc:
                self.get_logger().warning(f'Face recognition failed: {exc}', throttle_duration_sec=10)
        details = []
        center = ((msg.width - 1) // 2, (msg.height - 1) // 2)
        cv2.drawMarker(frame, center, (255, 255, 255), cv2.MARKER_CROSS, 18, 1)
        for face in faces:
            x, y, w, h = map(int, face[:4])
            selected = face is target
            color = (0, 255, 0) if selected else (0, 190, 255)
            cv2.rectangle(frame, (x, y), (x + w, y + h), color, 2)
            cx, cy = float(face[0] + face[2] / 2), float(face[1] + face[3] / 2)
            cv2.circle(frame, (round(cx), round(cy)), 5, color, -1)
            if not self.gallery:
                cv2.putText(
                    frame,
                    f'FACE {float(face[14]):.2f}',
                    (x, max(20, y - 8)),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    color,
                    2,
                )
            details.append(
                dict(
                    bbox=[x, y, w, h],
                    confidence=float(face[14]),
                    selected=selected,
                    center=[cx / msg.width, cy / msg.height],
                )
            )
            if self.gallery:
                details[-1]['identity'] = identities.get(id(face))
            if selected and target_msg.valid:
                point = PointStamped()
                point.header = msg.header
                point.point.x, point.point.y = cx / msg.width, cy / msg.height
                self.center.publish(point)
        label = f'ROTATION {self.orientation.get("applied_rotation", "?")} | FACES {len(faces)}'
        if not orientation_fresh:
            label += ' | ORIENTATION STALE'
        cv2.putText(frame, label, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (0, 255, 255), 2)
        annotated = Image()
        annotated.header = msg.header
        annotated.height, annotated.width = frame.shape[:2]
        annotated.encoding = 'bgr8'
        annotated.step = msg.width * 3
        annotated.data = array('B', frame.tobytes())
        self.preview.publish(annotated)
        status = dict(
            faces=details,
            orientation={**self.orientation, 'fresh': orientation_fresh},
            width=msg.width,
            height=msg.height,
            frame_id=msg.header.frame_id,
            stamp=msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9,
        )
        self.status.publish(String(data=json.dumps(status)))


def main(args=None):
    run(FaceDetectorNode, args)
