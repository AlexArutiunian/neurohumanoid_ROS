#!/usr/bin/env python3
"""Read the wrist ROS topic and serve a fresh JPEG; never opens the camera."""

import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


class Preview(Node):
    def __init__(self):
        super().__init__('wrist_preview')
        self.lock = threading.Lock()
        self.jpeg = b''
        self.updated = 0
        self.count = 0
        self.started = time.monotonic()
        self.declare_parameter('topic', '/camera/wrist/image_raw')
        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('port', 8090)
        self.create_subscription(Image, self.get_parameter('topic').value, self.frame, qos_profile_sensor_data)
        self.detection = {}
        self.create_subscription(String, '/cv/face_status', self.on_status, 10)

    def on_status(self, msg):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.detection = data
        except ValueError:
            pass

    def frame(self, msg):
        age = self.get_clock().now().nanoseconds / 1e9 - msg.header.stamp.sec - msg.header.stamp.nanosec / 1e9
        if (
            msg.encoding != 'bgr8'
            or not 0 <= age < 1
            or not msg.width
            or not msg.height
            or msg.step < msg.width * 3
            or len(msg.data) != msg.height * msg.step
        ):
            return
        frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        frame = frame[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if ok:
            with self.lock:
                self.jpeg = jpeg.tobytes()
                self.updated = time.monotonic() - age
                self.count += 1


def main():
    rclpy.init()
    node = Preview()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            path = self.path.split('?')[0]
            if path == '/':
                data = (
                    '<!doctype html><meta charset="utf-8"><title>Wrist camera</title>'
                    '<style>body{background:#151515;color:white;font:18px sans-serif}'
                    'img{max-width:95vw;max-height:85vh}</style>'
                    '<p>Камера на запястье · ROS 2</p><img id="v">'
                    '<script>const v=document.getElementById("v");'
                    'function next(){v.src="/snapshot.jpg?t="+Date.now()}'
                    'v.onload=()=>setTimeout(next,80);'
                    'v.onerror=()=>setTimeout(next,500);next()</script>'
                ).encode()
                mime = 'text/html; charset=utf-8'
            elif path in ('/snapshot.jpg', '/status'):
                with node.lock:
                    age = time.monotonic() - node.updated if node.updated else None
                    fresh = age is not None and age < 1
                    data = node.jpeg
                    status = dict(
                        fresh=fresh,
                        age_seconds=age,
                        frames=node.count,
                        average_fps=node.count / (time.monotonic() - node.started),
                        detection=node.detection,
                    )
                if path == '/status':
                    data, mime = json.dumps(status).encode(), 'application/json'
                elif not fresh:
                    self.send_error(503, 'No fresh camera frame')
                    return
                else:
                    mime = 'image/jpeg'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
            self.send_header('X-Frame-Options', 'DENY')
            self.end_headers()
            try:
                self.wfile.write(data)
            except (BrokenPipeError, ConnectionResetError):
                pass

    server = ThreadingHTTPServer((node.get_parameter('host').value, node.get_parameter('port').value), Handler)
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        server.server_close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
