#!/usr/bin/env python3
"""Read the wrist ROS topic and serve a fresh JPEG; never opens the camera."""

import json
import select
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from soarm_interfaces.msg import HandTarget


class Preview(Node):
    def __init__(self):
        super().__init__('wrist_preview')
        self.lock = threading.Condition()
        self.frame_id = None
        self.jpeg = b''
        self.updated = 0
        self.count = 0
        self.started = time.monotonic()
        self.declare_parameter('topic', '/camera/wrist/image_raw')
        self.declare_parameter('host', '127.0.0.1')
        self.declare_parameter('port', 8090)
        topic = self.get_parameter('topic').value
        self.compressed = topic.endswith('/compressed')
        self.overlay = self.compressed or topic == '/camera/wrist/image_raw'
        kind = CompressedImage if self.compressed else Image
        self.create_subscription(kind, topic, self.frame, qos_profile_sensor_data)
        self.detection = {}
        self.hand = None
        self.motion = {}
        self.create_subscription(HandTarget, '/cv/hand_target', self.on_hand, qos_profile_sensor_data)
        self.create_subscription(String, '/cv/face_status', self.on_status, 10)
        self.create_subscription(String, '/loco/status', self.on_motion, qos_profile_sensor_data)

    def on_motion(self, msg):
        try:
            state = json.loads(msg.data)
            if isinstance(state, dict):
                self.motion = state
        except ValueError:
            pass

    def on_hand(self, msg):
        with self.lock:
            self.hand = msg

    def on_status(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            with self.lock:
                self.detection = data
        except ValueError:
            pass

    def frame(self, msg):
        age = self.get_clock().now().nanoseconds / 1e9 - msg.header.stamp.sec - msg.header.stamp.nanosec / 1e9
        if not 0 <= age < 1:
            return
        if self.compressed:
            if msg.format != 'jpeg' or not msg.data:
                return
            data = bytes(msg.data)
        else:
            if (
                msg.encoding != 'bgr8'
                or not msg.width
                or not msg.height
                or msg.step < msg.width * 3
                or len(msg.data) != msg.height * msg.step
            ):
                return
            frame = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
            frame = frame[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
            ok, jpeg = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 85])
            if not ok:
                return
            data = jpeg.tobytes()
        with self.lock:
            self.jpeg = data
            self.frame_id = msg.header.frame_id
            self.updated = time.monotonic() - age
            self.count += 1
            self.lock.notify_all()

    def status(self):
        with self.lock:
            age = time.monotonic() - self.updated if self.updated else None
            fresh = age is not None and age < 1
            detection = self.detection
            if self.overlay and (
                not fresh
                or detection.get('frame_id') != self.frame_id
                or not 0 <= self.get_clock().now().nanoseconds / 1e9 - detection.get('stamp', 0) < 0.6
            ):
                detection = {}
            hand = None
            m = self.hand
            if m and fresh and self.frame_id == f'wrist_camera_display_rot{180 if m.flipped else 0}_optical_frame':
                age_hand = (
                    self.get_clock().now().nanoseconds / 1e9 - m.header.stamp.sec - m.header.stamp.nanosec / 1e9
                )
                if 0 <= age_hand < 0.4 and m.box[2] > 0:
                    hand = dict(box=m.box.tolist(), z=float(m.xyz[2]), status=m.status, valid=m.valid)
            state = self.motion
            stamp = state.get('stamp')
            mode = (
                state.get('mode') if isinstance(stamp, (int, float)) and 0 <= time.time() - stamp < 0.6 else None
            )
            return dict(
                mode=mode,
                hand=hand,
                fresh=fresh,
                age_seconds=age,
                frames=self.count,
                detection=detection,
                average_fps=self.count / (time.monotonic() - self.started),
            ), self.jpeg


PAGE = """<!doctype html><meta charset="utf-8"><title>Камера на запястье</title>
<style>body{background:#151515;color:white;font:18px sans-serif;text-align:center}
main{position:relative;display:inline-block}img{display:block;max-width:98vw;max-height:88vh}
canvas{position:absolute;inset:0;width:100%;height:100%;pointer-events:none}</style>
<p id="title">Камера на запястье · ROS 2</p>
<main><img id="video" src="/stream.mjpg" alt="Подключение камеры…"><canvas id="boxes"></canvas></main>
<script>
const video = document.querySelector('#video'), boxes = document.querySelector('#boxes');
let retry;
function reconnect() {
  clearTimeout(retry);
  retry = setTimeout(() => video.src='/stream.mjpg?t='+Date.now(), 500);
}
video.onerror = reconnect;
</script>"""

OVERLAY = """<script>
const ctx = boxes.getContext('2d');
const clear = () => ctx.clearRect(0,0,boxes.width,boxes.height);
let expiry;
async function update() {
  try {
    const {fresh, detection:d, hand, mode} = await (await fetch('/status', {cache:'no-store', signal:AbortSignal.timeout(1500)})).json();
    video.style.visibility = fresh ? 'visible' : 'hidden';
    const prompts = {
      PalmWait:'Покажи открытую ладонь в центре · 45–60 см',
      PalmReach:'Вижу ладонь · держи её на месте', PalmPause:'Держи ладонь на месте',
      PalmReturn:'Возвращаюсь · держи ладонь на месте', fault:'Движение остановлено · проверь консоль'
    };
    document.querySelector('#title').textContent = prompts[mode] || 'Камера на запястье · ROS 2';
    clear();
    if (!hand && !d.width) return;
    boxes.width = d.width || 640; boxes.height = d.height || 360;
    ctx.font = '14px sans-serif';
    if (hand) {
      const [x,y,w,h] = hand.box.map((v,i)=>v*(i%2 ? boxes.height : boxes.width));
      const color = hand.valid && hand.z >= 0.36 && hand.z <= 1.1 ? '#35eaff' : '#ffe078';
      ctx.strokeStyle = ctx.fillStyle = color;
      ctx.lineWidth = 2; ctx.strokeRect(x,y,w,h);
      const reasons = {
        back_of_hand:'Разверни ладонь к камере', uncertain:'Держи ладонь ровно',
        not_offered:'Раскрой ладонь пальцами вверх', clipped:'Смести кисть в центр',
        no_depth:'Нет глубины', unstable_depth:'Нестабильная глубина',
        too_small:'Поднеси ладонь ближе', invalid_size:'Проверь расстояние'
      };
      const label = hand.valid ? (hand.z < 0.36 ? 'Отодвинь ладонь' :
        hand.z > 1.1 ? 'Поднеси ладонь ближе' : 'Ладонь') : reasons[hand.status] || 'Кисть';
      const text = label + (hand.z ? ' · '+Math.round(hand.z*100)+' см' : '');
      ctx.fillText(text,Math.max(0,Math.min(x,boxes.width-ctx.measureText(text).width)),Math.max(14,y-6));
    }
    for (const face of d.faces || []) {
      const [x,y,w,h] = face.bbox;
      ctx.strokeStyle = face.selected ? '#00ff63' : '#ffc130';
      ctx.lineWidth = 2;
      ctx.strokeRect(x,y,w,h);
      const label = face.identity || ('identity' in face ? 'Неизвестный' : '');
      if (!label) continue;
      const width = ctx.measureText(label).width+8, top = Math.max(0,y-21);
      const left = Math.max(0,Math.min(x,boxes.width-width));
      ctx.fillStyle = '#000b'; ctx.fillRect(left,top,width,20);
      ctx.fillStyle = 'white'; ctx.fillText(label,left+4,top+15);
    }
    clearTimeout(expiry); expiry = setTimeout(clear, 600);
  } catch { clear(); document.querySelector('#title').textContent = 'Нет связи'; }
  finally { setTimeout(update, 100); }
}
update();
</script>"""


def main():
    rclpy.init()
    node = Preview()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def stream(self):
            self.connection.settimeout(3)
            self.connection.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 256 * 1024)
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
            self.end_headers()
            count = 0
            try:
                while rclpy.ok():
                    with node.lock:
                        if not node.lock.wait_for(lambda last=count: node.count != last, timeout=2):
                            # Keep the connection through a camera disconnect.
                            if select.select([self.connection], [], [], 0)[0]:
                                return
                            continue
                        count, data = node.count, node.jpeg
                        if time.monotonic() - node.updated >= 1:
                            continue
                    # Slow clients skip frames without holding up ROS or other viewers.
                    self.wfile.write(
                        b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n' % len(data)
                    )
                    self.wfile.write(data)
                    self.wfile.write(b'\r\n')
            except (ConnectionError, TimeoutError):
                pass

        def do_GET(self):
            path = self.path.split('?')[0]
            if path == '/stream.mjpg':
                return self.stream()
            if path == '/':
                data = (PAGE + (OVERLAY if node.overlay else '')).encode()
                mime = 'text/html; charset=utf-8'
            elif path in ('/snapshot.jpg', '/status'):
                status, data = node.status()
                if path == '/status':
                    data, mime = json.dumps(status).encode(), 'application/json'
                elif not status['fresh']:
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
