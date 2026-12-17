"""Read a stereo microphone, publish only direction diagnostics and serve a read-only display."""

import json
import os
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty, String

from ..utils.sound_call import CallDetector
from ..utils.sound_direction import BLOCK, RATE, DirectionFilter, estimate


def source_name(name):
    # pactl translates the channel count (e.g. "2ch") in desktop sessions.
    lines = subprocess.check_output(
        ['pactl', 'list', 'short', 'sources'], text=True, timeout=2, env={**os.environ, 'LC_ALL': 'C'}
    ).splitlines()
    for line in lines:
        fields = line.split()
        if (
            len(fields) >= 5
            and '2ch' in fields
            and (fields[1] == name if name else 'sofhdadsp_6__source' in fields[1])
        ):
            return fields[1]
    raise ValueError('Select a stereo source with -p source:=NAME (pactl list short sources)')


def display(address, status):
    page = Path(__file__).with_name('sound.html').read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            if self.path == '/':
                data, kind = page, 'text/html; charset=utf-8'
            elif self.path == '/state':
                data, kind = status().encode(), 'application/json'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', kind)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(address, Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return server


class SoundLocalizer(Node):
    def __init__(self):
        super().__init__('sound_localizer')

        def param(key, default):
            return self.declare_parameter(key, default).value

        self.source = source_name(param('source', ''))
        self.span = param('max_lag', 14)
        if not 5 <= self.span <= 96:
            raise ValueError('max_lag must be between 5 and 96 samples')
        self.edge_lag = param('edge_lag', 0.0) or float(self.span)
        if not 1.5 < self.edge_lag <= self.span:
            raise ValueError('edge_lag must be zero or between the center threshold and max_lag')
        self.reverse = param('reverse', False)
        self.min_db = param('min_db', -48.0)
        model = param('vosk_model', '')
        self.detector = CallDetector(os.path.expanduser(model)) if model else None
        self.last_call = -10.0
        self.call_angle = self.command = None
        if self.detector:
            self.last_playback = -10.0
            self.create_subscription(Empty, '/audio/speaking', self.on_playback, 1)
            self.calls = self.create_publisher(String, '/audio/call', 1)
        self.pub = self.create_publisher(String, '/audio/direction', qos_profile_sensor_data)
        self.state = '{"state":"offline"}'
        self.server = display((param('host', '127.0.0.1'), param('port', 8092)), lambda: self.state)
        self.filter = DirectionFilter()
        self.mic = None
        self.buffer = bytearray()
        self.retry = 0
        self.create_timer(0.025, self.poll)
        self.get_logger().info(
            f'Input {self.source}, display http://{self.server.server_address[0]}:{self.server.server_port}/'
        )

    def on_playback(self, _):
        self.last_playback = time.monotonic()

    def stop_mic(self):
        if self.mic is not None:
            self.mic.terminate()
            self.mic.wait(timeout=2)
            self.mic.stdout.close()
            self.mic = None
        self.buffer.clear()

    def poll(self):
        now = time.monotonic()
        if self.mic is None:
            if now < self.retry:
                return
            self.mic = subprocess.Popen(
                [
                    'parec',
                    '--device=' + self.source,
                    '--raw',
                    '--rate=' + str(RATE),
                    '--channels=2',
                    '--channel-map=front-left,front-right',
                    '--format=s16le',
                    '--latency-msec=40',
                ],
                stdout=subprocess.PIPE,
                bufsize=0,
            )
            os.set_blocking(self.mic.stdout.fileno(), False)
            self.last = now
        chunk = self.mic.stdout.read(65536)
        if chunk:
            self.buffer.extend(chunk)
        if chunk == b'' or now - self.last > 1:
            self.stop_mic()
            self.retry = now + 2
            if self.detector:
                self.detector.reset()
            result = dict(state='offline')
        elif len(self.buffer) >= BLOCK * 4:
            end = len(self.buffer) // (BLOCK * 4) * BLOCK * 4
            pcm = self.buffer[end - BLOCK * 4 : end]
            result = estimate(pcm, self.span, self.reverse, self.min_db)
            if self.detector:
                if end > BLOCK * 4:
                    self.detector.reset()
                call = self.detector.feed(pcm, result['lag'], self.edge_lag)
                if call and now - self.last_call >= 4 and now - call[1] > self.last_playback + 0.25:
                    angle, age, self.command = call
                    self.last_call = now
                    self.call_angle = round(angle, 1)
                    event = dict(stamp=now, started=now - age, angle_deg=self.call_angle, command=self.command)
                    self.calls.publish(String(data=json.dumps(event)))
                    phrase = 'отвернись' if self.command == 'away' else 'я здесь'
                    self.get_logger().info(f'Абу, {phrase} → {angle:+.0f}°')
            del self.buffer[:end]
            self.last = now
        else:
            return
        result['span'] = self.edge_lag
        result = self.filter.update(result)
        if self.detector:
            result['command'] = self.command if now - self.last_call < 3 and self.mic else None
            result['call_angle'] = self.call_angle if result['command'] else None
        self.state = json.dumps(result)
        self.pub.publish(String(data=self.state))

    def destroy_node(self):
        self.stop_mic()
        self.server.shutdown()
        self.server.server_close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SoundLocalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
