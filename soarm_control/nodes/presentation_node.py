import json
import os
import secrets
import select
import subprocess
import sys
import time
from contextlib import suppress
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from soarm_interfaces.srv import PresentationCommand

from ..utils.common import run
from ..utils.slides import Screen, render


class PresentationNode(Node):
    def __init__(self):
        super().__init__('presentation')
        deck = self.declare_parameter('deck', '').value
        self.path = (
            Path(deck).expanduser().resolve()
            if deck
            else (Path(get_package_share_directory('soarm_control')) / 'presentations/abu.pptx')
        )
        self.screen = None
        self.keyboard = sys.stdin
        if self.declare_parameter('terminal', False).value and not sys.stdin.isatty():
            # ROS launch pipes child stdin. Only use the foreground operator terminal.
            with suppress(OSError):
                tty = open('/dev/tty', encoding='utf-8')
                if os.tcgetpgrp(tty.fileno()) == os.getpgrp():
                    self.keyboard = tty
                else:
                    tty.close()
        self.revision = ''
        self.ready = False
        self.slides = []
        self.index = 0
        self.return_slide = 0
        self.state = 'idle'
        self.status = self.create_publisher(
            String, '~/status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.errors = self.create_publisher(String, '~/error', 10)
        self.create_service(PresentationCommand, '~/command', self.command)
        self.create_service(Trigger, '~/get_context', self.get_context)
        if self.path.suffix.lower() == '.pptx':
            self.slides, self.frames = render(self.path)
            host = self.declare_parameter('host', '0.0.0.0').value
            port = self.declare_parameter('port', 8091).value
            self.screen = Screen((host, port))
            self.create_subscription(String, '~/narrated', self.narrated, 10)
            self.create_timer(0.15, self.tick)
            if host == '0.0.0.0':
                addresses = subprocess.check_output(['hostname', '-I'], text=True).split()
                host = next((ip for ip in addresses if ':' not in ip), 'localhost')
            print(
                f'http://{host}:{port}/   Номер — выбрать слайд, S — начать, P — пауза, N/B — листать, Q — стоп. Enter.',
                flush=True,
            )
        self.refresh()

    def refresh(self):
        self.revision = secrets.token_hex(8)
        self.ready = False
        self.changed = time.monotonic()
        if self.screen:
            self.screen.frame = (self.revision, self.frames[self.index])
        self.publish_status()
        if self.screen:
            print(
                f'{"Вопросы" if self.state == "running" and self.return_slide else self.state}   {self.index + 1}/{len(self.slides)}   {self.slides[self.index]["title"]}',
                flush=True,
            )

    def tick(self):
        if self.keyboard.isatty() and select.select([self.keyboard], [], [], 0)[0]:
            key = self.keyboard.readline().strip().lower()
            cmd = {
                's': 'resume' if self.state == 'paused' or self.return_slide else 'start',
                'p': 'pause',
                'n': 'next',
                'b': 'previous',
                'q': 'stop',
            }.get(key)
            if key.isdecimal() and len(key) <= 6:
                cmd = 'goto ' + key
            if cmd:
                reply = self.command(PresentationCommand.Request(command=cmd), PresentationCommand.Response())
                if not reply.success:
                    print(reply.message, flush=True)
        if self.state != 'running':
            return
        if self.screen.visible():
            if not self.ready:
                self.ready = True
                self.publish_status()
            elif (not self.return_slide and time.monotonic() - self.changed > 120) or not self.count_publishers(
                '/presentation/narrated'
            ):
                self.state = 'paused'
                self.get_logger().warning('Нет ответа Duplex. Проверьте голосовой клиент.')
                self.refresh()
        elif self.ready or time.monotonic() - self.changed > 10:
            self.state = 'paused'
            self.get_logger().warning('Экран недоступен. Откройте ссылку и нажмите S.')
            self.refresh()

    def narrated(self, msg):
        if not self.ready or msg.data.lstrip('!') != self.revision:
            return
        if msg.data.startswith('!'):
            self.state = 'paused'
            self.get_logger().warning('Озвучка прервана. Проверьте Duplex.')
        elif self.return_slide:
            return
        elif self.index + 1 == len(self.slides):
            self.state = 'finished'
        else:
            self.index += 1
        self.refresh()

    def destroy_node(self):
        if self.keyboard is not sys.stdin:
            self.keyboard.close()
        if self.screen:
            self.screen.shutdown()
            self.screen.server_close()
        super().destroy_node()

    def snapshot(self):
        return {
            'state': self.state,
            'return_slide': self.return_slide,
            'revision': self.revision,
            'ready': self.ready,
            'slide': self.index + 1 if self.slides else 0,
            'total': len(self.slides),
            'content': self.slides[self.index] if self.slides else {},
        }

    def publish_status(self):
        self.status.publish(String(data=json.dumps(self.snapshot(), ensure_ascii=False)))

    def load_deck(self):
        path = self.path
        slides = json.loads(path.read_text(encoding='utf-8'))['slides']
        if not isinstance(slides, list) or not slides:
            raise ValueError('deck must contain slides')
        for slide in slides:
            if not isinstance(slide, dict) or not isinstance(slide.get('title'), str):
                raise ValueError('each slide needs a title')
            for key in ('text', 'notes', 'image'):
                if key in slide and not isinstance(slide[key], str):
                    raise ValueError(f'{key} must be a string')
            if slide.get('image'):
                slide['image'] = str((path.parent / slide['image']).resolve())
        return slides

    def command(self, request, response):
        command = request.command
        try:
            if command == 'start':
                if self.screen and self.state == 'running':
                    raise ValueError('already running')
                if not self.screen:
                    self.slides = self.load_deck()
                self.return_slide = 0
                self.index = 0
                self.state = 'running'
            elif command == 'stop':
                self.return_slide = 0
                self.state = 'idle'
                if not self.screen:
                    self.slides = []
                self.index = 0
            elif not self.slides:
                raise ValueError('presentation not started')
            elif command == 'next':
                if self.index + 1 == len(self.slides):
                    raise ValueError('last slide')
                self.index += 1
            elif command == 'previous' or command.startswith('goto '):
                number = self.index if command == 'previous' else int(command[5:])
                if not 1 <= number <= len(self.slides):
                    raise ValueError('first slide' if command == 'previous' else 'slide out of range')
                if self.state == 'running':
                    self.return_slide = self.return_slide or self.index + 1
                else:
                    self.state = 'paused'
                self.index = number - 1
            elif command == 'pause':
                self.state = 'paused'
            elif command == 'resume' and self.state == 'running' and self.return_slide:
                self.index = self.return_slide - 1
                self.return_slide = 0
            elif command == 'resume' and self.state == 'paused':
                self.state = 'running'
            else:
                raise ValueError('unknown command')
            self.refresh()
            response.success = True
            response.message = 'ok'
        except (OSError, ValueError, KeyError, TypeError) as exc:
            response.message = str(exc)
            self.errors.publish(String(data=response.message))
        return response

    def get_context(self, request, response):
        response.success = bool(self.slides)
        response.message = json.dumps(self.snapshot(), ensure_ascii=False)
        return response


def main(args=None):
    run(PresentationNode, args)
