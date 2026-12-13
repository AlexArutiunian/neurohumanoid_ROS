import json
from pathlib import Path

from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger

from soarm_interfaces.srv import PresentationCommand

from ..utils.common import run


class PresentationNode(Node):
    def __init__(self):
        super().__init__('presentation')
        self.declare_parameter('deck', '')
        self.slides = []
        self.index = 0
        self.state = 'idle'
        self.status = self.create_publisher(
            String, '~/status', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.errors = self.create_publisher(String, '~/error', 10)
        self.create_service(PresentationCommand, '~/command', self.command)
        self.create_service(Trigger, '~/get_context', self.get_context)
        self.publish_status()

    def context(self):
        return {
            'state': self.state,
            'slide': self.index + 1 if self.slides else 0,
            'total': len(self.slides),
            'content': self.slides[self.index] if self.slides else {},
        }

    def publish_status(self):
        self.status.publish(String(data=json.dumps(self.context(), ensure_ascii=False)))

    def load_deck(self):
        path = Path(self.get_parameter('deck').value).expanduser().resolve()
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
                self.slides = self.load_deck()
                self.index = 0
                self.state = 'running'
            elif command == 'stop':
                self.state = 'idle'
                self.slides = []
                self.index = 0
            elif not self.slides:
                raise ValueError('presentation not started')
            elif command == 'next':
                if self.index + 1 == len(self.slides):
                    raise ValueError('last slide')
                self.index += 1
            elif command == 'previous':
                if self.index == 0:
                    raise ValueError('first slide')
                self.index -= 1
            elif command == 'pause':
                self.state = 'paused'
            elif command == 'resume':
                self.state = 'running'
            else:
                raise ValueError('unknown command')
            self.publish_status()
            response.success = True
            response.message = 'ok'
        except (OSError, ValueError, KeyError, TypeError) as exc:
            response.message = str(exc)
            self.errors.publish(String(data=response.message))
        return response

    def get_context(self, request, response):
        response.success = bool(self.slides)
        response.message = json.dumps(self.context(), ensure_ascii=False)
        return response


def main(args=None):
    run(PresentationNode, args)
