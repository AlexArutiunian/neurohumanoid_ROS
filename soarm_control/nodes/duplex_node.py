import base64
import json
import os
import subprocess
import sys
import threading
from concurrent.futures import Future
from functools import partial
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Empty, String
from std_srvs.srv import Trigger

from soarm_interfaces.action import ExecuteTool
from soarm_interfaces.srv import GetSnapshot

from ..utils.audio_output import configure_output
from ..utils.common import run


class DuplexNode(Node):
    def __init__(self):
        super().__init__('duplex')
        self.tools = ActionClient(self, ExecuteTool, '/main_logic/execute_tool')
        self.presentation_context = self.create_client(Trigger, '/presentation/get_context')
        self.camera = self.create_client(GetSnapshot, '/camera/get_snapshot')
        self.errors = self.create_publisher(String, '/duplex/error', 10)

    def get_context(self):
        return self.presentation_context.call_async(Trigger.Request())

    def get_snapshot(self):
        return self.camera.call_async(GetSnapshot.Request())

    def inspect_scene(self, call_id, send):
        def ready(future):
            try:
                reply = future.result()
                image = reply.wrist
                stamp = image.header.stamp
                age = (self.get_clock().now().nanoseconds - stamp.nanosec) / 1e9 - stamp.sec
                if reply.success and image.format == 'jpeg' and image.data and 0 <= age < 1:
                    send(snapshot=call_id, jpeg=base64.b64encode(bytes(image.data)).decode('ascii'))
                    return
            except Exception as exc:
                self.get_logger().warning(f'Snapshot failed: {type(exc).__name__}')
            send(snapshot=call_id, jpeg=None)

        if not self.camera.service_is_ready():
            send(snapshot=call_id, jpeg=None)
            return
        self.get_snapshot().add_done_callback(ready)

    def request_tool(self, call_id, name, arguments, feedback=None):
        pending = Future()
        if not self.tools.server_is_ready():
            pending.set_result({'status': 'main_logic_unavailable'})
            return pending

        goal = ExecuteTool.Goal()
        goal.call_id = call_id
        goal.tool_name = name
        goal.arguments_json = json.dumps(arguments)

        def failed(exc):
            self.errors.publish(String(data=str(exc)))
            pending.set_result({'status': 'unconfirmed'})

        def on_result(future):
            try:
                reply = future.result().result
                pending.set_result({'status': reply.status, 'code': reply.code, 'message': reply.message})
            except Exception as exc:
                failed(exc)

        def on_goal(future):
            try:
                handle = future.result()
                if not handle.accepted:
                    pending.set_result({'status': 'rejected'})
                    return
                handle.get_result_async().add_done_callback(on_result)
            except Exception as exc:
                failed(exc)

        try:
            self.tools.send_goal_async(goal, feedback_callback=feedback).add_done_callback(on_goal)
        except Exception as exc:
            failed(exc)
        return pending


def audio_bridge(args=None):
    """JSON lines to a local or SSH-connected Live client. ROS logs go to stderr."""
    rclpy.init(args=args)
    node = DuplexNode()
    lock = threading.Lock()
    stopping = threading.Event()

    def spin_ros():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass

    def send(**event):
        with lock:
            if not stopping.is_set() and rclpy.ok():
                print(json.dumps(event), flush=True)

    def capture(mic):
        while pcm := mic.read(2560):
            send(audio=base64.b64encode(pcm).decode('ascii'))
        send(error='microphone stopped')

    prompts = os.getenv('ARM_PROMPTS')
    mode = ''

    def alert(name):
        if not prompts:
            return
        path = Path(prompts) / (name + '.wav')
        if path.is_file():
            threading.Thread(
                target=subprocess.run,
                args=(['paplay', '--device=' + sink, str(path)],),
                kwargs={'timeout': 6},
                daemon=True,
            ).start()

    def arm_status(msg):
        nonlocal mode
        state = json.loads(msg.data)
        current = state['mode']
        if mode != current and current in ('cooling', 'resuming', 'fault') and not state.get('dry_run'):
            alert(current)
        mode = current

    def completed(call_id, local, future):
        reply = future.result()
        status = reply['status']
        node.get_logger().info(f'ArmHello {status}')
        if local and status not in ('completed', 'simulated') and mode not in ('cooling', 'resuming', 'fault'):
            alert(status if status in ('tracking_priority', 'driver_disabled') else 'failed')
        send(call_id=call_id, result=reply)

    audio = ['--raw', '--format=s16le', '--rate=16000', '--channels=1', '--latency-msec=60']
    sink = os.getenv('PULSE_SINK', '@DEFAULT_SINK@')
    node.create_subscription(String, '/loco/status', arm_status, 1)
    speaking = node.create_publisher(Empty, '/audio/speaking', 1)
    narrated = node.create_publisher(String, '/presentation/narrated', 10)
    presenting = False
    revision = None

    def slide_status(msg):
        nonlocal presenting, revision
        slide = json.loads(msg.data)
        presenting = slide.get('state') == 'running' and 'revision' in slide
        revision = slide['revision'] if presenting and slide.get('ready') else None
        send(slide=slide)

    def navigated(source, command, future):
        reply = future.result()
        if reply['status'] != 'ok':
            if command in ('stop', 'pause'):
                narrated.publish(String(data='!' + source))
                return
            reason = {
                'first slide': 'Это первый слайд.',
                'last slide': 'Это последний слайд.',
                'slide out of range': 'Такого слайда нет.',
            }
            send(
                navigation_failed=source, message=reason.get(reply.get('message'), 'Не удалось переключить слайд.')
            )

    def check_screen():
        nonlocal presenting
        if presenting and not node.count_publishers('/presentation/status'):
            presenting = False
            send(slide={'state': 'offline', 'ready': False})

    node.create_subscription(String, '/presentation/status', slide_status, 10)
    node.create_timer(1.0, check_screen)
    spin = threading.Thread(target=spin_ros, daemon=True)
    spin.start()
    mic = speaker = None
    try:
        configure_output(sink)
        source = os.getenv('PULSE_SOURCE', '@DEFAULT_SOURCE@')
        mic = subprocess.Popen(['parec', '--device=' + source, *audio], stdout=subprocess.PIPE)
        speaker = subprocess.Popen(
            ['pacat', '--playback', '--device=' + sink, *audio], stdin=subprocess.PIPE, bufsize=0
        )
        threading.Thread(target=capture, args=(mic.stdout,), daemon=True).start()
        for line in sys.stdin:
            event = json.loads(line)
            if 'audio' in event:
                pcm = base64.b64decode(event['audio'], validate=True)
                if speaking.get_subscription_count() and any(abs(x) > 256 for x in memoryview(pcm).cast('h')[::8]):
                    speaking.publish(Empty())
                speaker.stdin.write(pcm)
            elif 'navigate' in event:
                token, command = event['revision'], event['navigate']
                args = {}
                if type(command) is int:
                    args, command = {'slide': command}, 'goto'
                if (
                    presenting
                    and token
                    and (token == revision or command == 'stop')
                    and command in ('previous', 'next', 'goto', 'resume', 'pause', 'stop')
                ):
                    future = node.request_tool(
                        f'slide-{token}-{command}-{event["navigate"]}', 'presentation_' + command, args
                    )
                    future.add_done_callback(partial(navigated, token, command))
            elif 'narrated' in event:
                if event['narrated'].startswith('!'):
                    node.get_logger().warning('Presentation ended: ' + event.get('reason', 'dialog busy'))
                narrated.publish(String(data=event['narrated']))
            elif 'snapshot' in event:
                node.inspect_scene(event['snapshot'], send)
            elif 'call_id' in event:
                call_id = event['call_id']

                def feedback(msg, cid=call_id):
                    if msg.feedback.status == 'arm_reserved':
                        send(reserved=cid)

                future = node.request_tool(call_id, 'ArmHello', event['args'], feedback)
                future.add_done_callback(partial(completed, call_id, event.get('local', False)))
    except (KeyboardInterrupt, BrokenPipeError):
        if rclpy.ok():
            node.get_logger().warning('Audio stream closed')
    finally:
        stopping.set()
        for proc in (mic, speaker):
            if proc:
                proc.terminate()
                try:
                    proc.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
        rclpy.try_shutdown()
        spin.join(timeout=2)
        node.destroy_node()


def main(args=None):
    run(DuplexNode, args)
