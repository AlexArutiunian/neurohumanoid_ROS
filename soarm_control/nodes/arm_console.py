"""Foreground operator console. The driver stops on heartbeat loss."""

import json
import select
import sys
import time
import uuid

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from soarm_interfaces.srv import OperatorSession


def main():
    if not sys.stdin.isatty():
        raise SystemExit('Запусти в терминале или через ssh -t')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('arm_console')
    client = node.create_client(OperatorSession, '/motor/operator')
    ticket = uuid.uuid4().hex
    state = {}

    def send(command):
        req = OperatorSession.Request(session_id=ticket, command=command, sent_at=time.time())
        pending = client.call_async(req)
        rclpy.spin_until_future_complete(node, pending, timeout_sec=0.45)
        if not pending.done():
            raise TimeoutError('Нет ответа MotorDriver')
        reply = pending.result()
        if command != 'heartbeat' or not reply.success:
            print(reply.message, flush=True)
        return reply.success

    node.create_subscription(String, '/loco/status', lambda msg: state.update(json.loads(msg.data)), 1)
    active = False
    last = 0.0
    try:
        if not client.wait_for_service(timeout_sec=4):
            raise SystemExit('MotorDriver недоступен')
        print(
            'E — слежение и жесты. G — только жесты. R — вернуть запястье после прерванного жеста. H — остановка с удержанием. Q или Ctrl+C — выход с удержанием. Моторы остаются под нагрузкой.'
        )
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if select.select([sys.stdin], [], [], 0.08)[0]:
                line = sys.stdin.readline()
                key = line.strip().lower()
                if not line or key == 'q':
                    break
                command = {'e': 'track', 'g': 'gestures', 'r': 'return', 'h': 'hold'}.get(key)
                if command:
                    if send(command):
                        active = key != 'h'
            if active:
                active = send('heartbeat')
            if state and time.monotonic() - last > 2:
                wrist = ''
                if state.get('return_origin') is not None:
                    wrist = (
                        f'wrist={state["positions"]["wrist_roll"]:.0f} '
                        f'target={state.get("wrist_target")} origin={state["return_origin"]} '
                    )
                print(
                    f'mode={state["mode"]} tracking={state.get("tracking_enabled")} '
                    f'face_frames={state.get("stable_targets")} error_px={state.get("error_px")} '
                    f'{wrist}fault={state.get("fault") or "none"}',
                    flush=True,
                )
                last = time.monotonic()
    except KeyboardInterrupt:
        pass
    except TimeoutError as exc:
        print(exc, file=sys.stderr)
    finally:
        try:
            if client.service_is_ready():
                send('hold')
        except TimeoutError:
            print('Нет подтверждения остановки. Проверь MotorDriver.')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
