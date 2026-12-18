"""Named gestures only. The motor driver remains the sole serial bus owner."""

import time
from threading import Event

from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from soarm_interfaces.action import ExecuteMotion
from soarm_interfaces.msg import HandTarget
from soarm_interfaces.srv import PalmMotion, WristMotion

from ..utils.common import finish, result, run, wait_result
from ..utils.wrist_gesture import WAVE_TIMEOUT


class ArmControlNode(Node):
    def __init__(self):
        super().__init__('arm_control')
        group = ReentrantCallbackGroup()
        self.wrist = self.create_client(WristMotion, '/motor/wrist_motion', callback_group=group)
        self.palm = self.create_client(PalmMotion, '/motor/palm_motion', callback_group=group)
        self.hand = HandTarget()
        self.new_hand = Event()
        self.create_subscription(HandTarget, '/cv/hand_target', self.on_hand, qos_profile_sensor_data)
        self.server = ActionServer(
            self,
            ExecuteMotion,
            '/arm_control/execute_motion',
            self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=lambda _: CancelResponse.REJECT,
            callback_group=group,
        )

    def accept_goal(self, goal):
        if goal.motion_name in ('ArmHello', 'ArmHelloReach') and goal.reservation_id:
            return GoalResponse.ACCEPT
        return GoalResponse.REJECT

    def on_hand(self, msg):
        self.hand = msg
        self.new_hand.set()

    def offer(self, ticket):
        deadline = time.monotonic() + 15
        while self.context.ok() and time.monotonic() < deadline:
            self.new_hand.clear()
            request = PalmMotion.Request(reservation_id=ticket, target=self.hand)
            reply = wait_result(self.palm.call_async(request), 0.5)
            if reply.status != 'running':
                self.get_logger().info(f'Palm reach: {reply.message}')
                return reply
            # Forward a new frame immediately. Keep the reservation alive during gaps.
            self.new_hand.wait(0.1)
        raise TimeoutError('Palm motion timeout')

    def execute(self, goal):
        if not self.wrist.service_is_ready():
            return finish(goal, result(ExecuteMotion, 'controller_unavailable'))
        request = WristMotion.Request(reservation_id=goal.request.reservation_id, offsets_deg=[30, -30, 0])
        deadline = time.monotonic() + WAVE_TIMEOUT + 2
        try:
            while self.context.ok() and time.monotonic() < deadline:
                reply = wait_result(self.wrist.call_async(request), 1.0)
                if reply.status != 'running':
                    if (
                        reply.status in ('completed', 'simulated')
                        and goal.request.motion_name == 'ArmHelloReach'
                        and self.palm.service_is_ready()
                    ):
                        reply = self.offer(request.reservation_id)
                    code = 0 if reply.status in ('completed', 'simulated') else -1
                    return finish(goal, result(ExecuteMotion, reply.status, reply.message, code))
                time.sleep(0.15)
            raise TimeoutError('ArmHello timeout')
        except Exception as exc:
            return finish(goal, result(ExecuteMotion, 'unconfirmed', str(exc)))


def main(args=None):
    run(ArmControlNode, args)
