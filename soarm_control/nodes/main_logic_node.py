import json
import time
import uuid
from threading import Lock

from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from soarm_interfaces.action import ExecuteMotion, ExecuteTool
from soarm_interfaces.msg import TrackingCommand
from soarm_interfaces.srv import PresentationCommand, ReserveArm

from ..utils.common import finish, result, run, wait_result
from ..utils.wrist_gesture import WAVE_TIMEOUT


class MainLogicNode(Node):
    def __init__(self):
        super().__init__('main_logic')
        group = ReentrantCallbackGroup()
        self.hand_reach = self.declare_parameter('hand_reach', False).value
        self.lock = Lock()
        self.seen_calls = set()

        self.tracker = None
        self.create_subscription(TrackingCommand, '/loco/command', self.on_command, qos_profile_sensor_data)
        self.driver = self.create_client(ReserveArm, '/motor/reserve_arm', callback_group=group)
        self.arm = ActionClient(self, ExecuteMotion, '/arm_control/execute_motion', callback_group=group)
        self.presentation = self.create_client(PresentationCommand, '/presentation/command', callback_group=group)
        self.server = ActionServer(
            self,
            ExecuteTool,
            '/main_logic/execute_tool',
            self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=lambda _: CancelResponse.REJECT,
            callback_group=group,
        )

    def accept_goal(self, goal):
        try:
            args = json.loads(goal.arguments_json)
        except (ValueError, TypeError):
            return GoalResponse.REJECT
        if not goal.call_id:
            return GoalResponse.REJECT
        if goal.tool_name in ('wave_hand', 'ArmHello'):
            if args not in ({'intent': 'greeting'}, {'intent': 'requested'}):
                return GoalResponse.REJECT
        elif goal.tool_name == 'presentation_goto':
            if (
                not isinstance(args, dict)
                or set(args) != {'slide'}
                or type(args['slide']) is not int
                or not 1 <= args['slide'] <= 999999
            ):
                return GoalResponse.REJECT
        elif goal.tool_name in (
            'presentation_start',
            'presentation_next',
            'presentation_previous',
            'presentation_pause',
            'presentation_resume',
            'presentation_stop',
        ):
            if args != {}:
                return GoalResponse.REJECT
        else:
            return GoalResponse.REJECT
        if not self.lock.acquire(blocking=False):
            return GoalResponse.REJECT
        if goal.call_id in self.seen_calls:
            self.lock.release()
            return GoalResponse.REJECT
        self.seen_calls.add(goal.call_id)
        return GoalResponse.ACCEPT

    def on_command(self, cmd):
        self.tracker = cmd

    def reserve_arm(self, reservation_id, acquire):
        request = ReserveArm.Request()
        request.reservation_id = reservation_id
        request.acquire = acquire
        return wait_result(self.driver.call_async(request), 4.0)

    def reserve_greeting(self, ticket):
        # No queued goal in the driver. Only retry after a new yieldable tracker sample.
        initial = self.tracker
        deadline = time.monotonic() + 3.0
        reply = self.reserve_arm(ticket, True)
        if initial and not reply.success and reply.message.startswith('tracking priority: '):
            self.get_logger().info(f'ArmHello waiting up to 3 s ({reply.message})')
            sample = initial.sample
            while self.context.ok():
                time.sleep(0.05)
                cmd = self.tracker
                # A hold, mode change or tracker restart invalidates the old request.
                if time.monotonic() >= deadline or (cmd.generation, cmd.tracker_id) != (
                    initial.generation,
                    initial.tracker_id,
                ):
                    break
                if cmd.can_yield and cmd.sample > sample:
                    sample = cmd.sample
                    reply = self.reserve_arm(ticket, True)
                    if reply.success or not reply.message.startswith('tracking priority: '):
                        break
        # The physical standstill check may have finished after the deadline.
        if reply.success and time.monotonic() >= deadline:
            self.reserve_arm(ticket, False)
            reply = ReserveArm.Response(message='tracking priority: greeting expired')
        self.get_logger().info(f'ArmHello reservation: {reply.message}')
        return reply

    def execute(self, goal):
        call = goal.request
        try:
            if call.tool_name.startswith('presentation_'):
                if not self.presentation.service_is_ready():
                    return finish(goal, result(ExecuteTool, 'unavailable', 'presentation unavailable'))
                request = PresentationCommand.Request()
                request.command = call.tool_name.removeprefix('presentation_')
                if request.command == 'goto':
                    request.command += ' ' + str(json.loads(call.arguments_json)['slide'])
                reply = wait_result(self.presentation.call_async(request), 4.0)
                status = 'ok' if reply.success else 'rejected'
                return finish(goal, result(ExecuteTool, status, reply.message))
            if not self.arm.server_is_ready() or not self.driver.service_is_ready():
                return finish(goal, result(ExecuteTool, 'unavailable', 'arm or motor driver unavailable'))

            # MotorDriver checks the tracker and verifies standstill before granting a reservation.
            ticket = uuid.uuid4().hex
            greeting = json.loads(call.arguments_json)['intent'] == 'greeting'
            reservation = self.reserve_greeting(ticket) if greeting else self.reserve_arm(ticket, True)
            if not reservation.success:
                status = 'driver_disabled' if reservation.message == 'driver disabled' else 'tracking_priority'
                return finish(goal, result(ExecuteTool, status, reservation.message))
            try:
                goal.publish_feedback(ExecuteTool.Feedback(status='arm_reserved'))
                offer = self.hand_reach and greeting
                motion = ExecuteMotion.Goal(
                    motion_name='ArmHelloReach' if offer else 'ArmHello', reservation_id=ticket
                )
                handle = wait_result(self.arm.send_goal_async(motion), 2.0)
                if handle.accepted:
                    reply = wait_result(handle.get_result_async(), WAVE_TIMEOUT + 20).result
                else:
                    reply = result(ExecuteMotion, 'arm_goal_rejected')
            finally:
                # The bus owner refuses release during motion and stops on lost heartbeat.
                released = self.reserve_arm(ticket, False)
            if not released.success and reply.success:
                return finish(goal, result(ExecuteTool, 'unconfirmed', released.message))
            return finish(goal, result(ExecuteTool, reply.status, reply.message, reply.code))
        except Exception as exc:
            self.get_logger().error(str(exc))
            return finish(goal, result(ExecuteTool, 'unconfirmed', 'check motor driver status'))
        finally:
            self.lock.release()


def main(args=None):
    run(MainLogicNode, args)
