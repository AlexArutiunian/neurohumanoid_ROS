import json
from threading import Lock

from rclpy.action import ActionClient, ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_srvs.srv import Trigger

from g1_interfaces.action import ExecuteTool, ExecuteMotion
from g1_interfaces.srv import ReserveArm
from ..utils.common import finish, result, run, wait_result


class MainLogicNode(Node):
    def __init__(self):
        super().__init__('main_logic')
        group = ReentrantCallbackGroup()
        self.declare_parameter('dry_run', True)
        self.dry_run = self.get_parameter('dry_run').value
        self.lock = Lock()
        self.pending_reservation = ''
        self.seen_calls = set()

        self.tracker = self.create_client(
            ReserveArm, '/loco/reserve_arm', callback_group=group)
        self.arm = ActionClient(
            self, ExecuteMotion, '/arm_control/execute_motion', callback_group=group)
        self.server = ActionServer(
            self, ExecuteTool, '/main_logic/execute_tool', self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=lambda _: CancelResponse.REJECT,
            callback_group=group)
        self.create_service(
            Trigger, '~/confirm_motion_finished', self.confirm_finished,
            callback_group=group)

    def accept_goal(self, goal):
        try:
            args = json.loads(goal.arguments_json)
        except (ValueError, TypeError):
            return GoalResponse.REJECT
        if (goal.tool_name != 'wave_hand' or not goal.call_id
                or args not in ({'intent': 'greeting'}, {'intent': 'requested'})):
            return GoalResponse.REJECT
        if not self.lock.acquire(blocking=False):
            return GoalResponse.REJECT
        if goal.call_id in self.seen_calls or self.pending_reservation:
            self.lock.release()
            return GoalResponse.REJECT
        self.seen_calls.add(goal.call_id)
        return GoalResponse.ACCEPT

    def reserve_arm(self, reservation_id, acquire):
        request = ReserveArm.Request()
        request.reservation_id = reservation_id
        request.acquire = acquire
        return wait_result(self.tracker.call_async(request), 4.0)

    def release_arm(self):
        reply = self.reserve_arm(self.pending_reservation, False)
        if reply.success:
            self.pending_reservation = ''
        return reply.success

    def execute(self, goal):
        call = goal.request
        try:
            # приветствие не захватывает реальные моторы, пока нет сигнала конца жеста
            if not self.dry_run and json.loads(call.arguments_json)['intent'] == 'greeting':
                return finish(goal, result(ExecuteTool, 'skipped_greeting',
                                           'automatic wave disabled on hardware'))
            if not self.arm.server_is_ready() or not self.tracker.service_is_ready():
                return finish(goal, result(ExecuteTool, 'unavailable',
                                           'arm or tracker unavailable'))

            # трекер сам решает, может ли безопасно уступить управление
            self.pending_reservation = call.call_id
            reservation = self.reserve_arm(call.call_id, True)
            if not reservation.success:
                self.pending_reservation = ''
                return finish(goal, result(ExecuteTool, 'tracking_priority',
                                           reservation.message))

            feedback = ExecuteTool.Feedback()
            feedback.status = 'arm_reserved'
            goal.publish_feedback(feedback)

            motion = ExecuteMotion.Goal()
            motion.motion_name = 'wave_under_head'
            motion.reservation_id = call.call_id
            handle = wait_result(self.arm.send_goal_async(motion), 4.0)
            if not handle.accepted:
                message = 'arm goal rejected'
                if not self.release_arm():
                    message += '; reservation release not confirmed'
                return finish(goal, result(ExecuteTool, 'arm_goal_rejected', message))

            reply = wait_result(handle.get_result_async(), 15.0).result
            message = reply.message
            if reply.status in ('simulated', 'rejected', 'controller_unavailable'):
                if not self.release_arm():
                    message += '; reservation release not confirmed'
            else:
                message += '; operator must confirm motion finished'
            return finish(goal, result(ExecuteTool, reply.status, message, reply.code))
        except Exception as exc:
            self.get_logger().error(str(exc))
            return finish(goal, result(ExecuteTool, 'unconfirmed',
                                       'check robot and reservation state'))
        finally:
            self.lock.release()

    def confirm_finished(self, request, response):
        # оператор подтверждает физическую остановку, не голосовая модель
        if not self.lock.acquire(blocking=False):
            response.message = 'motion request in progress'
            return response
        try:
            if not self.pending_reservation:
                response.message = 'no pending reservation'
                return response
            response.success = self.release_arm()
            response.message = 'released' if response.success else 'release not confirmed'
        except Exception as exc:
            response.message = str(exc)
        finally:
            self.lock.release()
        return response


def main(args=None):
    run(MainLogicNode, args)
