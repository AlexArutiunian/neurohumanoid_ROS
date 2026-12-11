import json
import time
import uuid
from threading import Lock

from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from g1_interfaces.action import ExecuteMotion
from g1_interfaces.srv import ReserveArm
from ..utils.common import finish, result, run, wait_result


EXECUTE_ACTION = 7106
WAVE_UNDER_HEAD = 25


class ArmControlNode(Node):
    def __init__(self):
        super().__init__('arm_control')
        self.declare_parameter('dry_run', True)
        self.dry_run = self.get_parameter('dry_run').value
        self.lock = Lock()
        self.last_request = float('-inf')
        self.reply_code = None
        self.request_id = None
        group = ReentrantCallbackGroup()
        self.tracker = self.create_client(
            ReserveArm, '/loco/reserve_arm', callback_group=group)

        if not self.dry_run:
            # тот же интерфейс прошивки, что в ros_wave.py у Сергея
            from unitree_api.msg import Request, Response
            self.request_type = Request
            self.publisher = self.create_publisher(Request, '/api/arm/request', 1)
            self.subscription = self.create_subscription(
                Response, '/api/arm/response', self.on_response, 10,
                callback_group=group)

        self.server = ActionServer(
            self, ExecuteMotion, '/arm_control/execute_motion', self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=lambda _: CancelResponse.REJECT,
            callback_group=group)

    def accept_goal(self, goal):
        if goal.motion_name != 'wave_under_head' or not goal.reservation_id:
            return GoalResponse.REJECT
        if not self.lock.acquire(blocking=False):
            return GoalResponse.REJECT
        if time.monotonic() - self.last_request < 7:
            self.lock.release()
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_response(self, message):
        identity = message.header.identity
        if identity.id == self.request_id and identity.api_id == EXECUTE_ACTION:
            self.reply_code = message.header.status.code

    def execute(self, goal):
        try:
            # повторная проверка, чтобы прямой вызов не обошёл приоритет трекера
            request = ReserveArm.Request()
            request.reservation_id = goal.request.reservation_id
            request.acquire = True
            if not self.tracker.service_is_ready():
                return finish(goal, result(ExecuteMotion, 'controller_unavailable'))
            if not wait_result(self.tracker.call_async(request), 4.0).success:
                return finish(goal, result(ExecuteMotion, 'tracking_priority'))

            if self.dry_run:
                time.sleep(0.5)
                return finish(goal, result(ExecuteMotion, 'simulated',
                                           'no hardware command sent', 0))
            deadline = time.monotonic() + 3
            while not (self.publisher.get_subscription_count()
                       and self.count_publishers('/api/arm/response')):
                if time.monotonic() >= deadline:
                    return finish(goal, result(ExecuteMotion, 'controller_unavailable'))
                time.sleep(0.05)

            request = self.request_type()
            self.request_id = uuid.uuid4().int & ((1 << 63) - 1)
            self.reply_code = None
            request.header.identity.id = self.request_id
            request.header.identity.api_id = EXECUTE_ACTION
            request.parameter = json.dumps({'data': WAVE_UNDER_HEAD})
            self.last_request = time.monotonic()
            self.publisher.publish(request)

            deadline = time.monotonic() + 3
            while self.reply_code is None:
                if time.monotonic() >= deadline:
                    return finish(goal, result(ExecuteMotion, 'unconfirmed',
                                               'request may have reached controller'))
                time.sleep(0.05)
            code = self.reply_code
            status = 'accepted' if code == 0 else 'rejected'
            return finish(goal, result(ExecuteMotion, status,
                                       'controller response, not motion completion', code))
        except Exception as exc:
            self.get_logger().error(str(exc))
            return finish(goal, result(ExecuteMotion, 'unconfirmed', str(exc)))
        finally:
            self.request_id = None
            self.lock.release()


def main(args=None):
    run(ArmControlNode, args)
