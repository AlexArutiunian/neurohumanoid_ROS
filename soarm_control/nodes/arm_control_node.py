from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from soarm_interfaces.action import ExecuteMotion
from soarm_interfaces.srv import ReserveArm
from ..utils.common import finish, result, run, wait_result


class ArmControlNode(Node):
    # здесь будет реализация жестов SO-ARM-101, моторы пока не подключены
    def __init__(self):
        super().__init__('arm_control')
        group = ReentrantCallbackGroup()
        self.tracker = self.create_client(ReserveArm, '/loco/reserve_arm', callback_group=group)
        self.server = ActionServer(
            self, ExecuteMotion, '/arm_control/execute_motion', self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=lambda _: CancelResponse.REJECT,
            callback_group=group)

    def accept_goal(self, goal):
        if goal.motion_name == 'wave_hand' and goal.reservation_id:
            return GoalResponse.ACCEPT
        return GoalResponse.REJECT

    def execute(self, goal):
        request = ReserveArm.Request()
        request.reservation_id = goal.request.reservation_id
        request.acquire = True
        try:
            if not self.tracker.service_is_ready():
                return finish(goal, result(ExecuteMotion, 'controller_unavailable'))
            reply = wait_result(self.tracker.call_async(request), 4.0)
            if not reply.success:
                return finish(goal, result(ExecuteMotion, 'tracking_priority', reply.message))
            return finish(goal, result(ExecuteMotion, 'simulated', 'no motor commands sent', 0))
        except Exception as exc:
            return finish(goal, result(ExecuteMotion, 'unconfirmed', str(exc)))


def main(args=None):
    run(ArmControlNode, args)
