from rclpy.node import Node
from std_srvs.srv import SetBool

from g1_interfaces.srv import ReserveArm
from ..utils.common import run
from ..utils.priority import ArmReservation


class MockTrackerNode(Node):
    # тестовый трекер, не подключается к роботу
    def __init__(self):
        super().__init__('mock_tracker')
        self.motion_busy = False
        self.reservation = ArmReservation()
        self.create_service(ReserveArm, '/loco/reserve_arm', self.reserve)
        self.create_service(SetBool, '/loco/mock_tracking', self.set_tracking)

    def reserve(self, request, response):
        if request.acquire:
            response.success = self.reservation.acquire(
                request.reservation_id, can_yield=not self.motion_busy)
        else:
            response.success = self.reservation.release(request.reservation_id)
        response.message = 'ok' if response.success else 'motion busy or arm reserved'
        return response

    def set_tracking(self, request, response):
        if request.data and not self.reservation.can_move():
            response.message = 'arm reserved'
            return response
        self.motion_busy = request.data
        response.success = True
        response.message = 'motion busy' if self.motion_busy else 'can yield'
        return response


def main(args=None):
    run(MockTrackerNode, args)
