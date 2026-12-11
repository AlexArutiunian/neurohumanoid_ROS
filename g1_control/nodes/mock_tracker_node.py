from rclpy.node import Node
from std_srvs.srv import SetBool

from g1_interfaces.srv import ReserveArm
from ..utils.common import run
from ..utils.priority import ArmReservation


class MockTrackerNode(Node):
    # тестовый трекер, не подключается к роботу
    def __init__(self):
        super().__init__('mock_tracker')
        self.tracking = False
        self.reservation = ArmReservation()
        self.create_service(ReserveArm, '/loco/reserve_arm', self.reserve)
        self.create_service(SetBool, '/loco/mock_tracking', self.set_tracking)

    def reserve(self, request, response):
        if request.acquire:
            response.success = self.reservation.acquire(
                request.reservation_id, self.tracking)
        else:
            response.success = self.reservation.release(request.reservation_id)
        response.message = 'ok' if response.success else 'tracking or arm busy'
        return response

    def set_tracking(self, request, response):
        if request.data and not self.reservation.can_track():
            response.message = 'arm reserved'
            return response
        self.tracking = request.data
        response.success = True
        response.message = 'tracking' if self.tracking else 'idle'
        return response


def main(args=None):
    run(MockTrackerNode, args)
