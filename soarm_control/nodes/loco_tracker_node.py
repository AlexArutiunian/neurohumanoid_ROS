from threading import Lock

from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from soarm_interfaces.srv import ReserveArm
from ..utils.common import run
from ..utils.priority import ArmReservation


class LocoTrackerNode(Node):
    # заглушка трекера запястья, без команд моторам
    def __init__(self):
        super().__init__('loco_tracker')
        self.lock = Lock()
        self.reservation = ArmReservation()
        self.target = None
        self.create_subscription(PointStamped, '/cv/face_center', self.on_target,
                                 qos_profile_sensor_data)
        self.create_service(ReserveArm, '/loco/reserve_arm', self.reserve)

    def on_target(self, msg):
        with self.lock:
            self.target = msg

    def reserve(self, request, response):
        with self.lock:
            if request.acquire:
                # реальный контроллер должен сам проверять безопасную уступку
                response.success = self.reservation.acquire(request.reservation_id, can_yield=True)
            else:
                response.success = self.reservation.release(request.reservation_id)
        response.message = 'stub: no motor commands' if response.success else 'busy or invalid reservation'
        return response


def main(args=None):
    run(LocoTrackerNode, args)
