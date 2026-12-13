import json
import uuid
from concurrent.futures import Future

from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger

from soarm_interfaces.action import ExecuteTool
from soarm_interfaces.srv import GetSnapshot
from ..utils.common import run


class DuplexNode(Node):
    # голосовой движок подключается отдельно
    # здесь только интерфейс function calling через MainLogic
    def __init__(self):
        super().__init__('duplex')
        self.tools = ActionClient(self, ExecuteTool, '/main_logic/execute_tool')
        self.context = self.create_client(Trigger, '/presentation/get_context')
        self.camera = self.create_client(GetSnapshot, '/camera/get_snapshot')
        self.errors = self.create_publisher(String, '/duplex/error', 10)
        self.create_service(Trigger, '~/test_wave', self.test_wave)

    def get_context(self):
        return self.context.call_async(Trigger.Request())

    def get_snapshot(self):
        return self.camera.call_async(GetSnapshot.Request())

    def request_tool(self, call_id, name, arguments):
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
                pending.set_result({'status': reply.status, 'code': reply.code,
                                    'message': reply.message})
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
            self.tools.send_goal_async(goal).add_done_callback(on_goal)
        except Exception as exc:
            failed(exc)
        return pending

    def test_wave(self, request, response):
        future = self.request_tool(str(uuid.uuid4()), 'wave_hand', {'intent': 'requested'})
        future.add_done_callback(lambda f: self.get_logger().info(str(f.result())))
        response.success = True
        response.message = 'test submitted; see duplex log for result'
        return response


def main(args=None):
    run(DuplexNode, args)
