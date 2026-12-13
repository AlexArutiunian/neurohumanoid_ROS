from threading import Event

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy

# Every servo sample expires on the next tick. Never wait for a dead reader to acknowledge it.
TRACKING_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)


def wait_result(future, timeout):
    ready = Event()
    future.add_done_callback(lambda _: ready.set())
    if not ready.wait(timeout):
        raise TimeoutError('response timeout')
    return future.result()


def result(action, status, message='', code=-1):
    reply = action.Result()
    reply.success = status in ('completed', 'simulated', 'ok')
    reply.status = status
    reply.code = code
    reply.message = message
    return reply


def finish(goal, reply):
    if reply.success:
        goal.succeed()
    else:
        goal.abort()
    return reply


def run(node_class, args=None):
    rclpy.init(args=args)
    node = node_class()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
