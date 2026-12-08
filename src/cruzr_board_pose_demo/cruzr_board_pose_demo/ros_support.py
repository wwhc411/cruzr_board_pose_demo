from collections import deque
from functools import partial
import signal

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.signals import SignalHandlerOptions


LEFT_INPUT = '/board_demo/input/left/image_rect'
RIGHT_INPUT = '/board_demo/input/right/image_rect'


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def sensor_qos(reliability=QoSReliabilityPolicy.BEST_EFFORT):
    return QoSProfile(depth=10, reliability=reliability, durability=QoSDurabilityPolicy.VOLATILE)


class StereoPairer:
    def __init__(self, node, message_type, topics, profiles, max_skew_ns, callback):
        self.queues = (deque(maxlen=6), deque(maxlen=6))
        self.newest = [0, 0]
        self.max_skew_ns = max_skew_ns
        self.callback = callback
        self.subscriptions = [node.create_subscription(message_type, topic, partial(self.image, side), qos)
                              for side, (topic, qos) in enumerate(zip(topics, profiles))]

    def image(self, side, message):
        stamp = stamp_ns(message.header.stamp)
        if stamp <= 0:
            return
        if stamp < self.newest[side] - 1_000_000_000:
            for queue in self.queues:
                queue.clear()
            self.newest[:] = [0, 0]
        if stamp <= self.newest[side]:
            return
        self.newest[side] = stamp
        other = self.queues[1 - side]
        closest = min(other, key=lambda item: abs(item[0] - stamp), default=None)
        if closest is None or abs(closest[0] - stamp) > self.max_skew_ns:
            self.queues[side].append((stamp, message))
            return
        other.remove(closest)
        left, right = (message, closest[1]) if side == 0 else (closest[1], message)
        self.callback(left, right)


def run_node(node_type):
    exit_requested = False

    def stop(_signum, _frame):
        nonlocal exit_requested
        exit_requested = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    handlers = {kind: signal.signal(kind, stop) for kind in (signal.SIGINT, signal.SIGTERM)}
    executor = MultiThreadedExecutor(num_threads=3)
    node = None
    try:
        node = node_type()
        executor.add_node(node)
        while not exit_requested and rclpy.ok():
            executor.spin_once(timeout_sec=0.2)
    except ExternalShutdownException:
        pass
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
        for kind, handler in handlers.items():
            signal.signal(kind, handler)
