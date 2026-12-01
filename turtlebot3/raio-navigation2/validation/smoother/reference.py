"""Record the configured stock smoother through acceleration, reversal, and timeout."""

import json
from pathlib import Path
import sys
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import ChangeState
from rosgraph_msgs.msg import Clock


def poll(node, predicate, label, duration=6):
    deadline = monotonic() + duration
    while monotonic() < deadline:
        if predicate():
            return
        rclpy.spin_once(node, timeout_sec=0.05)
    raise TimeoutError(label)


def main():
    rclpy.init(args=[])
    node = rclpy.create_node("smoother_fixture")
    publisher = node.create_publisher(Twist, "/cmd_vel", 10)
    clock = node.create_publisher(Clock, "/clock", 10)
    observed = []

    def record(command):
        observed.append((command.linear.x, command.linear.y, command.angular.z))

    subscription = node.create_subscription(Twist, "/cmd_vel_smoothed", record, 10)
    lifecycle = node.create_client(ChangeState, "/velocity_smoother/change_state")
    if not lifecycle.wait_for_service(timeout_sec=10):
        raise RuntimeError("Stock smoother lifecycle service is unavailable")
    for state in (1, 3):
        request = ChangeState.Request()
        request.transition.id = state
        task = lifecycle.call_async(request)
        poll(node, task.done, f"lifecycle transition {state}")
        assert task.result().success
    poll(node, lambda: publisher.get_subscription_count() > 0, "command subscription")
    poll(node, lambda: clock.get_subscription_count() > 0, "clock subscription")

    def set_time(second):
        message = Clock()
        message.clock.sec = second
        for _ in range(7):
            clock.publish(message)
            rclpy.spin_once(node, timeout_sec=0.05)

    def record_phase(command, stop):
        prior = observed[-1] if observed else (0.0, 0.0, 0.0)
        observed.clear()
        if command is not None:
            message = Twist()
            message.linear.x, message.linear.y, message.angular.z = command
            publisher.publish(message)
        poll(node, lambda: bool(observed) and observed[-1] == stop, f"target command {stop}")
        start = next(index for index, value in enumerate(observed) if value != prior)
        return observed[start:].copy()

    set_time(10)
    first = record_phase((0.8, 0.0, 2.5), (0.5, 0.0, 2.0))
    second = record_phase((-0.4, 0.0, -0.8), (-0.4, 0.0, -0.8))
    prior = observed[-1]
    observed.clear()
    message = Clock()
    message.clock.sec = 12
    clock.publish(message)
    poll(node, lambda: bool(observed) and observed[-1] == (0.0, 0.0, 0.0), "command timeout")
    start = next(index for index, value in enumerate(observed) if value != prior)
    third = observed[start:].copy()
    observed.clear()
    deadline = monotonic() + 0.25
    while monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.025)
    if observed:
        raise ValueError("Stock smoother published again after the timeout stop")
    result = [
        dict(label="acceleration and clipping", clock=10, command=(0.8, 0.0, 2.5), frames=first),
        dict(label="direction reversal", clock=10, command=(-0.4, 0.0, -0.8), frames=second),
        dict(label="timeout and silence", clock=12, command=None, frames=third, silence=True),
    ]
    Path(sys.argv[1]).write_text(json.dumps(result, indent=2) + "\n")
    print("Captured stock Nav2 smoother traces", [len(row["frames"]) for row in result], flush=True)
    node.destroy_subscription(subscription)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
