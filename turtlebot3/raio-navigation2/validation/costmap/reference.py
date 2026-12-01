"""Feed the stock Nav2 costmap node two fixed occupancy grids."""

from pathlib import Path
import sys
from time import monotonic

import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_ros import StaticTransformBroadcaster


def await_condition(node, condition, label):
    end = monotonic() + 12
    while monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if condition():
            return
    raise TimeoutError(label)


def main():
    output = Path(sys.argv[1])
    rclpy.init(args=[])
    node = rclpy.create_node("inflation_fixture")
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(OccupancyGrid, "/map", qos)
    transforms = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id = "map"
    transform.child_frame_id = "base_link"
    transform.transform.rotation.w = 1.0
    transforms.sendTransform(transform)
    latest = None

    def receive(grid):
        nonlocal latest
        latest = grid

    lifecycle = node.create_client(ChangeState, "/costmap/change_state")
    if not lifecycle.wait_for_service(timeout_sec=10):
        raise RuntimeError("Stock costmap lifecycle service is unavailable")

    def transition(state):
        request = ChangeState.Request()
        request.transition.id = state
        result = lifecycle.call_async(request)
        await_condition(node, result.done, f"transition {state}")
        if not result.result().success:
            raise RuntimeError(f"Costmap lifecycle transition {state} failed")

    transition(1)

    def raw_topics():
        return [name for name, types in node.get_topic_names_and_types()
                if name.endswith("costmap_raw") and "nav2_msgs/msg/Costmap" in types]

    await_condition(node, raw_topics, "raw Nav2 costmap publisher")
    topic, = raw_topics()
    print(f"Recording {topic}", flush=True)
    subscriber = node.create_subscription(Costmap, topic, receive, qos)
    side = 64
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.width = grid.info.height = side
    grid.info.resolution = 0.05
    grid.info.origin.position.x = grid.info.origin.position.y = -1.6
    grid.info.origin.orientation.w = 1.0

    for label, obstacles in (
        ("two-obstacles", [(12, 18), (39, 45)]),
        ("moved-obstacle", [(2, 8), (58, 54), (58, 55)]),
    ):
        cells = [0] * side**2
        for row in range(13):
            for column in range(26):
                cells[row * side + column] = -1
        for x, y in obstacles:
            cells[y * side + x] = 100
        grid.data = cells
        grid.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(grid)
        if label == "two-obstacles":
            transition(3)
        latest = None
        await_condition(
            node, lambda: latest is not None and len(latest.data) == side**2 and
            all(latest.data[y * side + x] == 254 for x, y in obstacles), label,
        )
        raw = bytes({-1: 255, 0: 0, 100: 254}[cell] for cell in cells)
        (output / f"{label}.input").write_bytes(raw)
        (output / f"{label}.ros.bin").write_bytes(bytes(latest.data))
        print(f"{label} captured from stock Nav2", flush=True)
    node.destroy_subscription(subscriber)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
