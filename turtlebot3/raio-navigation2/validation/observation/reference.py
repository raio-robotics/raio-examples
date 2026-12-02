"""Record stock Nav2 obstacle and voxel grids for stamped point-cloud observations."""

import argparse
import json
from math import cos, sin
from pathlib import Path
import struct
from time import monotonic

import rclpy
from geometry_msgs.msg import TransformStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.msg import Costmap, VoxelGrid
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import TransformBroadcaster


CASES = [
    dict(pose=(0.35, 0.44, 0.2), origin=(0.35, 0.44, 0.17), points=[
        (1.23, 0.63, 0.17), (-0.57, 0.24, 0.17), (0.65, -0.46, 0.29),
        (2.94, 1.37, 0.17), (1.33, 1.21, 2.7),
    ]),
    dict(pose=(0.35, 0.44, 0.2), origin=(0.35, 0.44, 0.17), points=[
        (1.63, 0.72, 0.17), (-0.91, 0.15, 0.17), (0.72, -0.71, 0.33),
        (0.45, 1.21, 0.23),
    ]),
    dict(pose=(0.81, -0.32, -0.32), origin=(0.81, -0.32, 0.21), points=[
        (1.38, 0.21, 0.21), (0.42, -1.04, 0.21), (-0.44, -0.66, 0.27),
        (1.53, -0.79, 0.37), (1.98, 0.54, 0.18),
    ]),
]


def pump(node, predicate, label, timeout=10):
    deadline = monotonic() + timeout
    while monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
        if predicate():
            return
    raise TimeoutError(label)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--voxel", action="store_true")
    parser.add_argument("--composed", action="store_true")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node("observation_fixture")
    tf = TransformBroadcaster(node)
    current_case = CASES[0]
    clouds = node.create_publisher(PointCloud2, "/fixture_cloud", 10)
    lifecycle = node.create_client(ChangeState, "/costmap/change_state")
    costmap, voxel_grid = [], []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    frame = "odom" if args.voxel else "map"

    def broadcast(case):
        robot = TransformStamped()
        robot.header.frame_id, robot.child_frame_id = frame, "base_link"
        x, y, yaw = case["pose"]
        robot.transform.translation.x, robot.transform.translation.y = x, y
        robot.transform.rotation.z, robot.transform.rotation.w = sin(yaw / 2), cos(yaw / 2)
        sensor = TransformStamped()
        sensor.header.frame_id, sensor.child_frame_id = frame, "fixture_sensor"
        t = sensor.transform.translation
        t.x, t.y, t.z = case["origin"]
        sensor.transform.rotation.w = 1.0
        robot.header.stamp = sensor.header.stamp = node.get_clock().now().to_msg()
        tf.sendTransform([robot, sensor])
        return sensor.header.stamp

    def transition(state):
        request = ChangeState.Request()
        request.transition.id = state
        result = lifecycle.call_async(request)
        pump(node, result.done, f"lifecycle transition {state}")
        if not result.result().success:
            raise RuntimeError(f"stock lifecycle transition {state} failed")

    node.create_timer(0.02, lambda: broadcast(current_case))
    broadcast(current_case)
    if not lifecycle.wait_for_service(timeout_sec=10):
        raise RuntimeError("Stock costmap did not start")
    static_map = None
    if args.composed and not args.voxel:
        static_publisher = node.create_publisher(OccupancyGrid, "/map", latched)
        static_map = OccupancyGrid()
        static_map.header.frame_id = "map"
        static_map.info.width = static_map.info.height = 60
        static_map.info.resolution = 0.05
        static_map.info.origin.position.x = static_map.info.origin.position.y = -1.5
        static_map.info.origin.orientation.w = 1.0
        cells = [0] * 3600
        for y in range(8, 53):
            cells[y * 60 + 11] = 100
        for y in range(10):
            for x in range(25):
                cells[y * 60 + x] = -1
        static_map.data = cells
        static_publisher.publish(static_map)
    transition(1)
    topics = {}
    def discover():
        topics.update({type_: name for name, types in node.get_topic_names_and_types()
                       for type_ in types if name.endswith(("costmap_raw", "voxel_grid"))})
        return ("nav2_msgs/msg/Costmap" in topics and
                (not args.voxel or "nav2_msgs/msg/VoxelGrid" in topics))
    pump(node, discover, "stock costmap topics")
    node.create_subscription(Costmap, topics["nav2_msgs/msg/Costmap"], costmap.append, latched)
    if args.voxel:
        node.create_subscription(VoxelGrid, topics["nav2_msgs/msg/VoxelGrid"], voxel_grid.append, 10)
    transition(3)
    pump(node, lambda: clouds.get_subscription_count() > 0, "input cloud subscription")
    results = []
    # A rolling grid can move while the last scan is still buffered. Exercise the
    # pose update by itself before delivering a new cloud at the changed pose.
    moved = dict(CASES[1], pose=CASES[2]["pose"], reuse_previous=True)
    test_cases = [*CASES[:2], moved, CASES[2]]
    for index, case in enumerate(test_cases):
        current_case = case
        warmup = monotonic() + 0.33
        while index >= 2 and monotonic() < warmup:
            rclpy.spin_once(node, timeout_sec=0.02)
        message = PointCloud2()
        message.header.frame_id = frame
        message.width = len(case["points"])
        message.height = 1
        message.fields = [
            PointField(name=axis, offset=4*i, datatype=PointField.FLOAT32, count=1)
            for i, axis in enumerate("xyz")
        ]
        message.point_step = 12
        message.row_step = 12 * message.width
        message.data = b"".join(struct.pack("<fff", *point) for point in case["points"])
        message.is_dense = True
        # Align the observation with an exact TF sample for both stacks.
        # Reusing the stamp also avoids accumulating interpolation-dependent rays.
        message.header.stamp = broadcast(case)
        costmap.clear()
        voxel_grid.clear()
        deadline = monotonic() + 1.0
        while monotonic() < deadline:
            if not case.get("reuse_previous"):
                clouds.publish(message)
            rclpy.spin_once(node, timeout_sec=0.1)
        if not costmap or (args.voxel and not voxel_grid):
            raise RuntimeError(f"No stock snapshot of scenario {index}")
        grid = costmap[-1]
        size = grid.metadata.size_x, grid.metadata.size_y
        origin = grid.metadata.origin.position.x, grid.metadata.origin.position.y
        costs = bytes(grid.data)
        if len(costs) != size[0] * size[1] or 254 not in costs:
            raise RuntimeError(f"Stock costmap did not mark any obstacle for scenario {index}")
        row = dict(case, size=size, map_origin=origin, costs=costs.hex())
        if args.voxel:
            row["voxels"] = list(voxel_grid[-1].data)
        results.append(row)
        print(f"Captured frame {index} {size} origin {origin}", flush=True)
    payload = {"frames": results, "composed": args.composed,
               "static_map": list(static_map.data) if static_map else None}
    args.output.write_text(json.dumps(payload, indent=2) + "\n")
    transition(4)
    transition(2)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
