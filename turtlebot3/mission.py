"""Drive the ROS 2 Nav2 reference through the example route."""

import argparse
import json
import math
from contextlib import contextmanager
from pathlib import Path
from time import monotonic, perf_counter_ns

from turtlebot3_nav.results import SUCCEEDED, read_route, verify_mission, write_mission


def yaw_quaternion(pose, yaw):
    pose.orientation.z = math.sin(yaw / 2)
    pose.orientation.w = math.cos(yaw / 2)


class Nav2:
    def __init__(self):
        import rclpy
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
        from lifecycle_msgs.srv import GetState
        from nav2_msgs.action import NavigateToPose
        from nav2_msgs.srv import ManageLifecycleNodes
        from nav_msgs.msg import Odometry
        from rclpy.action import ActionClient
        from rclpy.parameter import Parameter
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        from std_srvs.srv import Trigger

        self.rclpy = rclpy
        self.node = rclpy.create_node(
            "mission_supervisor", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.navigate_type = NavigateToPose
        self.pose_type = PoseWithCovarianceStamped
        self.state_type = GetState
        self.navigator = ActionClient(self.node, NavigateToPose, "navigate_to_pose")
        self.lifecycle = {
            name: self.node.create_client(GetState, f"{name}/get_state")
            for name in ("map_server", "amcl", "planner_server", "controller_server", "bt_navigator")
        }
        self.startup_type = ManageLifecycleNodes
        self.managers = {
            name: self.node.create_client(
                ManageLifecycleNodes, f"lifecycle_manager_{name}/manage_nodes"
            )
            for name in ("localization", "navigation")
        }
        self.active_type = Trigger
        self.navigation_active = self.node.create_client(
            Trigger, "lifecycle_manager_navigation/is_active"
        )
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.initial_pose = self.node.create_publisher(PoseWithCovarianceStamped, "initialpose", 10)
        self.node.create_subscription(PoseWithCovarianceStamped, "amcl_pose", self.on_pose, durable)
        self.node.create_subscription(Odometry, "odom", self.on_odom, qos_profile_sensor_data)
        self.node.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)
        self.node.create_subscription(Twist, "cmd_vel_smoothed", self.on_command, qos_profile_sensor_data)
        self.have_pose = False
        self.scans = 0
        self.commands = 0
        self.odom_distance_m = 0.0
        self.prev_odom = None

    def on_pose(self, _message):
        self.have_pose = True

    def on_odom(self, message):
        point = message.pose.pose.position
        current = point.x, point.y
        if self.prev_odom is not None:
            self.odom_distance_m += math.dist(self.prev_odom, current)
        self.prev_odom = current

    def on_scan(self, _message):
        self.scans += 1

    def on_command(self, _message):
        self.commands += 1

    def wait(self, predicate, deadline, description):
        while not predicate():
            if monotonic() >= deadline:
                raise TimeoutError(f"Timed out waiting for {description}")
            self.rclpy.spin_once(self.node, timeout_sec=0.1)

    def wait_active(self, name, deadline):
        client = self.lifecycle[name]
        self.wait(client.service_is_ready, deadline, f"{name} lifecycle service")
        while monotonic() < deadline:
            request = client.call_async(self.state_type.Request())
            self.wait(request.done, deadline, f"{name} lifecycle state")
            if request.result().current_state.label == "active":
                return
            self.rclpy.spin_once(self.node, timeout_sec=0.25)
        raise TimeoutError(f"Timed out waiting for {name} to activate")

    def startup(self, stack, required_nodes, deadline):
        manager = self.managers[stack]
        for name in required_nodes:
            self.wait(self.lifecycle[name].service_is_ready, deadline, f"{name} lifecycle service")
        self.wait(manager.service_is_ready, deadline, f"{stack} management service")
        request = self.startup_type.Request(command=self.startup_type.Request.STARTUP)
        future = manager.call_async(request)
        self.wait(future.done, deadline, f"{stack} startup result")
        if not future.result().success:
            raise RuntimeError(f"The {stack} lifecycle manager failed to activate its nodes")

    def start(self, initial, expected_publisher):
        deadline = monotonic() + 100
        self.startup("localization", ("map_server", "amcl"), deadline)
        self.wait_active("amcl", deadline)
        self.wait(lambda: self.scans and self.prev_odom, deadline, "Gazebo scan and odometry")

        x, y, yaw = initial
        pose = self.pose_type()
        pose.header.frame_id = "map"
        pose.pose.pose.position.x = x
        pose.pose.pose.position.y = y
        yaw_quaternion(pose.pose.pose, yaw)
        pose.pose.covariance[0] = 0.25
        pose.pose.covariance[7] = 0.25
        pose.pose.covariance[35] = (math.pi / 12) ** 2
        while not self.have_pose and monotonic() < deadline:
            pose.header.stamp = self.node.get_clock().now().to_msg()
            self.initial_pose.publish(pose)
            retry_at = min(deadline, monotonic() + 1)
            while not self.have_pose and monotonic() < retry_at:
                self.rclpy.spin_once(self.node, timeout_sec=0.1)
        if not self.have_pose:
            raise TimeoutError("Timed out waiting for AMCL localized pose")
        self.startup("navigation", ("planner_server", "controller_server", "bt_navigator"), deadline)
        self.wait_active("bt_navigator", deadline)
        self.wait(self.navigator.server_is_ready, deadline, "navigation action server")
        self.wait(self.navigation_active.service_is_ready, deadline, "Nav2 startup service")
        while monotonic() < deadline:
            active = self.navigation_active.call_async(self.active_type.Request())
            self.wait(active.done, deadline, "Nav2 startup status")
            if active.result().success:
                break
            self.rclpy.spin_once(self.node, timeout_sec=0.25)
        else:
            raise TimeoutError("Nav2 startup did not complete")
        warmup_end = self.node.get_clock().now().nanoseconds + 1_000_000_000
        self.wait(
            lambda: self.node.get_clock().now().nanoseconds >= warmup_end,
            deadline, "one second of active simulation",
        )
        self.wait(
            lambda: self.smoothed_publishers() == [expected_publisher],
            deadline, f"exclusive smoothed command publisher {expected_publisher}",
        )

    def smoothed_publishers(self):
        return [
            endpoint.node_name
            for endpoint in self.node.get_publishers_info_by_topic("/cmd_vel_smoothed")
        ]

    def drive(self, point):
        x, y, yaw = point
        goal = self.navigate_type.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        yaw_quaternion(goal.pose.pose, yaw)
        track = []

        def feedback(message):
            pos = message.feedback.current_pose.pose.position
            track.append([pos.x, pos.y])

        deadline = monotonic() + 90
        start = perf_counter_ns()
        sim_start = self.node.get_clock().now().nanoseconds
        odom_start = self.odom_distance_m
        scans_start = self.scans
        commands_start = self.commands
        sent = self.navigator.send_goal_async(goal, feedback_callback=feedback)
        self.wait(sent.done, deadline, "goal acknowledgment")
        handle = sent.result()
        if not handle.accepted:
            raise RuntimeError(f"Nav2 rejected goal {point}")
        result_future = handle.get_result_async()
        self.wait(result_future.done, deadline, "navigation result")
        result = result_future.result()
        return {
            "goal": list(point),
            "status": result.status,
            "error_code": result.result.error_code,
            "wall_s": (perf_counter_ns() - start) / 1e9,
            "sim_s": (self.node.get_clock().now().nanoseconds - sim_start) / 1e9,
            "odom_distance_m": self.odom_distance_m - odom_start,
            "scan_count": self.scans - scans_start,
            "smoothed_command_count": self.commands - commands_start,
            "smoothed_command_publishers": self.smoothed_publishers(),
            "feedback_path_m": track,
        }

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.node.destroy_node()



def record_graph(node, output):
    from rclpy.action.graph import get_action_client_names_and_types_by_node
    from rclpy.action.graph import get_action_server_names_and_types_by_node
    from rclpy.node import NodeNameNonExistentError

    edges = {}
    for name, namespace in sorted(set(node.get_node_names_and_namespaces())):
        address = namespace.rstrip("/") + "/" + name
        try:
            edges[address] = {
                "publishers": node.get_publisher_names_and_types_by_node(name, namespace),
                "subscribers": node.get_subscriber_names_and_types_by_node(name, namespace),
                "action_servers": get_action_server_names_and_types_by_node(node, name, namespace),
                "action_clients": get_action_client_names_and_types_by_node(node, name, namespace),
            }
        except NodeNameNonExistentError:
            continue
    output.write_text(json.dumps(edges, indent=2) + "\n")

    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile
    import rclpy

    def save_map(message):
        info = message.info
        map_file = output.with_name("ros-map.json")
        map_file.write_text(json.dumps({
            "size": [info.width, info.height], "resolution": info.resolution,
            "origin": [info.origin.position.x, info.origin.position.y],
            "cells": list(message.data),
        }) + "\n")

    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = node.create_subscription(OccupancyGrid, "map", save_map, qos)
    deadline = monotonic() + 3.0
    try:
        while monotonic() < deadline and not output.with_name("ros-map.json").exists():
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_subscription(subscription)


@contextmanager
def open_nav2():
    import rclpy

    rclpy.init()
    try:
        with Nav2() as navigation:
            yield navigation
    finally:
        rclpy.try_shutdown()


def run(route, output, graph=None):
    results = []
    with open_nav2() as navigation:
        navigation.start(route["initial"], "velocity_smoother")
        if graph is not None:
            record_graph(navigation.node, graph)
        for point in route["goals"]:
            result = navigation.drive(point)
            results.append(result)
            write_mission(output, "ros", results)
            if result["status"] != SUCCEEDED:
                raise RuntimeError(f"Nav2 failed goal {point}: {result['status']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("route", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--graph", type=Path)
    args = parser.parse_args()
    route = read_route(args.route)
    run(route, args.output, args.graph)
    verify_mission(args.output, "ros", route["goals"])


if __name__ == "__main__":
    main()
