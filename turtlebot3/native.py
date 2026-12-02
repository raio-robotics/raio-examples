"""Run the TurtleBot3 navigation stack in Raio over Gazebo Transport."""

import argparse
from collections import deque
import json
from math import dist, isfinite
from pathlib import Path
from time import monotonic, time

import raio

from navigation import Controller, Grid, angle, map_pose
from turtlebot3_nav.frames import NS, quaternion_yaw, stamp_ns
from turtlebot3_nav.transport import GazeboLink

TICK = raio.Time(50_000_000)
STOP_DISTANCE = 0.26
SENSOR_TIMEOUT = 0.75


def make_nodes(route, map_file, output, use_nav2=False):
    class GazeboTransport(raio.Node):
        sensors = raio.OutputPort[tuple]()
        velocity = raio.InputPort[tuple]()

        @raio.task
        async def exchange(self):
            odometry = deque(maxlen=45)
            laser = None
            deadline = monotonic() + 12
            with GazeboLink() as transport:
                while True:
                    await raio.wait(TICK)
                    _, messages, new_scan = transport.poll()
                    for message, received in messages:
                        p, q = message.pose.position, message.pose.orientation
                        pose = p.x, p.y, quaternion_yaw(q)
                        odometry.append((pose, stamp_ns(message.header.stamp) / NS, received))
                    if new_scan is not None:
                        message, received = new_scan
                        ranges = (
                            radius for i, radius in enumerate(message.ranges)
                            if isfinite(radius) and radius > 0
                            and abs(angle(message.angle_min + i * message.angle_step)) <= 0.45
                        )
                        measurement = None
                        if use_nav2:
                            measurement = (
                                stamp_ns(message.header.stamp) / NS,
                                (tuple(message.ranges), message.angle_min, message.angle_step,
                                 message.range_min, message.range_max),
                            )
                        laser = min(ranges, default=float("inf")), received, measurement
                    if not odometry or laser is None:
                        if monotonic() > deadline:
                            raise RuntimeError("Gazebo did not publish both /odom and /scan")
                        continue

                    pose, stamp, received = odometry[-1]
                    clearance, scanned, measurement = laser
                    fresh = monotonic() - min(received, scanned) < SENSOR_TIMEOUT
                    packet = pose, stamp, clearance, fresh
                    if use_nav2:
                        scan_stamp, reading = measurement
                        scan_odom = min(odometry, key=lambda row: abs(row[1] - scan_stamp))[0]
                        packet = (*packet, (scan_stamp, scan_odom, reading))
                    self.sensors.set(packet)
                    linear, angular, finished = await self.velocity
                    transport.publish((linear, 0.0, angular))
                    if finished:
                        break

    class OdometryLocalization(raio.Node):
        sensors = raio.InputPort[tuple]()
        localization = raio.OutputPort[tuple]()

        @raio.task
        async def locate(self):
            origin = None
            async for odom, stamp, clearance, fresh in self.sensors:
                if origin is None:
                    origin = odom
                pose = map_pose(odom, origin, route["initial"])
                self.localization.set((pose, stamp, clearance, fresh))

    class RouteNavigation(raio.Node):
        localization = raio.InputPort[tuple]()
        requested_velocity = raio.OutputPort[tuple]()

        @raio.task
        async def navigate(self):
            controller = Controller(Grid(map_file, navfn=use_nav2), route["goals"])
            trajectory, goals = [], []
            wall_start = sim_start = None
            async for pose, stamp, clearance, fresh in self.localization:
                if wall_start is None:
                    wall_start, sim_start = time(), stamp
                    print("Navigation started", flush=True)
                if not trajectory or stamp != trajectory[-1][0]:
                    trajectory.append((stamp, *pose))
                if fresh:
                    linear, angular, reached = controller.update(pose)
                else:
                    linear, angular, reached = 0.0, 0.0, False
                if reached:
                    goal = route["goals"][len(goals)]
                    goals.append({"target": goal, "pose": pose, "sim_seconds": stamp - sim_start})
                    print(f"Reached goal {len(goals)} at x={pose[0]:.2f}, y={pose[1]:.2f}", flush=True)
                finished = len(goals) == len(route["goals"])
                self.requested_velocity.set((linear, angular, clearance, fresh, finished))
                if finished:
                    result = {
                        "mode": "raio-nav2" if use_nav2 else "native",
                        "goals": goals,
                        "trajectory": trajectory,
                        "path_length_m": sum(dist(a[1:3], b[1:3]) for a, b in zip(trajectory, trajectory[1:])),
                        "sim_seconds": stamp - sim_start,
                        "wall_started_epoch": wall_start,
                        "wall_finished_epoch": time(),
                    }
                    result["wall_seconds"] = result["wall_finished_epoch"] - wall_start
                    partial = output.with_suffix(".tmp")
                    partial.write_text(json.dumps(result, indent=2) + "\n")
                    partial.replace(output)
                    break

    class ObstacleGuard(raio.Node):
        requested_velocity = raio.InputPort[tuple]()
        velocity = raio.OutputPort[tuple]()

        @raio.task
        async def guard(self):
            async for linear, angular, clearance, fresh, finished in self.requested_velocity:
                if not fresh:
                    linear, angular = 0.0, 0.0
                elif clearance < STOP_DISTANCE:
                    linear = 0.0
                self.velocity.set((linear, angular, finished))
                if finished:
                    break

    transport = GazeboTransport()
    if use_nav2:
        from raio_navigation2 import amcl_node

        grid = Grid(map_file)
        map_spec = (grid.occupancy, grid.width, grid.height, grid.resolution, grid.origin)
        localization = amcl_node(map_spec, route["initial"], (-0.064, 0.0, 0.0))
    else:
        localization = OdometryLocalization()
    navigation = RouteNavigation()
    safety = ObstacleGuard()
    raio.connect(transport.sensors, localization.sensors, physical=True)
    raio.connect(localization.localization, navigation.localization, physical=True)
    raio.connect(navigation.requested_velocity, safety.requested_velocity, physical=True)
    raio.connect(safety.velocity, transport.velocity, physical=True)
    return transport, localization, navigation, safety


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("route", type=Path)
    parser.add_argument("map", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--diagram", type=Path)
    parser.add_argument("--nav2", action="store_true")
    args = parser.parse_args()
    nodes = make_nodes(json.loads(args.route.read_text()), args.map, args.output, args.nav2)
    if args.diagram:
        raio.diagram(args.diagram, *nodes)
        return
    raio.run(*nodes)


if __name__ == "__main__":
    main()
