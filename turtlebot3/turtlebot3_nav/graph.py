"""Assemble the live Raio graph using the stock Nav2 parameters."""

from time import monotonic

import raio

from navigation import Grid
from raio_navigation2 import Amcl
from raio_navigation2.live import BehaviorTree, CollisionMonitor
from raio_navigation2.observation import ObservationCostmap
from raio_navigation2.smoother import VelocitySmoother

from .frames import NS, compose, inverse, transform_scan
from .gazebo import gazebo_transport
from .mission import NavigateToPose, NavigationSample


def make_nodes(route, parameters, map_file, output, sensor_mount):
    grid = Grid(map_file)
    map_spec = (grid.occupancy, grid.width, grid.height, grid.resolution, grid.origin)
    to_occupancy_grid = {255: 0, 1: 100, 0: -1}
    static_cells = tuple(to_occupancy_grid[cell] for cell in grid.occupancy)
    laser_xy_yaw, laser_height = sensor_mount
    bt = parameters["bt_navigator"]["ros__parameters"]
    local_config = parameters["local_costmap"]["local_costmap"]["ros__parameters"]
    global_config = parameters["global_costmap"]["global_costmap"]["ros__parameters"]
    collision = parameters["collision_monitor"]["ros__parameters"]
    polygon = collision["FootprintApproach"]
    speed_params = parameters["velocity_smoother"]["ros__parameters"]
    local_size = tuple(round(local_config[axis] / local_config["resolution"])
                       for axis in ("width", "height"))
    global_size = grid.width, grid.height

    class Nav2AMCL(raio.Node):
        sensors = raio.InputPort[tuple]()
        localized = raio.OutputPort[tuple]()

        @raio.task
        async def update(self):
            previous = None
            with Amcl(*map_spec, route["initial"], laser_xy_yaw) as amcl:
                async for sequence, now, pose, speed, scan in self.sensors:
                    at, scan_odom, reading = scan
                    if at != previous:
                        amcl.observe(scan_odom, reading)
                        previous = at
                    localized = amcl.pose(pose)
                    transform = compose(localized, inverse(pose))
                    self.localized.set((sequence, now, pose, speed, scan, localized, transform))

    class Nav2LayeredCostmaps(raio.Node):
        localized = raio.InputPort[tuple]()
        maps = raio.OutputPort[tuple]()
        clear = raio.InputPort[tuple]()

        @raio.task
        async def update(self):
            local_period = round(NS / local_config["update_frequency"])
            global_period = round(NS / global_config["update_frequency"])
            local_next = global_next = 0
            local_map = global_map = published_local = None
            publish_period = round(NS / local_config["publish_frequency"])
            publish_next = 0
            with ObservationCostmap(True, local_config.get("track_unknown_space", False),
                                    *local_size, local_config["resolution"], 0.0, 0.0,
                                    composed=True) as local, ObservationCostmap(
                                        False, global_config["track_unknown_space"], *global_size,
                                        global_config["resolution"], *grid.origin,
                                        composed=True, static_map=static_cells,
                                    ) as global_grid:
                async for sample in self.localized:
                    _, now, pose, _, scan, localized, transform = sample
                    _, scan_pose, reading = scan
                    odom_laser = compose(scan_pose, laser_xy_yaw)
                    if now >= local_next:
                        points = transform_scan(reading, odom_laser, laser_height)
                        origin, costs, _ = local.update(pose, (*odom_laser[:2], laser_height), points)
                        local_map = costs, local_size, origin
                        local_next = now + local_period
                        if now >= publish_next:
                            published_local = local_map
                            publish_next = now + publish_period
                    if now >= global_next:
                        map_laser = compose(transform, odom_laser)
                        points = transform_scan(reading, map_laser, laser_height)
                        origin, costs, _ = global_grid.update(
                            localized, (*map_laser[:2], laser_height), points,
                        )
                        global_map = costs, global_size, origin
                        global_next = now + global_period
                    self.maps.set((*sample, local_map, global_map, published_local))
                    clear_local, clear_global, finished = await self.clear
                    if clear_local:
                        local.clear()
                        local_next = 0
                    if clear_global:
                        global_grid.clear()
                        global_next = 0
                    if finished:
                        break

    class Nav2BehaviorTreeAndActionServers(raio.Node):
        maps = raio.InputPort[tuple]()
        command = raio.OutputPort[tuple]()
        clear = raio.OutputPort[tuple]()

        @raio.task
        async def navigate(self):
            execution = NavigateToPose(route, parameters, output)
            try:
                with BehaviorTree(execution.dispatch) as tree:
                    async for fields in self.maps:
                        sample = NavigationSample(*fields)
                        twist, finished = execution.tick(sample, tree)
                        self.clear.set((*execution.clears, finished))
                        self.command.set((
                            sample.sequence, sample.now_ns, sample.odom, sample.scan, twist, finished,
                        ))
                        if finished:
                            break
            finally:
                execution.close()

    class Nav2VelocitySmoother(raio.Node):
        command = raio.InputPort[tuple]()
        smoothed = raio.OutputPort[tuple]()

        @raio.task
        async def smooth(self):
            interval = 1 / speed_params["smoothing_frequency"]
            next_tick = 0.0
            with VelocitySmoother(
                speed_params["smoothing_frequency"], round(NS * speed_params["velocity_timeout"]),
                speed_params["min_velocity"], speed_params["max_velocity"],
                speed_params["max_accel"], speed_params["max_decel"],
                speed_params["deadband_velocity"], speed_params["scale_velocities"],
            ) as smoother:
                async for sequence, now, pose, scan, command, finished in self.command:
                    if command is not None:
                        smoother.set_command(now, command)
                    wall = monotonic()
                    output = None
                    if wall >= next_tick or finished:
                        output = smoother.tick(now)
                        next_tick = max(next_tick + interval, wall + 0.001)
                    self.smoothed.set((sequence, now, pose, scan, output, finished))

    class Nav2CollisionMonitor(raio.Node):
        smoothed = raio.InputPort[tuple]()
        motor = raio.OutputPort[tuple]()

        @raio.task
        async def filter(self):
            with CollisionMonitor(
                local_config["robot_radius"], local_config.get("footprint_padding", 0.01),
                polygon["min_points"], polygon["time_before_collision"],
                polygon["simulation_time_step"],
            ) as monitor:
                async for sequence, now, pose, scan, command, finished in self.smoothed:
                    safe = None
                    if command is not None:
                        at, scan_pose, reading = scan
                        valid = now - at <= collision["source_timeout"] * NS
                        relative = compose(inverse(pose), compose(scan_pose, laser_xy_yaw))
                        points = transform_scan(reading, relative, laser_height, include_maximum=True)
                        action, safe = monitor.update(command, tuple(p[:2] for p in points), valid)
                        if action and sequence % 50 == 0:
                            print(f"Collision monitor action {action} at {now / NS:.2f} s", flush=True)
                    self.motor.set((sequence, safe, finished))

    gz, amcl, maps, navigator, smoother, monitor = (
        gazebo_transport(bt["bt_loop_duration"]),
        Nav2AMCL(),
        Nav2LayeredCostmaps(),
        Nav2BehaviorTreeAndActionServers(),
        Nav2VelocitySmoother(), Nav2CollisionMonitor(),
    )
    for source, target in ((gz.sensors, amcl.sensors), (amcl.localized, maps.localized),
                           (maps.maps, navigator.maps), (navigator.clear, maps.clear),
                           (navigator.command, smoother.command),
                           (smoother.smoothed, monitor.smoothed), (monitor.motor, gz.motor)):
        raio.connect(source, target, physical=True)
    return gz, amcl, maps, navigator, smoother, monitor
