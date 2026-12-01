"""Bindings for the stock Nav2 stages used by NavigateToPose on Raio."""

import ctypes as ct
from enum import IntEnum
from pathlib import Path

from .mppi import _library, MppiOptimizer, BytePointer, DoublePointer


class Stage(IntEnum):
    PLAN = 0
    FOLLOW = 1
    CLEAR_GLOBAL = 2
    CLEAR_LOCAL = 3
    SPIN = 4
    WAIT = 5
    BACK_UP = 6


class Event(IntEnum):
    START = 0
    POLL = 1
    HALT = 2


triple = ct.c_double * 3
dispatch_type = ct.CFUNCTYPE(ct.c_int, ct.c_int, ct.c_int, ct.c_double, ct.c_double,
                            ct.POINTER(ct.c_uint16))


def _declare(library, declarations):
    for name, (result, arguments) in declarations.items():
        function = getattr(library, "raio_" + name)
        function.restype = result
        function.argtypes = arguments


class LiveNav2:
    def __init__(self, parameter_tree):
        self.config = parameter_tree
        controller = self.config["controller_server"]["ros__parameters"]
        local = self.costmap_config(True)
        settings = (
            local["resolution"], local["robot_radius"], local.get("footprint_padding", 0.01),
            local["inflation_layer"]["inflation_radius"],
            local["inflation_layer"]["cost_scaling_factor"], local.get("track_unknown_space", False),
            controller["general_goal_checker"]["xy_goal_tolerance"],
            local["robot_base_frame"].encode(),
        )
        parameter_keys = (
            "controller_frequency", "FollowPath", "general_goal_checker", "progress_checker",
            "min_x_velocity_threshold", "min_y_velocity_threshold", "min_theta_velocity_threshold",
            "failure_tolerance",
        )
        self.controller = MppiOptimizer({name: controller[name] for name in parameter_keys}, settings)
        self.lib = self.controller.lib
        pointer = ct.c_void_p
        integer = ct.c_uint
        _declare(self.lib, {
            "mppi_set_plan": (ct.c_int, [pointer, DoublePointer, ct.c_size_t, ct.c_bool,
                                        ct.c_int64, integer, integer]),
            "mppi_follow": (ct.c_int, [pointer, ct.c_int64, DoublePointer, DoublePointer, DoublePointer,
                                       BytePointer, integer, integer, ct.c_double, ct.c_double,
                                       DoublePointer]),
            "mppi_reset": (None, [pointer]),
            "navfn_world_plan": (ct.c_int, [BytePointer, integer, integer, ct.c_double,
                                           ct.c_double, ct.c_double, DoublePointer, DoublePointer,
                                           ct.c_double, ct.c_bool, ct.c_bool, ct.c_bool,
                                           DoublePointer, ct.c_size_t]),
        })
        self.planner = self.config["planner_server"]["ros__parameters"]["GridBased"]

    def costmap_config(self, local):
        name = "local_costmap" if local else "global_costmap"
        return self.config[name][name]["ros__parameters"]

    def close(self):
        self.controller.close()

    def plan(self, costs, size, origin, resolution, start, goal):
        capacity = max(size) * 4 + 1
        path = (triple * capacity)()
        data = (ct.c_ubyte * len(costs)).from_buffer_copy(costs)
        params = self.planner
        count = self.lib.raio_navfn_world_plan(
            data, *size, resolution, *origin, triple(*start), triple(*goal), params["tolerance"],
            params["use_astar"], params["allow_unknown"],
            params.get("use_final_approach_orientation", False), ct.cast(path, DoublePointer),
            capacity,
        )
        if count <= 0:
            return count, ()
        return 0, tuple(tuple(path[i]) for i in range(count))

    def set_path(self, path, start, now, size):
        points = (triple * len(path))(*(triple(*point) for point in path))
        self.controller._check(self.lib.raio_mppi_set_plan(
            self.controller.handle, ct.cast(points, DoublePointer), len(path), start, now, *size,
        ))

    def follow(self, now, pose, transform, speed, costs, size, origin):
        cells = (ct.c_ubyte * len(costs)).from_buffer_copy(costs)
        output = triple()
        status = self.lib.raio_mppi_follow(
            self.controller.handle, now, triple(*pose), triple(*transform), triple(*speed),
            cells, *size, *origin, output,
        )
        if status < 0:
            self.controller._check(status)
        return status, tuple(output)

    def reset(self):
        self.lib.raio_mppi_reset(self.controller.handle)


class CollisionMonitor:
    def __init__(self, radius, padding, count, horizon, step):
        self.lib = _library()
        pointer = ct.c_void_p
        number = ct.c_double
        _declare(self.lib, {
            "collision_monitor_create": (pointer, [number, number, ct.c_int, number, number]),
            "collision_monitor_destroy": (None, [pointer]),
            "collision_monitor_update": (
                ct.c_int, [pointer, DoublePointer, DoublePointer, ct.c_size_t, ct.c_bool, DoublePointer],
            ),
        })
        self.handle = self.lib.raio_collision_monitor_create(radius, padding, count, horizon, step)
        if not self.handle:
            raise RuntimeError("Cannot configure collision monitor")

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.lib.raio_collision_monitor_destroy(self.handle)
        self.handle = None

    def update(self, command, points, valid):
        data = (ct.c_double * (len(points) * 2))(*(v for point in points for v in point))
        velocity = triple()
        action = self.lib.raio_collision_monitor_update(
            self.handle, triple(*command), data, len(points), valid, velocity,
        )
        if action < 0:
            raise RuntimeError("Collision monitor failed to process laser data")
        return action, tuple(velocity)


class BehaviorTree:
    def __init__(self, action):
        self.lib = ct.CDLL(str(Path(__file__).with_name("libraio_nav2_bt.so")))
        _declare(self.lib, {
            "tree_create": (ct.c_void_p, [ct.c_char_p, dispatch_type]),
            "tree_destroy": (None, [ct.c_void_p]),
            "tree_tick": (ct.c_int, [ct.c_void_p, ct.c_uint64]),
            "tree_error": (ct.c_char_p, []),
        })

        def dispatch(stage, event, length, speed, error):
            try:
                status, error[0] = action(Stage(stage), Event(event), length, speed)
                return status
            except BaseException as exception:
                self.exception = exception
                return -1

        self.callback = dispatch_type(dispatch)
        self.exception = None
        xml = Path(__file__).with_name("navigate_to_pose_w_replanning_and_recovery.xml")
        self.handle = self.lib.raio_tree_create(str(xml).encode(), self.callback)
        if not self.handle:
            raise RuntimeError(self.lib.raio_tree_error().decode())

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.lib.raio_tree_destroy(self.handle)
        self.handle = None

    def tick(self, goal):
        status = self.lib.raio_tree_tick(self.handle, goal)
        if self.exception:
            raise self.exception
        if status < -1:
            raise RuntimeError(self.lib.raio_tree_error().decode())
        return status


class Recovery:
    def __init__(self, config, local):
        self.lib = _library()
        number, pointer, uint = ct.c_double, ct.c_void_p, ct.c_uint
        _declare(self.lib, {
            "recovery_create": (pointer, [DoublePointer]),
            "recovery_destroy": (None, [pointer]),
            "recovery_step": (ct.c_int, [
                pointer, ct.c_int, ct.c_bool, number, number, number, number,
                DoublePointer, BytePointer, uint, uint, number, number, number,
                DoublePointer, ct.POINTER(ct.c_uint16),
            ]),
        })
        numbers = (ct.c_double * 7)(
            local["robot_radius"], local.get("footprint_padding", 0.01),
            config["simulate_ahead_time"], config["cycle_frequency"],
            config["min_rotational_vel"], config["max_rotational_vel"], config["rotational_acc_lim"],
        )
        self.handle = self.lib.raio_recovery_create(numbers)
        if not self.handle:
            raise RuntimeError("Cannot configure Nav2 recoveries")

    def close(self):
        self.lib.raio_recovery_destroy(self.handle)
        self.handle = None

    def step(self, stage, start, length, speed, allowance, now, pose, costmap, resolution):
        costs, size, origin = costmap
        cells = (ct.c_ubyte * len(costs)).from_buffer_copy(costs)
        twist, error = triple(), ct.c_uint16()
        status = self.lib.raio_recovery_step(
            self.handle, int(stage), start, length, speed, allowance, now,
            triple(*pose), cells, *size, resolution, *origin, twist, ct.byref(error),
        )
        if status < -1:
            raise RuntimeError(f"Nav2 {stage.name} recovery failed")
        return status, error.value, tuple(twist)
