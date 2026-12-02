"""Use the upstream Navigation2 AMCL and NavFn cores with Raio."""

from ctypes import CDLL, POINTER, c_double, c_float, c_int, c_int8, c_uint8, c_void_p
from functools import cache
from math import cos, pi, sin
from pathlib import Path


@cache
def _library():
    lib = CDLL(str(Path(__file__).with_name("libraio_nav2.so")))
    integer, real = c_int, c_double
    reals = POINTER(real)
    lib.raio_amcl_create.argtypes = [
        POINTER(c_int8), integer, integer, real, real, real, reals, reals,
    ]
    lib.raio_amcl_create.restype = c_void_p
    lib.raio_amcl_destroy.argtypes = [c_void_p]
    lib.raio_amcl_destroy.restype = None
    lib.raio_amcl_update.argtypes = [
        c_void_p, reals, reals, integer, real, real, real, real, reals,
    ]
    lib.raio_amcl_update.restype = integer
    lib.raio_navfn_plan.argtypes = [
        POINTER(c_uint8), integer, integer, integer, integer, integer,
        integer, POINTER(c_float), integer,
    ]
    lib.raio_navfn_plan.restype = integer
    return lib


def _check_grid(cells, width, height):
    if width < 3 or height < 3 or len(cells) != width * height:
        raise ValueError("Grid dimensions must match a row-major array of cells")


class Amcl:
    """Match LiDAR scans against a trinary map using Nav2's AMCL models."""

    def __init__(self, cells, width, height, resolution, origin, initial, laser_mount):
        _check_grid(cells, width, height)
        if resolution <= 0:
            raise ValueError("Map resolution must be positive")
        occupancy = (c_int8 * len(cells)).from_buffer_copy(cells)
        self._lib = _library()
        self._ptr = self._lib.raio_amcl_create(
            occupancy, width, height, resolution, *origin,
            (c_double * 3)(*initial), (c_double * 3)(*laser_mount),
        )
        if not self._ptr:
            raise RuntimeError("Could not initialize AMCL")
        self._map_pose = initial
        self._odom_pose = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        if self._ptr:
            self._lib.raio_amcl_destroy(self._ptr)
            self._ptr = None

    def observe(self, odom, scan):
        if not self._ptr:
            raise RuntimeError("AMCL is closed")
        ranges, start, step, low, high = scan
        result = (c_double * 3)()
        if not ranges or high <= low:
            return False
        status = self._lib.raio_amcl_update(
            self._ptr, (c_double * 3)(*odom), (c_double * len(ranges))(*ranges),
            len(ranges), start, step, low, high, result,
        )
        if status < 0:
            raise RuntimeError("AMCL failed to produce a pose")
        if status:
            self._map_pose = tuple(result)
            self._odom_pose = odom
        return bool(status)

    def pose(self, odom):
        if self._odom_pose is None:
            return self._map_pose
        dx = odom[0] - self._odom_pose[0]
        dy = odom[1] - self._odom_pose[1]
        heading = self._map_pose[2] - self._odom_pose[2]
        return (
            self._map_pose[0] + cos(heading) * dx - sin(heading) * dy,
            self._map_pose[1] + sin(heading) * dx + cos(heading) * dy,
            (odom[2] + heading + pi) % (2 * pi) - pi,
        )


class NavFn:
    """Plan with Nav2's NavFn Dijkstra implementation on a byte costmap."""

    def __init__(self, costs, width, height):
        _check_grid(costs, width, height)
        self._costs = (c_uint8 * len(costs)).from_buffer_copy(costs)
        self._width = width
        self._height = height
        self._lib = _library()

    def plan(self, start, goal):
        capacity = 4 * max(self._width, self._height)
        output = (c_float * (2 * capacity))()
        count = self._lib.raio_navfn_plan(
            self._costs, self._width, self._height, *start, *goal, output, capacity,
        )
        if count <= 0:
            raise ValueError(f"NavFn could not plan from {start} to {goal}")
        return [(output[i], output[i + 1]) for i in range(0, 2 * count, 2)]


def amcl_node(map_spec, start, mount):
    """Build an AMCL node that accepts odometry and timestamp-aligned LiDAR scans."""
    import raio

    class AmclLocalization(raio.Node):
        sensors = raio.InputPort[tuple]()
        localization = raio.OutputPort[tuple]()

        @raio.task
        async def locate(self):
            last_scan = None
            with Amcl(*map_spec, start, mount) as filter_:
                async for odom, stamp, clearance, fresh, observation in self.sensors:
                    scan_stamp, scan_odom, scan = observation
                    if fresh and scan_stamp != last_scan:
                        if filter_.observe(scan_odom, scan):
                            print(f"AMCL scan update at simulation time {scan_stamp:.3f}", flush=True)
                        last_scan = scan_stamp
                    self.localization.set((filter_.pose(odom), stamp, clearance, fresh))

    return AmclLocalization()
