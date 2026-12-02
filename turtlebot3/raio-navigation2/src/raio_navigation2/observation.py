"""Native bindings for the TurtleBot3 Nav2 observation layers."""

from ctypes import POINTER, c_bool, c_double, c_float, c_int, c_int8, c_uint, c_uint8, c_void_p
from math import isfinite

from . import _library


class ObservationCostmap:
    """Update a global obstacle layer or rolling local voxel layer from transformed points."""

    def __init__(self, voxel, unknown, width, height, resolution, x, y, composed=False, static_map=None):
        if width <= 0 or height <= 0 or resolution <= 0:
            raise ValueError("Costmap needs positive dimensions and resolution")
        if not all(map(isfinite, (resolution, x, y))):
            raise ValueError("Costmap geometry must be finite")
        self._voxel = voxel
        self._size = width * height
        lib = self._lib = _library()
        lib.raio_observation_costmap_create.argtypes = [
            c_bool, c_bool, c_uint, c_uint, c_double, c_double, c_double, c_bool,
        ]
        lib.raio_observation_costmap_create.restype = c_void_p
        lib.raio_observation_costmap_destroy.argtypes = [c_void_p]
        lib.raio_observation_costmap_destroy.restype = None
        lib.raio_observation_costmap_update.argtypes = [
            c_void_p, POINTER(c_double), POINTER(c_double), POINTER(c_float), c_uint,
            POINTER(c_double), POINTER(c_uint8), POINTER(c_uint),
        ]
        lib.raio_observation_costmap_update.restype = c_int
        self._instance = lib.raio_observation_costmap_create(
            voxel, unknown, width, height, resolution, x, y, composed,
        )
        if not self._instance:
            raise RuntimeError("Could not initialize Nav2 observation costmap")
        try:
            if composed and not voxel:
                if static_map is None or len(static_map) != self._size:
                    raise ValueError("Global costmap requires a static map with matching dimensions")
                if any(cell < -1 or cell > 100 for cell in static_map):
                    raise ValueError("Static map occupancy must be between -1 and 100")
                lib.raio_observation_costmap_static.argtypes = [c_void_p, POINTER(c_int8)]
                lib.raio_observation_costmap_static.restype = c_int
                cells = (c_int8 * self._size)(*static_map)
                if lib.raio_observation_costmap_static(self._instance, cells):
                    raise RuntimeError("Could not load the static map")
        except Exception:
            self.__exit__()
            raise

    def __enter__(self):
        return self

    def __exit__(self, *_):
        if self._instance:
            self._lib.raio_observation_costmap_destroy(self._instance)
            self._instance = None

    def clear(self):
        self._lib.raio_observation_costmap_clear.argtypes = [c_void_p]
        self._lib.raio_observation_costmap_clear.restype = c_int
        if self._lib.raio_observation_costmap_clear(self._instance):
            raise RuntimeError("Could not clear the costmap")

    def update(self, pose, sensor, points):
        if not self._instance:
            raise RuntimeError("Nav2 observation costmap is closed")
        if any(len(point) != 3 for point in points):
            raise ValueError("Each cloud point needs x, y, z coordinates")
        coordinates = [coordinate for point in points for coordinate in point]
        if not all(map(isfinite, coordinates)):
            raise ValueError("Each cloud point needs finite x, y, z coordinates")
        if len(pose) != 3 or len(sensor) != 3 or not all(map(isfinite, (*pose, *sensor))):
            raise ValueError("Robot pose and sensor origin each need three finite coordinates")
        origin, costs = (c_double * 2)(), (c_uint8 * self._size)()
        voxels = (c_uint * self._size)() if self._voxel else None
        result = self._lib.raio_observation_costmap_update(
            self._instance, (c_double * 3)(*pose), (c_double * 3)(*sensor),
            (c_float * len(coordinates))(*coordinates), len(points), origin, costs, voxels,
        )
        if result:
            raise RuntimeError("Nav2 observation update failed")
        return tuple(origin), bytes(costs), tuple(voxels) if voxels is not None else None


def observation_node(voxel, unknown, width, height, resolution, x, y, *,
                     composed=False, static_map=None):
    """Create the Raio obstacle or voxel node with the selected map configuration."""
    import raio

    class ObservationLayer(raio.Node):
        observation = raio.InputPort[tuple]()
        costmap = raio.OutputPort[tuple]()

        @raio.task
        async def update(self):
            with ObservationCostmap(
                voxel, unknown, width, height, resolution, x, y, composed, static_map,
            ) as costmap:
                async for label, pose, sensor, points in self.observation:
                    self.costmap.set((label, *costmap.update(pose, sensor, points)))

    if composed:
        name = "Nav2LocalCostmap" if voxel else "Nav2GlobalCostmap"
    else:
        name = "Nav2VoxelLayer" if voxel else "Nav2ObstacleLayer"
    return type(name, (ObservationLayer,), {})()
