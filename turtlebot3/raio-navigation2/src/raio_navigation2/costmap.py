"""Upstream Nav2 inflation on costmap messages exchanged by Raio nodes."""

from ctypes import POINTER, c_bool, c_double, c_int, c_uint, c_uint8, c_void_p
from math import isfinite

from . import _library


class Inflation:
    """Apply the upstream inflation layer to successive byte grids of one size."""

    def __init__(self, width, height, resolution, radius, scaling, inscribed,
                 inflate_unknown=False, inflate_around_unknown=False):
        if width <= 0 or height <= 0:
            raise ValueError("Costmap dimensions must be positive")
        parameters = (resolution, radius, scaling, inscribed)
        if not all(map(isfinite, parameters)) or resolution <= 0 or min(parameters[1:]) < 0:
            raise ValueError("Invalid costmap resolution or inflation parameters")
        self._size = width * height
        self._lib = _library()
        self._lib.raio_inflation_create.argtypes = [
            c_uint, c_uint, c_double, c_double, c_double, c_double, c_bool, c_bool,
        ]
        self._lib.raio_inflation_create.restype = c_void_p
        self._lib.raio_inflation_destroy.argtypes = [c_void_p]
        self._lib.raio_inflation_destroy.restype = None
        self._lib.raio_inflation_apply.argtypes = [c_void_p, POINTER(c_uint8), POINTER(c_uint8)]
        self._lib.raio_inflation_apply.restype = c_int
        self._ptr = self._lib.raio_inflation_create(
            width, height, *parameters, inflate_unknown, inflate_around_unknown,
        )
        if not self._ptr:
            raise RuntimeError("Could not initialize Nav2 inflation")

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        if self._ptr:
            self._lib.raio_inflation_destroy(self._ptr)
            self._ptr = None

    def apply(self, cells):
        if not self._ptr:
            raise RuntimeError("Nav2 inflation is closed")
        if len(cells) != self._size:
            raise ValueError("Costmap dimensions differ from the configured grid")
        grid = (c_uint8 * self._size).from_buffer_copy(cells)
        result = (c_uint8 * self._size)()
        if self._lib.raio_inflation_apply(self._ptr, grid, result):
            raise RuntimeError("Nav2 inflation failed")
        return bytes(result)


def inflation_node(parameters):
    """Consume raw byte maps and emit inflated maps with the same sequence ID."""
    import raio

    class Nav2InflationLayer(raio.Node):
        raw_costmap = raio.InputPort[tuple]()
        inflated_costmap = raio.OutputPort[tuple]()

        @raio.task
        async def inflate(self):
            with Inflation(*parameters) as layer:
                async for sequence, grid in self.raw_costmap:
                    self.inflated_costmap.set((sequence, layer.apply(grid)))

    return Nav2InflationLayer()
