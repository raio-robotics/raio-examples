"""Run Nav2's MPPI optimizer on an already transformed plan and a native costmap."""

import ctypes as ct
from pathlib import Path

import raio

DoublePointer = ct.POINTER(ct.c_double)
BytePointer = ct.POINTER(ct.c_ubyte)


def _library():
    lib = ct.CDLL(str(Path(__file__).with_name("libraio_mppi.so")))
    controller = ct.c_void_p
    string = ct.c_char_p
    declarations = {
        "error": (string, []),
        "create": (controller, []),
        "destroy": (None, [controller]),
        "set_number": (ct.c_int, [controller, string, ct.c_double]),
        "set_bool": (ct.c_int, [controller, string, ct.c_bool]),
        "set_string": (ct.c_int, [controller, string, string]),
        "set_list": (ct.c_int, [controller, string, ct.POINTER(string), ct.c_size_t]),
        "initialize": (
            ct.c_int, [controller, *[ct.c_double] * 5, ct.c_bool, ct.c_double, string],
        ),
        "step": (
            ct.c_int, [controller, DoublePointer, DoublePointer, DoublePointer, ct.c_size_t,
                       DoublePointer, BytePointer, ct.c_uint, ct.c_uint, ct.c_double,
                       ct.c_double, DoublePointer],
        ),
    }
    for name, (result, args) in declarations.items():
        function = getattr(lib, "raio_mppi_" + name)
        function.restype = result
        function.argtypes = args
    return lib


def _scalar_parameters(values, prefix=""):
    for name, value in values.items():
        key = prefix + name
        if isinstance(value, dict):
            yield from _scalar_parameters(value, key + ".")
        else:
            yield key, value


class MppiOptimizer:
    def __init__(self, params, settings):
        self.lib = _library()
        self.handle = self.lib.raio_mppi_create()
        if not self.handle:
            raise RuntimeError(self.lib.raio_mppi_error().decode())
        try:
            for name, value in _scalar_parameters(params):
                self._set_parameter(name.encode(), value)
            self._check(self.lib.raio_mppi_initialize(self.handle, *settings))
        except BaseException:
            self.close()
            raise

    def _set_parameter(self, key, value):
        if isinstance(value, bool):
            status = self.lib.raio_mppi_set_bool(self.handle, key, value)
        elif isinstance(value, (int, float)):
            status = self.lib.raio_mppi_set_number(self.handle, key, value)
        elif isinstance(value, str):
            status = self.lib.raio_mppi_set_string(self.handle, key, value.encode())
        elif isinstance(value, list) and all(isinstance(item, str) for item in value):
            items = (ct.c_char_p * len(value))(*(item.encode() for item in value))
            status = self.lib.raio_mppi_set_list(self.handle, key, items, len(items))
        else:
            raise TypeError(f"Unsupported MPPI parameter value for {key.decode()}")
        self._check(status)

    def _check(self, status):
        if status:
            raise RuntimeError(self.lib.raio_mppi_error().decode())

    def close(self):
        if self.handle:
            self.lib.raio_mppi_destroy(self.handle)
            self.handle = None

    def compute(self, pose, speed, path, goal, costs, size, origin):
        if len(costs) != size[0] * size[1] or min(size) < 1:
            raise ValueError("Costmap dimensions do not match the number of cells")
        triple = ct.c_double * 3
        plan = (ct.c_double * (len(path) * 3))(*(value for point in path for value in triple(*point)))
        cells = (ct.c_ubyte * len(costs)).from_buffer_copy(costs)
        command = triple()
        status = self.lib.raio_mppi_step(
            self.handle, triple(*pose), triple(*speed), plan, len(path), triple(*goal),
            cells, *size, *origin, command,
        )
        if status == 1:
            return None
        self._check(status)
        return tuple(command)


def mppi_node(params, settings):
    class MppiOptimizerNode(raio.Node):
        request = raio.InputPort[tuple]()
        command = raio.OutputPort[tuple]()

        @raio.task
        async def control(self):
            optimizer = MppiOptimizer(params, settings)
            try:
                async for index, *inputs in self.request:
                    self.command.set((index, optimizer.compute(*inputs)))
            finally:
                optimizer.close()

    return MppiOptimizerNode()
