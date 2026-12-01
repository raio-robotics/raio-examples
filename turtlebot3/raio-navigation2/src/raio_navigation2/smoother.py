"""Run the upstream Nav2 velocity smoother in its open-loop configuration."""

from ctypes import POINTER, c_bool, c_double, c_int, c_int64, c_void_p
from math import isfinite

from . import _library


class VelocitySmoother:
    """Evaluate the original command callback and timer using caller time."""

    def __init__(self, frequency, timeout_ns, minimum, maximum, acceleration, deceleration,
                 deadband, scale=False):
        axes = (*minimum, *maximum, *acceleration, *deceleration, *deadband)
        if (
            not isfinite(frequency) or frequency <= 0 or timeout_ns < 0
            or len(axes) != 15 or not all(map(isfinite, axes))
            or any(low > high for low, high in zip(minimum, maximum, strict=True))
            or min(acceleration) < 0 or max(deceleration) > 0 or min(deadband) < 0
        ):
            raise ValueError("Invalid Nav2 velocity smoother parameters")
        self._lib = _library()
        self._lib.raio_smoother_create.argtypes = [c_double, c_int64, POINTER(c_double), c_bool]
        self._lib.raio_smoother_create.restype = c_void_p
        self._lib.raio_smoother_destroy.argtypes = [c_void_p]
        self._lib.raio_smoother_destroy.restype = None
        self._lib.raio_smoother_command.argtypes = [c_void_p, c_int64, c_int64, POINTER(c_double)]
        self._lib.raio_smoother_command.restype = c_int
        self._lib.raio_smoother_tick.argtypes = [c_void_p, c_int64, POINTER(c_double)]
        self._lib.raio_smoother_tick.restype = c_int
        self._ptr = self._lib.raio_smoother_create(
            frequency, timeout_ns, (c_double * 15)(*axes), scale,
        )
        if not self._ptr:
            raise RuntimeError("Could not initialize Nav2 velocity smoother")

    def __enter__(self):
        return self

    def __exit__(self, *_):
        if self._ptr:
            self._lib.raio_smoother_destroy(self._ptr)
            self._ptr = None

    def set_command(self, now_ns, command, stamp_ns=0):
        if not self._ptr:
            raise RuntimeError("Nav2 velocity smoother is closed")
        if self._lib.raio_smoother_command(
            self._ptr, now_ns, stamp_ns, (c_double * 3)(*command),
        ):
            raise RuntimeError("Nav2 velocity smoother rejected the command")

    def tick(self, now_ns):
        if not self._ptr:
            raise RuntimeError("Nav2 velocity smoother is closed")
        output = (c_double * 3)()
        status = self._lib.raio_smoother_tick(self._ptr, now_ns, output)
        if status < 0:
            raise RuntimeError("Nav2 velocity smoother failed")
        return tuple(output) if status else None


def smoother_node(parameters):
    """Evaluate a timer event after applying any new command on that event."""
    import raio

    class Nav2VelocitySmoother(raio.Node):
        command_tick = raio.InputPort[tuple]()
        velocity = raio.OutputPort[tuple]()

        @raio.task
        async def smooth(self):
            with VelocitySmoother(*parameters) as smoother:
                async for sequence, now_ns, command, stamp_ns in self.command_tick:
                    if command is not None:
                        smoother.set_command(now_ns, command, stamp_ns)
                    self.velocity.set((sequence, smoother.tick(now_ns)))

    return Nav2VelocitySmoother()
