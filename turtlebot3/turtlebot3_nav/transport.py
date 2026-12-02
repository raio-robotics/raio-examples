"""Read Gazebo messages without running Python callbacks on transport threads."""

from ctypes import CDLL, POINTER, byref, c_bool, c_double, c_int, c_size_t, c_void_p, string_at
import os
from time import monotonic


class GazeboLink:
    """Poll snapshots of native subscriptions and send wheel commands."""

    def __init__(self):
        from gz.msgs10.clock_pb2 import Clock
        from gz.msgs10.laserscan_pb2 import LaserScan
        from gz.msgs10.odometry_pb2 import Odometry

        self.types = Clock, Odometry, LaserScan
        path = os.environ.get("TURTLEBOT3_GAZEBO_LIBRARY")
        if not path:
            raise RuntimeError("Start the Gazebo transport with run-turtlebot3.sh")
        self.lib = CDLL(path)
        self.lib.turtlebot3_gazebo_open.restype = c_void_p
        self.lib.turtlebot3_gazebo_open.argtypes = []
        self.lib.turtlebot3_gazebo_close.restype = None
        self.lib.turtlebot3_gazebo_close.argtypes = [c_void_p]
        self.lib.turtlebot3_gazebo_poll.restype = c_size_t
        self.lib.turtlebot3_gazebo_poll.argtypes = [c_void_p]
        self.lib.turtlebot3_gazebo_message.restype = c_void_p
        self.lib.turtlebot3_gazebo_message.argtypes = [
            c_void_p, c_int, c_size_t, POINTER(c_size_t), POINTER(c_double),
        ]
        self.lib.turtlebot3_gazebo_publish.restype = c_bool
        self.lib.turtlebot3_gazebo_publish.argtypes = [c_void_p, c_double, c_double, c_double]
        self.handle = self.lib.turtlebot3_gazebo_open()
        if not self.handle:
            raise RuntimeError("Could not open Gazebo clock, odometry, and scan subscriptions")

    def __enter__(self):
        return self

    def __exit__(self, *_):
        try:
            self.lib.turtlebot3_gazebo_publish(self.handle, 0, 0, 0)
        finally:
            self.lib.turtlebot3_gazebo_close(self.handle)

    def _message(self, topic, index=0):
        size, age = c_size_t(), c_double()
        address = self.lib.turtlebot3_gazebo_message(
            self.handle, topic, index, byref(size), byref(age),
        )
        if address:
            data = string_at(address, size.value)
            return self.types[topic].FromString(data), monotonic() - age.value
        return None

    def poll(self):
        count = self.lib.turtlebot3_gazebo_poll(self.handle)
        return self._message(0), [self._message(1, index) for index in range(count)], self._message(2)

    def publish(self, command):
        if not self.lib.turtlebot3_gazebo_publish(self.handle, *command):
            raise RuntimeError("Could not publish the Gazebo wheel command")
