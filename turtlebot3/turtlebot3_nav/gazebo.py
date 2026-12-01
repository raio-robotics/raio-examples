"""Connect Gazebo Transport messages to the live Raio graph."""

from ctypes import c_float
from time import monotonic
from types import SimpleNamespace

import raio

from .frames import NS, quaternion_yaw, stamp_ns
from .transport import GazeboLink


def float32(value):
    return c_float(value).value


def set_odometry(frames, msg, transform_type):
    pose = msg.pose
    p, q = pose.position, pose.orientation
    transform = transform_type()
    transform.header.frame_id, transform.child_frame_id = "odom", "base_footprint"
    transform.header.stamp.sec = msg.header.stamp.sec
    transform.header.stamp.nanosec = msg.header.stamp.nsec
    out = transform.transform
    out.translation.x, out.translation.y, out.translation.z = p.x, p.y, p.z
    out.rotation.x, out.rotation.y, out.rotation.z, out.rotation.w = q.x, q.y, q.z, q.w
    frames.set_transform(transform, "gazebo")
    t = msg.twist
    return (p.x, p.y, quaternion_yaw(q)), (t.linear.x, t.linear.y, t.angular.z)


def scan_reading(msg):
    return (
        tuple(map(float32, msg.ranges)), float32(msg.angle_min), float32(msg.angle_step),
        float32(msg.range_min), float32(msg.range_max),
    )


def gazebo_transport(period_ms):
    period = raio.Time(period_ms * 1_000_000)

    class GazeboTransport(raio.Node):
        sensors = raio.OutputPort[tuple]()
        motor = raio.InputPort[tuple]()

        @raio.task
        async def tick(self):
            from geometry_msgs.msg import TransformStamped
            from tf2_py import BufferCore, TransformException

            frames = BufferCore(SimpleNamespace(nanoseconds=10 * NS))
            pose = speed = latest_scan = aligned_scan = None
            now = sequence = 0
            deadline = monotonic() + 20

            with GazeboLink() as transport:
                while True:
                    await raio.wait(period)
                    clock, odometry, scan = transport.poll()
                    if clock is not None:
                        now = stamp_ns(clock[0].sim)
                    for msg, _ in odometry:
                        pose, speed = set_odometry(frames, msg, TransformStamped)
                    if scan is not None:
                        scan_msg, _ = scan
                        latest_scan = stamp_ns(scan_msg.header.stamp), scan_reading(scan_msg)
                    if latest_scan is not None:
                        at, reading = latest_scan
                        if aligned_scan is None or aligned_scan[0] != at:
                            try:
                                stamped = frames.lookup_transform_core(
                                    "odom", "base_footprint", SimpleNamespace(nanoseconds=at),
                                )
                            except TransformException:
                                pass  # Wait for the odometry samples that bracket this scan.
                            else:
                                p, q = stamped.transform.translation, stamped.transform.rotation
                                aligned_scan = at, (p.x, p.y, quaternion_yaw(q)), reading
                    if pose is None or aligned_scan is None or not now:
                        if monotonic() > deadline:
                            raise RuntimeError("No synchronized clock, scan, and odometry from Gazebo")
                        continue

                    self.sensors.set((sequence, now, pose, speed, aligned_scan))
                    returned, command, finished = await self.motor
                    if returned != sequence:
                        raise RuntimeError(f"Out-of-order motor response {returned}, expected {sequence}")
                    sequence += 1
                    if command is not None:
                        transport.publish(command)
                    if finished:
                        break

    return GazeboTransport()
