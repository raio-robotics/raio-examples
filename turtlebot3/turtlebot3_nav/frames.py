"""Timestamp and planar frame conversions for TurtleBot3 sensors."""

from math import atan2, cos, isfinite, remainder, sin, tau
from xml.etree import ElementTree

NS = 1_000_000_000
ZERO = (0.0, 0.0, 0.0)


def stamp_ns(message):
    return message.sec * NS + message.nsec


def quaternion_yaw(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(parent, child):
    x, y, angle = parent
    a, b, yaw = child
    c, s = cos(angle), sin(angle)
    return x + c * a - s * b, y + s * a + c * b, remainder(angle + yaw, tau)


def inverse(pose):
    x, y, yaw = pose
    c, s = cos(yaw), sin(yaw)
    return -c * x - s * y, s * x - c * y, -yaw


def lidar_mount(robot_description):
    joints = {
        joint.find("child").attrib["link"]: joint
        for joint in ElementTree.parse(robot_description).getroot().findall("joint")
    }
    frame, offset, height = "base_scan", ZERO, 0.0
    while frame != "base_footprint":
        joint = joints[frame]
        origin = joint.find("origin")
        x, y, z = map(float, origin.attrib["xyz"].split())
        roll, pitch, yaw = map(float, origin.attrib["rpy"].split())
        if joint.attrib["type"] != "fixed" or roll or pitch:
            raise ValueError(f"Expected a planar fixed joint in the LiDAR mount: {frame}")
        offset, height = compose((x, y, yaw), offset), height + z
        frame = joint.find("parent").attrib["link"]
    return offset, height


def transform_scan(reading, frame_from_scan, height, *, include_maximum=False):
    ranges, angle_min, angle_increment, range_min, range_max = reading
    x, y, yaw = frame_from_scan
    return tuple(
        (x + distance * cos(yaw + angle_min + i * angle_increment),
         y + distance * sin(yaw + angle_min + i * angle_increment), height)
        for i, distance in enumerate(ranges)
        if isfinite(distance) and range_min <= distance
        and (distance < range_max or (include_maximum and distance == range_max))
    )
