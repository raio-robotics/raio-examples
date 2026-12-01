"""Lay out Raio's generated graph across two rows for the example page."""

from html import escape
from pathlib import Path
import sys
from xml.etree import ElementTree


def diagram(source):
    graph = ElementTree.parse(source).getroot()
    shapes = []
    for item in graph:
        if item.get("class") == "node":
            dimensions = tuple(float(item.attrib[key]) for key in ("x", "y", "width", "height"))
            shapes.append((None, dimensions))
        elif shapes and shapes[-1][0] is None and item.tag.endswith("text"):
            shapes[-1] = (item.text, shapes[-1][1])

    def endpoint(point, output):
        x, y = map(float, point.split(","))
        candidates = [(abs(x - (left + width if output else left)), name)
                      for name, (left, top, width, height) in shapes if top <= y <= top + height]
        distance, name = min(candidates)
        if distance > 7:
            raise ValueError(f"Unable to match the connection endpoint {point}")
        return name

    edges = set()
    for item in graph:
        if item.get("class") == "connection":
            points = item.attrib["points"].split()
            edges.add((endpoint(points[0], True), endpoint(points[-1], False)))

    names = (
        "GazeboTransport", "Nav2AMCL", "Nav2LayeredCostmaps",
        "Nav2BehaviorTreeAndActionServers", "Nav2VelocitySmoother", "Nav2CollisionMonitor",
    )
    positions = (
        (42, 35, "Gazebo Transport", "Clock, scans, odometry, wheels"),
        (365, 35, "AMCL", "Pose on the saved map"),
        (688, 35, "Layered costmaps", "Global map and rolling local map"),
        (688, 170, "Behavior tree and actions", "NavFn, MPPI, and recoveries"),
        (365, 170, "Velocity smoother", "Speed and acceleration limits"),
        (42, 170, "Collision monitor", "Footprint approach"),
    )
    connections = (
        (0, 1, "M284 71 H365", 301, 58, "sensors"),
        (1, 2, "M607 71 H688", 625, 58, "pose, scan"),
        (2, 3, "M755 107 V170", 763, 140, "costmaps"),
        (3, 2, "M866 170 V107", 876, 140, "clear"),
        (3, 4, "M688 208 H607", 620, 194, "command"),
        (4, 5, "M365 208 H284", 295, 194, "smoothed"),
        (5, 0, "M143 170 V107", 150, 140, "motor"),
    )
    if edges != {(names[a], names[b]) for a, b, *_ in connections}:
        raise ValueError(f"The live Raio graph differs from the layout: {edges!r}")

    svg = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 972 278" '
           'role="img" aria-label="Measured live Raio node connections">',
           '<defs><marker id="arrow" markerWidth="9" markerHeight="7" refX="8" refY="3" orient="auto">'
           '<path d="M 0 0 L 9 3 L 0 6 Z" fill="#475569"/></marker></defs>',
           '<rect width="972" height="278" rx="12" fill="#f8fafc"/>',
           '<g font-family="system-ui, sans-serif" fill="#0f172a">']
    for x, y, title, text in positions:
        svg.append(
            f'<rect x="{x}" y="{y}" width="242" height="72" rx="10" fill="#fff" stroke="#94a3b8"/>'
            f'<text x="{x + 14}" y="{y + 29}" font-size="19" font-weight="650">{escape(title)}</text>'
            f'<text x="{x + 14}" y="{y + 53}" font-size="14" fill="#475569">{escape(text)}</text>'
        )
    for _, _, path, x, y, label in connections:
        svg.append(
            f'<path d="{path}" stroke="#475569" fill="none" stroke-width="1.6" marker-end="url(#arrow)"/>'
            f'<text x="{x}" y="{y}" font-size="13" fill="#475569">{escape(label)}</text>'
        )
    return "\n".join([*svg, "</g></svg>"]) + "\n"


if __name__ == "__main__":
    source, output = map(Path, sys.argv[1:])
    output.write_text(diagram(source))
