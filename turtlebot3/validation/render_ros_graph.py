"""Render the main topic and action connections from the running ROS 2 reference."""

from html import escape
import json
from pathlib import Path
import sys


def diagram(graph):
    nodes = {
        "bridge": (35, 218, "Gazebo bridge", "LiDAR, odometry, wheels"),
        "map": (35, 44, "Map server", "Saved occupancy grid"),
        "amcl": (280, 44, "AMCL", "Map localization"),
        "bt": (570, 44, "Behavior tree", "NavigateToPose"),
        "planner": (280, 205, "Planner server", "NavFn · global costmap"),
        "controller": (570, 205, "Controller server", "MPPI · local costmap"),
        "behavior": (570, 333, "Behavior server", "Spin · wait · backup"),
        "smoother": (850, 205, "Velocity smoother", "Speed and acceleration limits"),
        "monitor": (850, 333, "Collision monitor", "Footprint approach"),
    }
    widths = 214
    height = 70
    code = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1100 484" '
            'role="img" aria-labelledby="title">',
            '<title id="title">Observed ROS 2 Nav2 topic and action graph</title>',
            '<defs><marker id="topic" markerWidth="9" markerHeight="7" refX="8" refY="3" orient="auto">'
            '<path d="M 0 0 L 9 3 L 0 6 Z" fill="#475569"/></marker>'
            '<marker id="action" markerWidth="9" markerHeight="7" refX="8" refY="3" orient="auto">'
            '<path d="M 0 0 L 9 3 L 0 6 Z" fill="#1d4ed8"/></marker></defs>'
            '<rect width="1100" height="484" rx="12" fill="#f8fafc"/>']
    for x, y, name, detail in nodes.values():
        code.append(
            f'<rect x="{x}" y="{y}" width="{widths}" height="{height}" rx="10" '
            'fill="#fff" stroke="#94a3b8"/>'
            f'<text x="{x + 15}" y="{y + 28}" font-size="17" font-weight="650">{escape(name)}</text>'
            f'<text x="{x + 15}" y="{y + 51}" font-size="13" fill="#475569">{escape(detail)}</text>'
        )

    def connected(topic, message, publisher, subscriber):
        def endpoints(prefix):
            return [info for address, info in graph.items() if address.startswith(prefix)]
        outgoing, incoming = (
            ("publishers", "subscribers") if topic else ("action_clients", "action_servers")
        )
        return (
            any(message in dict(info[outgoing]) for info in endpoints(publisher)) and
            any(message in dict(info[incoming]) for info in endpoints(subscriber))
        )

    def edge(path, xy, label, endpoint, *, topic=True):
        message, publisher, subscriber = endpoint
        if not connected(topic, message, publisher, subscriber):
            raise ValueError(f"Could not confirm {publisher} → {subscriber} via {message}")
        color, kind = ("#475569", "topic") if topic else ("#1d4ed8", "action")
        dash = "" if topic else ' stroke-dasharray="5 3"'
        x, y = xy
        code.append(f'<path d="{path}" fill="none" stroke="{color}" stroke-width="1.6" '
                    f'marker-end="url(#{kind})"{dash}/>'
                    f'<text x="{x}" y="{y}" fill="{color}" font-size="12" '
                    f'style="paint-order:stroke;stroke:#f8fafc;stroke-width:4">{escape(label)}</text>')

    edge("M249 80 H280", (253, 68), "map", ("/map", "/map_server", "/amcl"))
    edge("M142 114 V160 H340 V205", (185, 153), "map", ("/map", "/map_server", "/global_costmap/"))
    edge("M193 218 V183 H458 V114", (371, 178), "scan", ("/scan", "/ros_gz_bridge", "/amcl"))
    edge("M249 245 H280", (251, 234), "scan", ("/scan", "/ros_gz_bridge", "/global_costmap/"))
    edge("M249 281 H270 V302 H674 V275", (398, 295), "scan, odom", ("/scan", "/ros_gz_bridge", "/local_costmap/"))
    edge("M622 114 V134 H393 V205", (418, 127), "compute path",
         ("/compute_path_to_pose", "/bt_navigator", "/planner_server"), topic=False)
    edge("M687 114 V205", (694, 158), "follow path",
         ("/follow_path", "/bt_navigator", "/controller_server"), topic=False)
    edge("M747 114 V179 H814 V364 H784", (820, 317), "recover",
         ("/spin", "/bt_navigator", "/behavior_server"), topic=False)
    edge("M784 245 H850", (795, 236), "cmd_vel_nav",
         ("/cmd_vel_nav", "/controller_server", "/velocity_smoother"))
    edge("M956 275 V333", (964, 304), "smoothed velocity",
         ("/cmd_vel_smoothed", "/velocity_smoother", "/collision_monitor"))
    edge("M956 403 V444 H143 V288", (448, 437), "cmd_vel",
         ("/cmd_vel", "/collision_monitor", "/ros_gz_bridge"))
    code.insert(3, '<g font-family="system-ui, sans-serif" fill="#0f172a">')
    code.append('</g></svg>')
    return "\n".join(code) + "\n"


if __name__ == "__main__":
    graph, output = map(Path, sys.argv[1:])
    output.write_text(diagram(json.loads(graph.read_text())))
