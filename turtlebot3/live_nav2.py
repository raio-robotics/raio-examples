"""Run the stock Nav2 NavigateToPose tree and algorithms on Raio and Gazebo."""

import argparse
from pathlib import Path

import raio
import yaml

from turtlebot3_nav.frames import lidar_mount
from turtlebot3_nav.graph import make_nodes
from turtlebot3_nav.results import read_route, verify_mission


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("route", type=Path)
    parser.add_argument("map", type=Path)
    parser.add_argument("parameters", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--diagram", type=Path)
    parser.add_argument("--robot-description", required=True, type=Path)
    args = parser.parse_args()
    route = read_route(args.route)
    nodes = make_nodes(route, yaml.safe_load(args.parameters.read_text()), args.map,
                       args.output, lidar_mount(args.robot_description))
    if args.diagram:
        raio.diagram(args.diagram, *nodes)
    else:
        raio.run(*nodes)
        verify_mission(args.output, "raio", route["goals"])


if __name__ == "__main__":
    main()
