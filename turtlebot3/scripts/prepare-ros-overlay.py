"""Prepare a private launch overlay for the simulator trials."""

import ast
from pathlib import Path
from shlex import quote
import shutil
import sys

import yaml
from ament_index_python.packages import get_package_share_directory


def main(prefix):
    upstream = Path(get_package_share_directory("nav2_bringup"))
    share = prefix / "share"
    target = share / "nav2_bringup"
    shutil.copytree(upstream, target)
    index = share / "ament_index/resource_index/packages"
    index.mkdir(parents=True)
    (index / "nav2_bringup").touch()
    use_world_clock(share)
    (index / "nav2_minimal_tb3_sim").touch()

    simulation = target / "launch/tb3_simulation_launch.py"
    source = simulation.read_text()
    world = "    ld.add_action(world_sdf_xacro)\n"
    server = "    ld.add_action(gazebo_server)\n"
    if source.count(world) != 1 or source.count(server) != 1:
        raise ValueError("Unexpected upstream simulation launch layout")
    source = source.replace(
        "from launch.event_handlers import OnShutdown\n",
        "from launch.event_handlers import OnProcessExit, OnShutdown\n",
    )
    source = source.replace(world,
        "    ld.add_action(RegisterEventHandler(OnProcessExit(\n"
        "        target_action=world_sdf_xacro, on_exit=[gazebo_server]\n"
        "    )))\n" + world,
    ).replace(server, "")
    gui_args = "launch_arguments={'gz_args': ['-v4 -g ']}.items(),"
    if source.count(gui_args) != 1:
        raise ValueError("Unexpected upstream Gazebo GUI launch arguments")
    profile = Path(__file__).resolve().parents[1] / "gazebo.config"
    command = f"-v4 -g --gui-config {quote(str(profile))} "
    source = source.replace(gui_args, f"launch_arguments={{'gz_args': [{command!r}]}}.items(),")
    ast.parse(source)
    simulation.write_text(source)


def use_world_clock(share):
    # Gazebo always exposes the world clock. The global alias can be absent
    # when a publisher is discovered on /clock during world startup.
    source = Path(get_package_share_directory("nav2_minimal_tb3_sim"))
    target = share / source.name
    target.mkdir()
    for entry in source.iterdir():
        if entry.name == "configs":
            shutil.copytree(entry, target / entry.name)
        else:
            (target / entry.name).symlink_to(entry)
    bridge_file = target / "configs/turtlebot3_waffle_bridge.yaml"
    settings = yaml.safe_load(bridge_file.read_text())
    clock = next(entry for entry in settings if entry.get("topic_name") == "/clock")
    del clock["topic_name"]
    clock["ros_topic_name"] = "/clock"
    clock["gz_topic_name"] = "/world/default/clock"
    bridge_file.write_text(yaml.safe_dump(settings, sort_keys=False))


if __name__ == "__main__":
    main(Path(sys.argv[1]))
