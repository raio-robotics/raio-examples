"""Run the native MPPI optimizer with the stock TurtleBot3 parameters and costmaps."""

import argparse
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory

import raio
import yaml

from raio_navigation2.mppi import mppi_node
from raio_navigation2.observation import observation_node


def config(reference):
    parameters = yaml.safe_load(reference.read_text())
    stock = parameters["controller_server"]["ros__parameters"]
    local = parameters["local_costmap"]["local_costmap"]["ros__parameters"]
    controls = {
        "controller_frequency": stock["controller_frequency"],
        "FollowPath": stock["FollowPath"],
    }
    # Controller-server and path/visualization settings are outside this optimizer boundary.
    settings = (
        local["resolution"], local["robot_radius"], local.get("footprint_padding", 0.01),
        local["inflation_layer"]["inflation_radius"], local["inflation_layer"]["cost_scaling_factor"],
        local.get("track_unknown_space", False), stock["general_goal_checker"]["xy_goal_tolerance"],
        local["robot_base_frame"].encode(),
    )
    return controls, settings


def requests(frames):
    for index, frame in enumerate(frames):
        x, y, yaw = frame["pose"]
        goal = (x + math.cos(yaw), y + math.sin(yaw), yaw)
        plan = [(x + i * (goal[0] - x) / 20, y + i * (goal[1] - y) / 20, yaw)
                for i in range(21)]
        yield (index, (x, y, yaw), (0.05, 0.0, 0.0), plan, goal,
               bytes.fromhex(frame["costs"]), tuple(frame["size"]), tuple(frame["map_origin"]))
    # The collision fixture must return NoValidControl for every sampled trajectory.
    index, frame = len(frames), frames[-1]
    x, y, yaw = frame["pose"]
    goal = (x + 0.9, y, yaw)
    plan = [(x + 0.09 * i, y, yaw) for i in range(11)]
    yield (index, (x, y, yaw), (0., 0., 0.), plan, goal,
           bytes([254]) * math.prod(frame["size"]), tuple(frame["size"]), tuple(frame["map_origin"]))


def graph(inputs, controls, settings, result_path, frames=None):
    class LocalPointCloudReplay(raio.Node):
        observation = raio.OutputPort[tuple]()

        @raio.task
        async def emit(self):
            for index, frame in enumerate(frames):
                await raio.wait(raio.Time(50_000_000))
                self.observation.set((index, frame["pose"], frame["origin"], frame["points"]))

    class AssembleControlRequest(raio.Node):
        costmap = raio.InputPort[tuple]()
        request = raio.OutputPort[tuple]()

        @raio.task
        async def assemble(self):
            async for index, origin, costs, _ in self.costmap:
                _, pose, speed, plan, goal, expected, size, expected_origin = inputs[index]
                origin_matches = all(math.isclose(a, b, abs_tol=1e-8) for a, b in
                                     zip(origin, expected_origin, strict=True))
                if not origin_matches or costs != expected:
                    raise ValueError(f"Local costmap {index} differs from the stock fixture")
                self.request.set((index, pose, speed, plan, goal, costs, size, origin))

    class LocalCostmapAndPlanReplay(raio.Node):
        request = raio.OutputPort[tuple]()

        @raio.task
        async def emit(self):
            for request in inputs:
                await raio.wait(raio.Time(50_000_000))
                self.request.set(request)

    class RecordVelocityCommands(raio.Node):
        command = raio.InputPort[tuple]()

        @raio.task
        async def collect(self):
            with result_path.open("w") as stream:
                async for index, command in self.command:
                    print(json.dumps({"frame": index, "velocity": command}), file=stream)

    optimizer = mppi_node(controls, settings)
    recorder = RecordVelocityCommands()
    raio.connect(optimizer.command, recorder.command, physical=True)
    if frames is not None:
        source = LocalPointCloudReplay()
        costmap = observation_node(True, settings[5], *frames[0]["size"], settings[0],
                                   0.0, 0.0, composed=True)
        request = AssembleControlRequest()
        raio.connect(source.observation, costmap.observation, physical=True)
        raio.connect(costmap.costmap, request.costmap, physical=True)
        raio.connect(request.request, optimizer.request, physical=True)
        return source, costmap, request, optimizer, recorder
    source = LocalCostmapAndPlanReplay()
    raio.connect(source.request, optimizer.request, physical=True)
    return source, optimizer, recorder


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parameters", type=Path)
    parser.add_argument("snapshot", type=Path)
    parser.add_argument("--diagram", type=Path)
    parser.add_argument("--stock-fixture", type=Path)
    parser.add_argument("--compose-local-costmap", action="store_true")
    args = parser.parse_args()
    controls, settings = config(args.parameters)
    frames = json.loads(args.snapshot.read_text())["frames"]
    if not frames:
        parser.error("The recorded costmap fixture is empty")
    inputs = list(requests(frames))
    if args.compose_local_costmap:
        inputs = inputs[:-1]  # The all-lethal fixture is a separate optimizer test.
    if args.stock_fixture:
        with args.stock_fixture.open("w") as stream:
            print(len(inputs), file=stream)
            for _, pose, speed, plan, goal, costs, size, origin in inputs:
                print(*size, *origin, *pose, *speed, *goal, len(plan), file=stream)
                for point in plan:
                    print(*point, file=stream)
                print(*costs, file=stream)
        return
    with TemporaryDirectory(prefix="raio-mppi-") as directory:
        result_path = Path(directory) / "commands.jsonl"
        nodes = graph(inputs, controls, settings, result_path,
                      frames if args.compose_local_costmap else None)
        if args.diagram:
            raio.diagram(args.diagram, *nodes)
            return
        raio.run(*nodes)
        results = [json.loads(line) for line in result_path.read_text().splitlines()]
    if [row["frame"] for row in results] != list(range(len(inputs))):
        raise RuntimeError("Missing or out-of-order optimizer results")
    if results[0]["velocity"] is None:
        raise RuntimeError("Expected a velocity on the first scan")
    if not args.compose_local_costmap and results[-1]["velocity"] is not None:
        raise RuntimeError("Expected NoValidControl in the fully blocked costmap")
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
