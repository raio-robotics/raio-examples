"""Compare stock obstacle and voxel layer snapshots through a pure Raio graph."""

import argparse
import json
from pathlib import Path

import raio
from raio_navigation2.observation import observation_node


def make_nodes(reference, voxel):
    payload = json.loads(reference.read_text())
    if isinstance(payload, list):
        payload = {"frames": payload, "composed": False, "static_map": None}
    frames = payload["frames"]
    if not frames:
        raise ValueError("Empty observation fixture")

    class PointCloudReplay(raio.Node):
        observation = raio.OutputPort[tuple]()

        @raio.task
        async def emit(self):
            for i, frame in enumerate(frames):
                await raio.wait(raio.Time(100_000_000))
                self.observation.set((i, frame["pose"], frame["origin"], frame["points"]))

    class CompareCostmap(raio.Node):
        costmap = raio.InputPort[tuple]()

        @raio.task
        async def compare(self):
            received = 0
            async for i, origin, costs, voxels in self.costmap:
                if i != received:
                    raise ValueError(f"Out of order output {i}, expected {received}")
                expected = frames[i]
                dx = max(abs(a - b) for a, b in zip(origin, expected["map_origin"], strict=True))
                cell_mismatches = sum(a != b for a, b in
                                      zip(costs, bytes.fromhex(expected["costs"]), strict=True))
                voxel_mismatches = (sum(a != b for a, b in
                                        zip(voxels, expected["voxels"], strict=True)) if voxel else 0)
                print(f"Frame {i}: origin difference {dx:.3g} m, "
                      f"{cell_mismatches}/{len(costs)} cost cells differ, "
                      f"{voxel_mismatches}/{len(voxels) if voxel else 0} voxel columns differ",
                      flush=True)
                if dx > 1e-8 or cell_mismatches or voxel_mismatches:
                    raise ValueError(f"Frame {i} deviates from the stock Nav2 snapshot")
                received += 1
            if received != len(frames):
                raise ValueError(f"Received {received} frames, expected {len(frames)}")

    source, sink = PointCloudReplay(), CompareCostmap()
    start = 0.0 if voxel else -1.5
    layer = observation_node(
        voxel, not voxel, *frames[0]["size"], 0.05, start, start,
        composed=payload["composed"], static_map=payload["static_map"],
    )
    raio.connect(source.observation, layer.observation, physical=True)
    raio.connect(layer.costmap, sink.costmap, physical=True)
    return source, layer, sink


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("--voxel", action="store_true")
    parser.add_argument("--diagram", type=Path)
    args = parser.parse_args()
    nodes = make_nodes(args.reference, args.voxel)
    if args.diagram:
        raio.diagram(args.diagram, *nodes)
    else:
        raio.run(*nodes)


if __name__ == "__main__":
    main()
