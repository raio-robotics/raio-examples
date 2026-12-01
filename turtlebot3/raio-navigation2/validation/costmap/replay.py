"""Compare the same inflation fixtures through a native Raio graph."""

import argparse
from pathlib import Path

import raio
from raio_navigation2.costmap import inflation_node


def make_nodes(directory):
    paths = sorted(directory.glob("*.input"))
    if not paths:
        raise ValueError(f"No inflation inputs found in {directory}")

    class UninflatedCostmaps(raio.Node):
        costmap = raio.OutputPort[tuple]()

        @raio.task
        async def replay(self):
            for path in paths:
                await raio.wait(raio.Time(100_000_000))
                self.costmap.set((path.stem, path.read_bytes()))

    class CostmapComparison(raio.Node):
        inflated_costmap = raio.InputPort[tuple]()

        @raio.task
        async def compare(self):
            count = 0
            async for label, grid in self.inflated_costmap:
                if count >= len(paths) or label != paths[count].stem:
                    raise ValueError(f"Unexpected costmap at position {count}: {label}")
                count += 1
                (directory / f"{label}.raio.bin").write_bytes(grid)
                expected = (directory / f"{label}.ros.bin").read_bytes()
                if len(grid) != len(expected):
                    raise ValueError(f"{label} size differs from stock Nav2")
                differences = sum(actual != reference for actual, reference in zip(grid, expected))
                print(f"{label}, {differences} of {len(grid)} cells differ from stock Nav2",
                      flush=True)
                if differences:
                    raise ValueError(f"{label} differs from stock Nav2")
            if count != len(paths):
                raise ValueError("The Raio replay missed costmaps")

    raw, layer, compare = UninflatedCostmaps(), inflation_node((64, 64, 0.05, 0.7, 3.0, 0.22)), CostmapComparison()
    raio.connect(raw.costmap, layer.raw_costmap, physical=True)
    raio.connect(layer.inflated_costmap, compare.inflated_costmap, physical=True)
    return raw, layer, compare


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fixture_directory", type=Path)
    parser.add_argument("--diagram", type=Path)
    args = parser.parse_args()
    nodes = make_nodes(args.fixture_directory)
    if args.diagram:
        raio.diagram(args.diagram, *nodes)
    else:
        raio.run(*nodes)


if __name__ == "__main__":
    main()
