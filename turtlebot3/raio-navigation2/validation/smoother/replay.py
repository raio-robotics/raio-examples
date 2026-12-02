"""Replay the stock TurtleBot3 Nav2 velocity smoother sequence through Raio."""

import argparse
import json
from pathlib import Path

import raio
from raio_navigation2.smoother import smoother_node


def make_nodes(reference, destination):
    trace = json.loads(reference.read_text())
    schedule = []
    for phase in trace:
        clock_ns = phase["clock"] * 1_000_000_000
        for i, expected in enumerate(phase["frames"]):
            schedule.append((clock_ns, phase["command"] if i == 0 else None, expected))
        if phase.get("silence"):
            schedule.append((clock_ns, None, None))

    class CommandReplay(raio.Node):
        tick = raio.OutputPort[tuple]()

        @raio.task
        async def send(self):
            for sequence, (clock_ns, command, _) in enumerate(schedule):
                await raio.wait(raio.Time(50_000_000))
                self.tick.set((sequence, clock_ns, command, 0))

    class VelocityComparison(raio.Node):
        velocity = raio.InputPort[tuple]()

        @raio.task
        async def compare(self):
            replies = []
            async for sequence, reply in self.velocity:
                expected = schedule[sequence][2]
                if sequence != len(replies):
                    raise ValueError(f"Velocity tick out of order at {sequence}")
                if reply is not None:
                    reply = list(reply)
                if reply != expected:
                    raise ValueError(f"Tick {sequence} differs from stock Nav2: {reply}, {expected}")
                replies.append(reply)
            if len(replies) != len(schedule):
                raise ValueError("The Raio replay missed velocity ticks")
            destination.write_text(json.dumps(replies, indent=2) + "\n")
            print(f"{len(replies) - 1} commands and the silent tick match stock Nav2", flush=True)

    source = CommandReplay()
    smoother = smoother_node((
        20, 1_000_000_000, (-0.5, 0.0, -2.0), (0.5, 0.0, 2.0),
        (2.5, 0.0, 3.2), (-2.5, 0.0, -3.2), (0.0, 0.0, 0.0), False,
    ))
    sink = VelocityComparison()
    raio.connect(source.tick, smoother.command_tick, physical=True)
    raio.connect(smoother.velocity, sink.velocity, physical=True)
    return source, smoother, sink


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--diagram", type=Path)
    args = parser.parse_args()
    nodes = make_nodes(args.reference, args.output)
    if args.diagram:
        raio.diagram(args.diagram, *nodes)
    else:
        raio.run(*nodes)


if __name__ == "__main__":
    main()
