"""Compare replay commands with the installed stock Nav2 optimizer."""

import argparse
import json
from pathlib import Path


def compare(raio_output, stock_output):
    expected = {}
    for line in stock_output.read_text().splitlines():
        if line.startswith("RESULT "):
            _, index, *velocity = line.split()
            index = int(index)
            if index in expected:
                raise ValueError(f"Duplicate stock result for frame {index}")
            expected[index] = None if velocity == ["blocked"] else list(map(float, velocity))
    actual = {frame["frame"]: frame["velocity"] for frame in json.loads(raio_output.read_text())}
    if not expected or list(actual) != list(expected):
        raise ValueError("Raio and stock result frame numbers differ")
    for frame, velocity in actual.items():
        if velocity != expected[frame]:
            raise ValueError(f"Frame {frame}: Raio {velocity!r}, stock Nav2 {expected[frame]!r}")
    return {
        "frames": len(actual),
        "matching_commands": sum(value is not None for value in actual.values()),
        "matching_no_valid_control": sum(value is None for value in actual.values()),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("raio_output", type=Path)
    parser.add_argument("stock_output", type=Path)
    args = parser.parse_args()
    print(json.dumps(compare(args.raio_output, args.stock_output), indent=2))
