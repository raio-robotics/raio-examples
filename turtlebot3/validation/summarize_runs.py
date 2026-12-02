"""Check both goals in each repeated trial and summarize the paired route."""

import argparse
import json
from pathlib import Path
from statistics import median


def summarize(directory):
    summary = {}
    target = json.loads((Path(__file__).resolve().parents[1] / "route.json").read_text())["goals"]
    for mode in ("raio-nav2-full", "ros"):
        trials = []
        for index in range(1, 4):
            path = directory / f"{mode}-{index}" / "mission.json"
            data = json.loads(path.read_text())["results"]
            if [goal["goal"] for goal in data] != target or any(row["status"] != 4 for row in data):
                raise ValueError(f"Benchmarked route failed in {path}")
            sim = sum(row["sim_s"] for row in data)
            wall = sum(row["wall_s"] for row in data)
            trials.append({
                "sim_s": sim,
                "wall_s": wall,
                "odometry_m": sum(row["odom_distance_m"] for row in data),
                "sim_over_wall": sim / wall,
            })
        summary[mode] = {
            "goals_reached": len(trials) * len(target),
            "median_sim_s": median(row["sim_s"] for row in trials),
            "median_wall_s": median(row["wall_s"] for row in trials),
            "median_odometry_m": median(row["odometry_m"] for row in trials),
            "median_sim_over_wall": median(row["sim_over_wall"] for row in trials),
            "trials": trials,
        }
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("results", type=Path)
    args = parser.parse_args()
    print(json.dumps(summarize(args.results), indent=2))
