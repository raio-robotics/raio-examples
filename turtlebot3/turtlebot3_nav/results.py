"""Read the shared route and persist mission results in both runners."""

import json

SUCCEEDED = 4
ABORTED = 6


def read_route(path):
    route = json.loads(path.read_text())
    if not route.get("goals"):
        raise ValueError(f"The route has no goals: {path}")
    return route


def write_mission(path, mode, results):
    temporary = path.with_name(f"{path.name}.tmp")
    temporary.write_text(json.dumps({"mode": mode, "results": results}, indent=2) + "\n")
    temporary.replace(path)


def verify_mission(path, mode, goals):
    if not path.is_file():
        raise RuntimeError(f"No mission result was written to {path}")
    mission = json.loads(path.read_text())
    results = mission["results"]
    if mission["mode"] != mode or [entry["goal"] for entry in results] != goals or any(
        entry["status"] != SUCCEEDED for entry in results
    ):
        raise RuntimeError(f"The mission did not complete every requested goal. See {path}")
