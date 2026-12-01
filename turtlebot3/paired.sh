#!/usr/bin/env bash
set -euo pipefail

if [[ $# != 1 ]]; then
    echo "Usage: $0 NEW_RESULTS_DIRECTORY" >&2
    exit 2
fi
root=$(cd -- "$(dirname -- "$0")" && pwd)
results=$(realpath -m -- "$1")
mkdir -- "$results"
for trial in 1 2 3; do
    modes=(ros raio-nav2-full)
    if [[ "$trial" == 2 ]]; then
        modes=(raio-nav2-full ros)
    fi
    for mode in "${modes[@]}"; do
        bash "$root/run-turtlebot3.sh" "$mode" "$results/$mode-$trial"
    done
done
