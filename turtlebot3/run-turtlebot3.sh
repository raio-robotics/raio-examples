#!/bin/bash
set -eo pipefail

if [[ $# -lt 2 || $# -gt 3 || ( "$1" != ros && "$1" != raio && "$1" != raio-nav2 && "$1" != raio-nav2-full ) ||
      ( $# == 3 && "$3" != --gui ) ]]; then
    echo "Usage: $0 {ros|raio|raio-nav2|raio-nav2-full} OUTPUT_DIRECTORY [--gui]" >&2
    exit 2
fi

root=$(cd -- "$(dirname -- "$0")" && pwd)
mode=$1
shift
case "$mode" in
    raio|raio-nav2|raio-nav2-full) exec bash "$root/scripts/run-raio-gazebo.sh" "$mode" "$@" ;;
esac
out=$(realpath -m -- "$1")
headless=True
if [[ ${2:-} == --gui ]]; then
    headless=False
fi
source /opt/ros/jazzy/setup.bash
mkdir "$out"
python3 "$root/scripts/prepare-ros-overlay.py" "$out/overlay"
export AMENT_PREFIX_PATH="$out/overlay:${AMENT_PREFIX_PATH:-}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=${NAV2_ROS_DOMAIN_ID:-106}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export GZ_PARTITION="raio-nav2-${out##*/}"
python3 "$root/scripts/prepare-nav2-params.py" "$out/params.yaml"
initial=$(python3 -c 'import json, sys; print(*json.load(open(sys.argv[1]))["initial"])' "$root/route.json")
read -r x y yaw <<< "$initial"
setsid ros2 launch nav2_bringup tb3_simulation_launch.py "headless:=$headless" use_rviz:=False autostart:=False \
    "x_pose:=$x" "y_pose:=$y" "yaw:=$yaw" use_composition:=False "params_file:=$out/params.yaml" \
    > "$out/launch.log" 2>&1 &
launcher=$!
cleanup() {
    kill -INT -- "-$launcher" 2>/dev/null || true
    for _ in {1..40}; do
        if ! kill -0 "$launcher" 2>/dev/null; then
            break
        fi
        sleep 0.25
    done
    kill -KILL -- "-$launcher" 2>/dev/null || true
    wait "$launcher" 2>/dev/null || true
}
trap cleanup EXIT
graph_args=()
if [[ ${NAV2_RECORD_GRAPH:-0} == 1 ]]; then
    graph_args=(--graph "$out/ros-graph.json")
fi
timeout --kill-after=10 260 python3 "$root/mission.py" "$root/route.json" "$out/mission.json" "${graph_args[@]}" \
    > "$out/mission.log" 2>&1
echo "TurtleBot3 completed both goals. Results are in $out/mission.json"
