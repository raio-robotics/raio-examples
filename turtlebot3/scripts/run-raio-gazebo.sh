#!/bin/bash
set -eo pipefail

if [[ $# -lt 2 || $# -gt 3 || ( $# == 3 && "$3" != --gui ) ]]; then
    echo "Usage: $0 {raio|raio-nav2|raio-nav2-full} OUTPUT_DIRECTORY [--gui]" >&2
    exit 2
fi
mode=$1
shift
case "$mode" in
    raio|raio-nav2|raio-nav2-full) ;;
    *) echo "Unknown Raio mode: $mode" >&2; exit 2 ;;
esac

root=$(cd -- "$(dirname -- "$0")/.." && pwd)
out=$(realpath -m -- "$1")
source /opt/ros/jazzy/setup.bash
source "${RAIO_VENV:-$root/.venv}/bin/activate"
assets=/opt/ros/jazzy/share/nav2_minimal_tb3_sim
map=/opt/ros/jazzy/share/nav2_bringup/maps/tb3_sandbox.yaml
gui=${2:-}
headless=true
if [[ "$gui" == --gui ]]; then
    headless=false
fi
mkdir "$out"
cmake -S "$root/gazebo" -B "$out/transport" -DCMAKE_BUILD_TYPE=Release \
    > "$out/transport-build.log" 2>&1
cmake --build "$out/transport" --parallel 2 >> "$out/transport-build.log" 2>&1
export TURTLEBOT3_GAZEBO_LIBRARY="$out/transport/libturtlebot3_gazebo.so"
export GZ_SIM_RESOURCE_PATH="$assets/models:/opt/ros/jazzy/share:${GZ_SIM_RESOURCE_PATH:-}"
export GZ_PARTITION="raio-nav2-${out##*/}"
xacro "$assets/worlds/tb3_sandbox.sdf.xacro" "headless:=$headless" > "$out/world.sdf"
xacro "$assets/urdf/gz_waffle.sdf.xacro" > "$out/waffle.sdf"

pids=()
cleanup() {
    local pid
    for pid in "${pids[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
    done
    for pid in "${pids[@]}"; do
        wait "$pid" 2>/dev/null || true
    done
}
trap cleanup EXIT
setsid gz sim -r -s "$out/world.sdf" > "$out/gazebo-server.log" 2>&1 &
pids+=("$!")
if [[ "$gui" == --gui ]]; then
    setsid gz sim -g --gui-config "$root/gazebo.config" > "$out/gazebo-gui.log" 2>&1 &
    pids+=("$!")
fi

# The route is also used by the ROS 2 reference. Spawn at its initial pose.
pose=$(python3 - "$root/route.json" <<'PY'
import json
import math
import sys
x, y, yaw = json.load(open(sys.argv[1]))["initial"]
print(f"position {{ x: {x} y: {y} z: 0.01 }} "
      f"orientation {{ z: {math.sin(yaw/2)} w: {math.cos(yaw/2)} }}")
PY
)
for _ in {1..40}; do
    if gz service -l | grep -Fx /world/default/create > /dev/null; then
        break
    fi
    sleep 0.25
done
gz service -s /world/default/create --reqtype gz.msgs.EntityFactory \
    --reptype gz.msgs.Boolean --timeout 3000 \
    --req "sdf_filename: \"$out/waffle.sdf\" name: \"turtlebot3_waffle\" pose { $pose }" \
    > "$out/launch.log" 2>&1
grep -q 'data: true' "$out/launch.log"
echo "Entity creation successful" >> "$out/launch.log"
if [[ $mode == raio-nav2-full ]]; then
    python3 "$root/scripts/prepare-nav2-params.py" "$out/params.yaml"
    timeout --kill-after=5 120 python3 -u "$root/live_nav2.py" "$root/route.json" "$map" \
        "$out/params.yaml" "$out/mission.json" \
        --robot-description "$assets/urdf/turtlebot3_waffle.urdf" \
        > "$out/mission.log" 2>&1
    test -s "$out/mission.json"
    echo "TurtleBot3 reached both goals. Results are in $out/mission.json"
    exit
fi

navigation_args=()
if [[ $mode == raio-nav2 ]]; then
    navigation_args+=(--nav2)
fi
timeout --kill-after=5 120 python3 -u "$root/native.py" "$root/route.json" "$map" "$out/mission.json" "${navigation_args[@]}" \
    > "$out/mission.log" 2>&1
test -s "$out/mission.json"
echo "TurtleBot3 completed both goals. Results are in $out/mission.json"
