#!/usr/bin/env bash
# Run Nav2 and the TurtleBot adapter in Ubuntu / WSL, optionally with Studio.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
controller=$(cd "$here/../behavior_controllers" && pwd)
cache="${XDG_CACHE_HOME:-$HOME/.cache}/turtlebot-adapter"
if [[ $1 != companion || $# -gt 2 || ( $# -eq 2 && $2 != --adapter-only ) ]]; then
    echo "Usage: bash loopback.sh companion [--adapter-only]" >&2
    echo "Companion streams system microphone audio to OpenAI while active." >&2
    exit 2
fi
profile=turtlebot3/companion
ports=(8764 8766)
if [[ $2 != --adapter-only ]]; then
    ports+=(8765)
    echo "Companion streams system microphone audio to OpenAI while active. Ctrl+C stops the demo."
fi
cd "$controller"
export PATH="$cache/tools/bin:$PATH"
if ! command -v uv >/dev/null; then
    echo "Installing uv in $cache/tools for this demo"
    /usr/bin/python3 -m pip install --target "$cache/tools" uv==0.14.0
fi
if [[ $2 != --adapter-only ]]; then
    export UV_PROJECT_ENVIRONMENT="$cache/controller"
    uv sync --locked --python /usr/bin/python3 --no-install-project
fi

# Use Ubuntu's ROS bindings and an isolated installation of the adapter.
adapter_python="$cache/adapter/bin/python"
if [[ ! -x "$adapter_python" ]]; then
    uv venv --system-site-packages --python /usr/bin/python3 "$cache/adapter"
fi
uv pip install --python "$adapter_python" -e "$here" -e "$controller/behavior_adapter"

# Keep ROS packages out of the controller's import path.
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID="${TURTLEBOT_DEMO_DOMAIN:-88}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
if [[ -n "$(ros2 node list --no-daemon)" ]]; then
    echo "ROS domain $ROS_DOMAIN_ID is busy. Use a free TURTLEBOT_DEMO_DOMAIN." >&2
    exit 1
fi
for port in "${ports[@]}"; do
    if [[ -n "$(ss -H -ltn "sport = :$port")" ]]; then
        echo "Local port $port is busy. Stop the previous demo first." >&2
        exit 1
    fi
done

log=$(mktemp -d -t turtlebot-studio.XXXXXXXX)
echo "Nav2 log: $log/nav2.log"
services=()
start_service() {
    # Defer interrupts until we have recorded the new process group.
    local interrupted=0
    trap 'interrupted=1' INT TERM HUP
    setsid env --default-signal=INT "$@" &
    services+=("$!")
    trap 'exit 130' INT TERM HUP
    if (( interrupted )); then exit 130; fi
}

services_running() {
    local pid
    for pid in "${services[@]}"; do
        # The leader can exit before its children, or still be entering setsid.
        if kill -0 -- "-$pid" 2>/dev/null || kill -0 "$pid" 2>/dev/null; then
            return 0
        fi
    done
    return 1
}

cleanup() {
    trap '' INT TERM HUP
    trap - EXIT
    (( ${#services[@]} )) || return 0
    echo "Stopping TurtleBot demo on ROS domain $ROS_DOMAIN_ID..." >&2
    local pid signal attempt
    # Let ros2 launch coordinate Nav2 shutdown. Never wait on one service
    # before the others have received their interrupt.
    for pid in "${services[@]}"; do
        kill -INT "$pid" 2>/dev/null || true
    done
    # Allow 7 seconds for graceful shutdown, then 2 more after SIGTERM.
    local ticks=70
    for signal in TERM KILL; do
        for ((attempt=0; attempt<ticks; attempt++)); do
            services_running || break 2
            sleep 0.1
        done
        for pid in "${services[@]}"; do
            kill -s "$signal" -- "-$pid" 2>/dev/null || kill -s "$signal" "$pid" 2>/dev/null || true
        done
        ticks=20
    done
    wait "${services[@]}" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM HUP
# Keep the simulated goal checker inside the companion's 35 cm arrival bound.
params=$(ros2 pkg prefix --share nav2_bringup)/params/nav2_params.yaml
/usr/bin/python3 - "$params" "$log/companion.yaml" <<'PY'
import sys
import yaml
with open(sys.argv[1]) as source:
    params = yaml.safe_load(source)
params["controller_server"]["ros__parameters"]["general_goal_checker"]["xy_goal_tolerance"] = 0.30
with open(sys.argv[2], "w") as target:
    yaml.safe_dump(params, target)
PY
# The shared Jazzy component container can hang on SIGINT. Give each Nav2
# node its own process, all in the launcher's dedicated process group.
start_service ros2 launch nav2_bringup tb3_loopback_simulation.launch.py \
    use_rviz:=False use_composition:=False params_file:="$log/companion.yaml" >"$log/nav2.log" 2>&1
sim=$!
start_service "$adapter_python" -m turtlebot_adapter serve "$profile"
adapter=$!

# An action server can be discoverable before Nav2 has a map transform.
# Only send the demo pose while the adapter is waiting for localization.
initial='{header: {frame_id: map}, pose: {pose: {position: {x: -2.0, y: -0.5}, orientation: {w: 1.0}}}}'
deadline=$((SECONDS + 45))
until (( SECONDS >= deadline )); do
    kill -0 "$adapter"
    kill -0 "$sim"
    state=$(curl -fs --max-time 1 http://127.0.0.1:8766/state || true)
    if [[ $state == *'"pose": null'* ]]; then
        timeout -k 1 5 ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
            "$initial" >>"$log/pose.log" || true
        sleep 1
    elif [[ $state == *'"ready": true'* ]] && \
        timeout -k 1 4 ros2 lifecycle get --no-daemon /bt_navigator 2>/dev/null | grep -q '^active '; then
        break
    else
        sleep 0.25
    fi
done
if (( SECONDS >= deadline )); then
    echo "Nav2 did not localize and activate. Check $log/nav2.log" >&2
    exit 1
fi
if [[ $2 == --adapter-only ]]; then
    echo "Nav2 ready. Keep this terminal open. Ctrl+C stops the simulator and adapter."
    echo "From behavior_controllers in PowerShell, run: uv run behaviors serve $profile"
    echo "Starting Studio streams system microphone audio to OpenAI while voice is active."
else
    start_service env PYTHONPATH="$controller/src" "$UV_PROJECT_ENVIRONMENT/bin/python" \
        -m behavior_controllers serve "$profile"
fi
wait -n "${services[@]}"
