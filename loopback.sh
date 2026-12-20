#!/usr/bin/env bash
# Run the complete simulation in Ubuntu / WSL, independent of a Windows .venv.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd)
controller=$(cd "$here/../behavior_controllers" && pwd)
cache="${XDG_CACHE_HOME:-$HOME/.cache}/turtlebot-adapter"
case "${1:-navigation}" in
    navigation|companion) profile=turtlebot3/${1:-navigation} ;;
    *) echo "Usage: bash loopback.sh [navigation|companion]" >&2; exit 2 ;;
esac
if [[ $profile == turtlebot3/companion ]]; then
    echo "Companion streams system microphone audio to OpenAI while active. Ctrl+C stops the demo."
fi
cd "$controller"
export UV_PROJECT_ENVIRONMENT="$cache/controller"
export PATH="$cache/tools/bin:$PATH"
if ! command -v uv >/dev/null; then
    echo "Installing uv in $cache/tools for this demo"
    /usr/bin/python3 -m pip install --target "$cache/tools" uv==0.14.0
fi
uv sync --locked --python /usr/bin/python3 --no-install-project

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
for port in 8764 8765 8766; do
    if [[ -n "$(ss -H -ltn "sport = :$port")" ]]; then
        echo "Local port $port is busy. Stop the previous demo first." >&2
        exit 1
    fi
done

log=$(mktemp -d -t turtlebot-studio.XXXXXXXX)
echo "Nav2 log: $log/nav2.log"
cleanup() {
    trap - EXIT INT TERM
    for pid in ${studio:-} ${adapter:-} ${sim:-}; do
        if kill -0 "$pid" 2>/dev/null; then
            kill -INT "$pid" 2>/dev/null || true
            wait "$pid" || true
        fi
    done
}
trap cleanup EXIT
trap 'exit 130' INT TERM
nav_args=()
if [[ $profile == turtlebot3/companion ]]; then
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
    nav_args+=("params_file:=$log/companion.yaml")
fi
setsid env --default-signal=INT ros2 launch nav2_bringup tb3_loopback_simulation.launch.py \
    use_rviz:=False "${nav_args[@]}" >"$log/nav2.log" 2>&1 &
sim=$!
setsid env --default-signal=INT "$adapter_python" -m turtlebot_adapter serve "$profile" &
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
        timeout 5 ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
            "$initial" >>"$log/pose.log" || true
        sleep 1
    elif [[ $state == *'"ready": true'* ]] && \
        timeout 4 ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q '^active '; then
        break
    else
        sleep 0.25
    fi
done
if (( SECONDS >= deadline )); then
    echo "Nav2 did not localize and activate. Check $log/nav2.log" >&2
    exit 1
fi
# Prefer the distro command. A private Ubuntu package extraction is useful on WSL without sudo.
if [[ $profile == turtlebot3/companion ]] && ! command -v espeak-ng >/dev/null; then
    if [[ -x "$cache/speech/usr/bin/espeak-ng" ]]; then
        speech_lib="$cache/speech/usr/lib/$(dpkg-architecture -qDEB_HOST_MULTIARCH)"
        export PATH="$cache/speech/usr/bin:$PATH" LD_LIBRARY_PATH="$speech_lib:${LD_LIBRARY_PATH:-}"
        export ESPEAK_DATA_PATH="$speech_lib"
    else
        echo "Install espeak-ng to enable message playback." >&2
    fi
fi
PYTHONPATH="$controller/src" setsid env --default-signal=INT "$UV_PROJECT_ENVIRONMENT/bin/python" \
    -m behavior_controllers serve "$profile" &
studio=$!
wait -n "$studio" "$adapter" "$sim"
