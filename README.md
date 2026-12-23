# TurtleBot3 adapter

Drive a simulated TurtleBot3 from Behavior Studio using ROS 2 Jazzy and Nav2. The adapter implements the Behavior Controllers v1 provider protocol. The `turtlebot3/companion` profile provides `navigate_to`, a read-only map and system audio for the controller's shared voice, music and reminder behaviors.

## Run the loopback demo

Use Ubuntu 24.04 or WSL 2 with ROS 2 Jazzy installed. Check out this repository as `turtlebot_adapter` beside `behavior_controllers` with its `profiles/turtlebot3` directory. Install any missing packages once.

```bash
sudo apt update
sudo apt install python3-pip libpulse0 curl iproute2 \
    ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-loopback-sim \
    ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-diagnostic-updater
```

Set `OPENAI_API_KEY` in the shell or in `../behavior_controllers/.env`. Check the default PulseAudio input and output devices. WSLg routes them through Windows.

**The controller streams microphone audio to OpenAI while the voice session runs**, including while music plays. Usage charges may apply. Stop the launcher with Ctrl+C even if you already closed the Studio tab.

```bash
bash loopback.sh companion
```

The launcher uses Ubuntu's ROS packages in an adapter environment and the controller lockfile in a separate environment under `~/.cache/turtlebot-adapter`. If uv is missing it installs a private copy in that cache. It starts a local-only simulation on ROS domain 88, starts the adapter, sets the initial pose and waits for localization and an active navigator before launching Studio. Set `TURTLEBOT_DEMO_DOMAIN` to select another unused domain. The terminal prints the Nav2 log location. Ctrl+C stops the demo.

Open [Studio](http://127.0.0.1:8765/) and choose **Navigate to** in the sidebar. Run the sample goal (−1, −0.5, 0) from the initial pose (−2, −0.5, 0). The mint arrow is the robot and the blue ring is the requested goal. Click the map to read coordinates for your next trip. Use **Stop** on an active run to cancel it.

## Use a Windows Spotify login with WSL

If Spotify and Soloist are already set up on Windows, run Studio in PowerShell so it uses that same account and receiver. Stop any previous demo with Ctrl+C first.

1. In WSL, from `turtlebot_adapter`, run `bash loopback.sh companion --adapter-only`. Wait for **Nav2 ready** and keep the terminal open.
2. In PowerShell, from the sibling `behavior_controllers` directory, run `uv run behaviors serve turtlebot3/companion`. Voice starts with Studio. Open [Studio](http://127.0.0.1:8765/).
3. To stop, press Ctrl+C in PowerShell first, then in WSL.

Run `uv run spotify-login` from `behavior_controllers` on the same OS as Studio if authorization is needed. See [Connect Spotify](../behavior_controllers/docs/behavior-studio.md#connect-spotify) for Soloist setup. Saved places and reminders also use the Studio user's home directory.

## Try the companion

Choose **Play music**, search Spotify by title or artist and select a recording. The companion can also set, list and cancel reminders. Use **Remember place** after a drive, then ask for a trip by name. The controller manages saved places and patrols. For “Go to my desk and say dinner is ready,” the voice session waits for the trip to succeed before speaking. Raw coordinate entry stays in Studio. The laptop provider exposes ordered 24 kHz mono microphone blocks and a single speaker shared by `play_audio` and drainable `stream_audio`. Only opening a companion audio session starts capture.

## Run the adapter separately

Start the Jazzy loopback simulator and set the initial pose in RViz first. With uv installed, use the same ROS domain as the simulator. Skip the two uv commands if the launcher already created the environment.

```bash
source /opt/ros/jazzy/setup.bash
env_dir="${XDG_CACHE_HOME:-$HOME/.cache}/turtlebot-adapter/adapter"
uv venv --system-site-packages --python /usr/bin/python3 "$env_dir"
uv pip install --python "$env_dir/bin/python" -e . -e ../behavior_controllers/behavior_adapter
"$env_dir/bin/python" -m turtlebot_adapter serve turtlebot3/companion
```

Use port 8764 for the adapter and 8766 for the map, or override them with `--port` and `--map-port`. Run the controller in a separate terminal in its own Linux environment on the same machine. Use `behaviors serve turtlebot3/companion` with the matching `--robot-port`.

## Pose and operation contracts

- `base.pose` is a read-only `localized-pose2d.v1` stream independent of `base.motion`. A sample carries the map frame, a digest of grid geometry and occupancy, a simulation epoch and a validity flag. A valid sample includes x, y, yaw and stationary status. The monotonic timestamp advances with new transforms. Stale or invalid samples cannot support navigation by name.
- For the companion demo the launcher generates a temporary copy of the installed Jazzy parameters with a 30 cm XY goal tolerance. This helps avoid repeated recoveries near home. Leave space between teaching locations.

- `navigate_to` accepts `map-pose2d.v1`. Supply finite absolute `x` and `y` coordinates in metres in the map frame. Optional `yaw` defaults to zero radians, increasing counterclockwise from +X. Success returns `empty.v1`.
- Each handle tracks its own `NavigateToPose` action. The adapter rejects concurrent goals from other local sessions. Rejection and abort report failures. Cancellation waits up to two seconds for termination and stop confirmation. If the result is uncertain the adapter keeps the drive locked. Verify the simulation has stopped before restarting a faulted service.
- This implementation targets the Jazzy loopback simulator with simulation time. It verifies 100 ms of unchanged, fresh odom-to-base transforms after a terminal result. Exact transform equality assumes idealized simulation. Real hardware or noisy physics would require a different stop check. Keep this demo separate from other ROS command sources.
- The viewer reads the static occupancy grid, TF pose and Nav2 plan. Map clicks never command the robot. Studio sends all motion requests through the controller.

## Test and refresh the offline manifest

Use the environment above. Tests use fake devices and ROS action futures. They need ROS message types but no running graph. Manifest generation also works without ROS.

```bash
"$env_dir/bin/python" -m unittest discover -s tests -v
"$env_dir/bin/python" -m turtlebot_adapter check turtlebot3/companion \
    --output ../behavior_controllers/profiles/turtlebot3/companion.manifest.json
```
