# mybots-ros2: ROS 2 adapter

Two commands. Design, topic and frame list, conventions, measured results and limits:
[docs/ROS2_ADAPTER.md](../../docs/ROS2_ADAPTER.md).

| Command | What it does | Needs |
|---|---|---|
| `mybots-ros2 export <recording_dir> -o out.mcap` | a finished recording → a ROS 2 bag (MCAP) | Python and the packages in `requirements.lock`. **No ROS, no Isaac, no GPU** |
| `mybots-ros2 live <run_dir>` | follows a run while it is recorded and publishes it on ROS 2 topics. It only reads the run directory | ROS 2 Jazzy (`rclpy`). No Isaac, no GPU. Tested beside the real runtime before v0.2.0, with the earlier test vehicle |

```sh
# once: a local venv in adapters/ros2 (no system-wide install). Where python3 has no ensurepip, the system pip
# installs INTO the venv:
cd adapters/ros2
python3 -m venv --without-pip .venv
python3 -m pip --python .venv/bin/python install -r requirements.lock
python3 -m pip --python .venv/bin/python install --no-deps -e ../../packages/mybots_runtime -e .

# export
.venv/bin/mybots-ros2 export <recording_dir> -o out.mcap                       # raw images; also writes the two
                                                                               # play files and prints the play command
.venv/bin/mybots-ros2 export <recording_dir> -o out.mcap --image-transport compressed --deskew
.venv/bin/mybots-ros2 export <recording_dir> -o out.mcap --deskew-frame map    # de-skewed clouds in the map frame

# live (in a ROS 2 Jazzy environment; PYTHONPATH must hold packages/mybots_runtime and adapters/ros2)
python3 -m mybots_ros2.cli live <run_dir> [--deskew] [--stall-timeout 2]
```

`requirements.lock` lists every package of the venv with its version. `pip` also downloads `setuptools` into a
temporary build folder for the two editable installs; it is not installed.

## Code layout

| Module | Role |
|---|---|
| `reader.py` | the **only** module that knows the recording format (versions 1 to 4, dispatched on `format_version`; anything else is refused; in format 4 a stream that is not a camera or a lidar is skipped with a note, docs/ROS2_ADAPTER.md §3.1): `load()` for a finished recording, `Follower` for one that is being written |
| `plan.py` | what a recording becomes on ROS 2: topics, transforms, messages. Used by both commands, so their messages are the same |
| `export.py`, `bag.py` | the offline export and the MCAP writer |
| `live.py` | the live sequencer (no ROS) and the `rclpy` publisher |
| `messages.py`, `msgdefs.py` | message builders and message definitions |
| `camera_info.py` | CameraInfo and the measured error against the recorded lens |
| `naming.py` | topic and frame names, duplicate-topic check |
| `qos_overrides.yaml`, `fastdds_player.xml` | fixed copies of the two files for `ros2 bag play` (the exporter writes both beside each bag) |
