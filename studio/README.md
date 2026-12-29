# OpenRobotaxi

Desktop app and headless runtime for the OpenRobotaxi OR68, on **Isaac Sim 6.1**.

OpenRobotaxi was called MyBots Studio up to v0.1.1.

**Version 0.2.0**, the first public version: [release notes](docs/RELEASE_NOTES_V020.md), [changelog](CHANGELOG.md).

- **Sensors:** v0.2.0 supports cameras and lidar. Radar and ultrasonic are not available yet and are planned for v0.3.0. The sensor list offers cameras and lidars only; the radar mounts and the ultrasonic heads of the car are shown greyed out with "Coming in v0.3.0", and no sensor can be placed on them (the command line and the runtime say "Not available in v0.2.0. Planned for v0.3.0.").
- **Lidar room calibration:** tested and available for the Ouster OS1 128x1024 only. Other lidars have not been tested in the calibration room, so OpenRobotaxi does not calculate their position. Their data is still recorded and can be used with your own calibration software. Calibration in the app is a rehearsal, not an official result.
- **Cameras:** the cameras are simulated. Their lens, colours and image quality have not been compared with real cameras.
- **Roadmap:** v0.3.0: radar and ultrasonic. Campus v0.7.0: collision shapes for the campus objects that have none.

Start with the hands-on guide, [docs/TRY_IT_YOURSELF.md](docs/TRY_IT_YOURSELF.md).

## What you need
- Linux with an NVIDIA GPU and NVIDIA Isaac Sim 6.1.0 installed in `/opt/IsaacSim`. OpenRobotaxi was tested on one
  computer only, with Isaac Sim in that folder.
- The system `python3` for the runtime commands, and a desktop session (`DISPLAY`) for the app. Headless runs need no
  desktop.
- Disk space: about 824 MB for the offline sensor-asset cache, plus the recordings. The app shows the expected size of
  a recording before you start it.

**Python packages:** `numpy` 2.5.5 and `lanelet2` 1.2.3 for the system `python3`. The Drive screen and every drive need them. Install them once:

```sh
# Only if pip is missing:
sudo apt update
sudo apt install python3-pip

# The two packages:
python3 -m pip install --user --break-system-packages numpy==2.5.5 lanelet2==1.2.3
```

`--break-system-packages` is needed because Ubuntu 24.04 otherwise refuses the install, and `--user` puts the packages in your home folder only.

## Set up and run

**No outward transmission.** Every Isaac Sim launch of OpenRobotaxi runs isolated: no crash upload, no telemetry, its
own Kit config, and NVIDIA sensor assets only from the offline cache. One thing cannot be switched off: at every start,
Isaac Sim itself asks the DNS for the address of an NVIDIA-internal server name. On the test computer, where that
name has no address, Isaac Sim sent nothing but these DNS questions, and no connection followed. What it does on a
network where that name has an address was not tested: whether it then connects anywhere or sends more is not known.

```sh
cd <OpenRobotaxi folder>                       # the folder that holds run_studio.sh
# once: the offline NVIDIA sensor-asset cache (the ONLY step that downloads; ~824 MB)
/opt/IsaacSim/python.sh tools/cache_sensor_assets.py
# the app (OpenRobotaxi)
./run_studio.sh
# the headless runtime (the same path the app's Drive button uses)
PYTHONPATH=packages/mybots_runtime python3 -m mybots_runtime.cli_run --rig rigs/examples/or68_first_drive.rig.json \
    --route garage_exit_short --run-dir workspace/runs/cli_test
```

## What it is
Three parts:

- **`mybots_studio`:** the OpenRobotaxi desktop app (an Isaac 6.1 Kit app). You:
  1. load the OR68 in the garage (from the pinned campus release);
  2. pick mounts on the car and put sensors on them;
  3. check coverage and preview the sensor output;
  4. save a **rig file**;
  5. press **Drive**.
- **`mybots_runtime`:** a headless runtime with no UI. It:
  - drives the car on the campus;
  - creates the RTX sensors from the rig file;
  - records runs;
  - is used from the command line and by the app's Drive button.

  The shared pieces live here as pure Python: rig-file schema, sensor profiles, pinned-input resolution.
- **`adapters/ros2` (`mybots-ros2`):** converts a recording to a ROS 2 bag (MCAP) with no ROS install, and can follow a
  run and publish it live with ROS 2 Jazzy. A separate package and process ([docs/ROS2_ADAPTER.md](docs/ROS2_ADAPTER.md)).
  It needs its own Python packages, installed into a local environment as its README says
  ([adapters/ros2/README.md](adapters/ros2/README.md); pinned in `adapters/ros2/requirements.lock`): mcap, mcap-ros2-support,
  zstandard, lz4, numpy, Pillow and opencv-python-headless. The app itself does not need them.

## Vehicle and campus

| Input | Version |
|---|---|
| Vehicle: OpenRobotaxi OR68 | `v0.2.0` |
| Environment: MyBots garage and outdoor campus, with the calibration hall and the Lanelet2 map | `v0.6.6` |
| Isaac Sim | `6.1.0` (sensor assets from the offline cache) |

`data/compatibility.json` names them. OpenRobotaxi uses only these versions: before the app opens the scene and before
every run, it checks the vehicle and campus files and refuses to go on if a file is missing or changed, naming the
file. Then copy that file again from the download.

## Documents

| Document | Contents |
|---|---|
| [docs/TRY_IT_YOURSELF.md](docs/TRY_IT_YOURSELF.md) | Hands-on guide: open OpenRobotaxi, build a rig, record, view the recording, calibration rehearsal, what to note |
| [docs/RELEASE_NOTES_V020.md](docs/RELEASE_NOTES_V020.md) | What v0.2.0 contains |
| [docs/SUPPORTED_SENSORS.md](docs/SUPPORTED_SENSORS.md) | The supported camera and lidar profiles, and why the others are not supported |
| [docs/RECORDING_FORMAT.md](docs/RECORDING_FORMAT.md) | What a recording folder holds |
| [docs/ROS2_ADAPTER.md](docs/ROS2_ADAPTER.md) | The ROS 2 adapter: topics, frames, time, recording formats, live mode, known limitations |

## Licence
- Licensed under the Apache License 2.0 (see [LICENSE](LICENSE) and [NOTICE](NOTICE)); third-party components: [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md); how to cite: [CITATION.cff](CITATION.cff).
- The Apache License gives no permission to use the names MyBots and OpenRobotaxi or their logos, except to say where this work comes from. See [NOTICE](NOTICE).
