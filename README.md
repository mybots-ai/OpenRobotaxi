# OpenRobotaxi

**Build a robotaxi sensor rig, drive it through a simulated campus, and record camera and lidar data, all inside NVIDIA Isaac Sim.**

![RTX lidar points of the OR68 robotaxi in the garage](media/or68_lidar_points.gif)

**[Download v0.2.0](../../releases/latest)** | [Hands-on guide](studio/docs/TRY_IT_YOURSELF.md) | [Release notes](../../releases/latest) | [Report a problem](../../issues)

> [!IMPORTANT]
> Download **OpenRobotaxi-0.2.0.tar.gz** from the Releases page. This repository and GitHub's "Source code" files do not contain the vehicle model (it is too large for the repository) and do not run on their own.

## What you can do

- **Build a rig:** put cameras and a roof lidar on the OR68 robotaxi. 21 camera and 101 lidar profiles are supported.
- **Check coverage:** see what the sensors cover and where the blind zones are.
- **Drive:** follow a route through the garage and campus, or drive a preview with the keyboard.
- **Record and play back:** save camera pictures and lidar scans, and step through them together.
- **Rehearse calibration:** turn the car in front of targets in the calibration room.
- **Export to ROS 2:** convert a recording to a ROS 2 bag (MCAP).

## Requirements

| | |
|---|---|
| Isaac Sim | 6.1.0, installed in `/opt/IsaacSim` (get it from NVIDIA) |
| System | Linux with a desktop session. Tested on Ubuntu 24.04 |
| Graphics card | NVIDIA RTX. Tested on one L40S (48 GB) only |
| Internet | Once, to download NVIDIA's sensor files (about 824 MB) |

Other systems, graphics cards and Isaac Sim versions have not been tested.

**Python packages:** `numpy` 2.5.5 and `lanelet2` 1.2.3 for the system `python3`. The Drive screen and every drive need them. Install them once:

```sh
# Only if pip is missing:
sudo apt update
sudo apt install python3-pip

# The two packages:
python3 -m pip install --user --break-system-packages numpy==2.5.5 lanelet2==1.2.3
```

`--break-system-packages` is needed because Ubuntu 24.04 otherwise refuses the install, and `--user` puts the packages in your home folder only.

## Quick start

1. Download `OpenRobotaxi-0.2.0.tar.gz` from [Releases](../../releases/latest).
2. In a terminal on the desktop, in the folder with the download:

```sh
tar -xzf OpenRobotaxi-0.2.0.tar.gz
cd OpenRobotaxi-0.2.0/studio

# Once: download NVIDIA's sensor files
/opt/IsaacSim/python.sh tools/cache_sensor_assets.py

# Start the app
./run_studio.sh
```

The first start takes several minutes. Then follow the [hands-on guide](studio/docs/TRY_IT_YOURSELF.md).

## Good to know

- OpenRobotaxi contains no self-driving software, and there is no other traffic on the campus.
- 40 physics values of the car are estimates. Do not rely on its turning radius or braking distance.
- Cameras and lidars are simulated and have not been compared with real ones.
- Calibration in the app is a rehearsal without an official pass or fail. The lidar part works for the Ouster OS1 128x1024 only.
- Drives run slower than real time: about 8 times slower on the test computer with one camera and one lidar.
- Radar and ultrasonic sensors are planned for v0.3.0.
- At every start, the terminal shows a red error about isaacsim.robot.policy.examples. This is a demo of Isaac Sim that OpenRobotaxi does not use. You can ignore it.

## What is in this repository

| Folder | Contents |
|---|---|
| [`studio/`](studio/README.md) | The app, the headless runtime, example rigs and documents |
| [`studio/adapters/ros2/`](studio/adapters/ros2/README.md) | The ROS 2 adapter |
| `campus/` | The garage, campus and calibration hall, with the map |
| `vehicle/` | The OR68 vehicle data. The 3D model is only in the release download |

Do not change or add files in `campus/` or `vehicle/`: the app checks them and refuses to start if they differ.

## Help

Found a problem? [Open an issue](../../issues) with your system, graphics card, Isaac Sim version and what you did.

## Licence

Copyright 2026 mybots, Inc. Licensed under the [Apache License 2.0](LICENSE).

- Third-party components keep their own licences: [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
- NVIDIA Isaac Sim and its sensor files are not included and have their own terms. OpenRobotaxi is an independent project and is not endorsed by NVIDIA.
- The names MyBots and OpenRobotaxi and their logos are not covered by the licence. See [NOTICE](NOTICE).
