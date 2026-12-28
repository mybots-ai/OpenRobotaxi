# OpenRobotaxi 0.2.0

OpenRobotaxi 0.2.0 is the first public version. Build a sensor rig on the OR68 robotaxi, drive it through a simulated garage and campus, and record camera and lidar data, inside NVIDIA Isaac Sim.

This release targets **Isaac Sim 6.1.0**. It was tested on **Ubuntu 24.04** with one **NVIDIA L40S**.

## Try it

```sh
tar -xzf OpenRobotaxi-0.2.0.tar.gz
cd OpenRobotaxi-0.2.0/studio
/opt/IsaacSim/python.sh tools/cache_sensor_assets.py   # once, about 824 MB from NVIDIA
./run_studio.sh
```

Then follow the hands-on guide in `studio/docs/TRY_IT_YOURSELF.md`.

## Highlights

- **OR68 robotaxi** with 11 camera mounts and a roof lidar mount.
- **21 camera and 101 lidar profiles**, each checked on the car before it was included.
- **Coverage view:** what the sensors see around the car, and where the blind zones are.
- **Drives:** three routes from 40 m to 406 m through the garage and campus, or a keyboard preview drive.
- **Recordings:** camera pictures and lidar scans, stepped through together.
- **Calibration room:** the car turns in front of the targets, and OpenRobotaxi calculates the position of the cameras and of the Ouster OS1 128x1024 lidar in their design positions. Results are a rehearsal, without an official pass or fail.
- **ROS 2:** export a recording to a ROS 2 bag (MCAP), or publish a run live with ROS 2 Jazzy.
- **No telemetry:** telemetry and crash upload are switched off.

## Known limitations

- No self-driving software, and no other traffic on the campus.
- 40 physics values of the car are estimates. Do not rely on its turning radius or braking distance.
- Cameras and lidars are simulated and have not been compared with real ones.
- Lidar brightness (intensity) is not repeatable between two runs of the same drive. Point positions are.
- Drives run slower than real time: about 8 times slower on the test computer with one camera and one lidar.
- Radar and ultrasonic sensors are planned for v0.3.0.

## Get help

Open an issue with your system, graphics card, Isaac Sim version and what you did.

Licensed under Apache 2.0. Copyright 2026 mybots, Inc.
