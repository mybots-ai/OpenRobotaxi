# Changelog

## 0.2.0

The first public version of OpenRobotaxi. More about it: docs/RELEASE_NOTES_V020.md.

- The OpenRobotaxi desktop app and its headless runtime, on NVIDIA Isaac Sim 6.1.0.
- One vehicle: the OpenRobotaxi OR68 (vehicle v0.2.0), on its campus (campus v0.6.6).
- Sensors: cameras on the 11 camera mounts and one lidar on the roof lidar mount, each at its design position.
  21 NVIDIA camera profiles and 101 NVIDIA lidar profiles are supported (docs/SUPPORTED_SENSORS.md). Radar and
  ultrasonic are shown greyed out; they are planned for v0.3.0.
- Build a rig, check what each sensor sees, drive the car on the campus routes and record the sensors.
- Play a recording in the app. Export it to a ROS 2 bag (MCAP), or follow a run live on ROS 2
  (adapters/ros2/README.md).
- Calibration hall: rehearsal runs only, not official results.
