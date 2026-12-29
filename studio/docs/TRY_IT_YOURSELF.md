# Hands-on guide

In this guide you put sensors on the OR68, check what they see, record a short drive, play it back and export it to ROS 2. Plan about 1 hour, plus the first start.

**Contents**

1. [Start the app](#1-start-the-app)
2. [Build a rig](#2-build-a-rig)
3. [Check the coverage](#3-check-the-coverage)
4. [Try a preview drive](#4-try-a-preview-drive)
5. [Record a drive](#5-record-a-drive)
6. [Play the recording](#6-play-the-recording)
7. [Export to ROS 2](#7-export-to-ros-2)
8. [Rehearse a calibration](#8-rehearse-a-calibration)
9. [Run without the app](#9-run-without-the-app)
10. [Good to know](#10-good-to-know)
11. [If something goes wrong](#11-if-something-goes-wrong)

**Words used on the screen**

| Word | Meaning |
|---|---|
| Rig | The set of sensors on the car |
| Mount | A place on the car where a sensor can sit |
| RTX output | The simulated picture or scan of a sensor |

## Before you start

Set OpenRobotaxi up as the [README](../README.md) says: Isaac Sim 6.1.0 in `/opt/IsaacSim`, and NVIDIA's sensor files downloaded once.

**Python packages:** `numpy` 2.5.5 and `lanelet2` 1.2.3 for the system `python3`. The Drive screen and every drive need them. Install them once:

```sh
# Only if pip is missing:
sudo apt update
sudo apt install python3-pip

# The two packages:
python3 -m pip install --user --break-system-packages numpy==2.5.5 lanelet2==1.2.3
```

`--break-system-packages` is needed because Ubuntu 24.04 otherwise refuses the install, and `--user` puts the packages in your home folder only.

All commands in this guide are run in the `studio` folder, the one that holds `run_studio.sh`.

## 1. Start the app

In a terminal on your desktop:

```sh
./run_studio.sh
```

A garage with the OR68 appears. A normal start takes 30 to 60 seconds. The first start of a new folder takes over 4 minutes.

The screens are along the top: **Vehicle, Sensors, Coverage, Rig, Drive, Recordings, Calibration**.

To quit, close the window.

## 2. Build a rig

OpenRobotaxi comes with two example rigs:

| Rig | Sensors |
|---|---|
| `or68_first_drive` | Front camera and roof lidar. Opens at the start |
| `or68_surround` | Cameras all around and roof lidar |

1. On **Rig**, click the rig you want to start from.
2. On **Sensors**, click a mount in the list on the left, for example **Front centre camera** or **Roof lidar**.
3. In **Sensor settings** on the right, click the sensor name to open the sensor list, and click a profile to use it. To search, click in the search box and type, for example `OS0` or `hawk`.
4. For a camera with a high fixed rate, pick a **Rate**. 30 Hz is a safe choice.
5. To take a sensor off, click **Remove sensor**.
6. To see what one sensor produces, click **Show RTX output**. It takes a few seconds.
7. On **Rig**, click **Save as...** and give the rig a name in lowercase letters, digits and `_`, for example `my_first_rig`.

What to know:

- Cameras go on the 11 camera mounts, and one lidar goes on the roof lidar mount. You choose the model. The position and angle of each mount are fixed.
- Radar mounts and ultrasonic heads are greyed out with "Coming in v0.3.0".
- The sensor list shows supported sensors only: 21 camera and 101 lidar profiles. The full list is in [SUPPORTED_SENSORS.md](SUPPORTED_SENSORS.md).
- Your rigs are saved in `workspace/rigs/`. An example rig is never written over: **Save** on an example rig opens **Save as** instead.
- Errors (red) block saving and driving. Warnings (yellow) do not. The top bar counts both; click a count to see the list.

## 3. Check the coverage

On **Coverage** you see what each sensor covers around the car, and a table of the covered area per direction and distance. The side view shows the blind zone on the ground in front of and behind the car.

To see real sensor output, click **Start live view**. Only one sensor can be live at a time: click **Stop live view** before you start the next one.

## 4. Try a preview drive

A preview drive lets you drive the car yourself. Nothing is recorded and no sensor runs.

1. On **Drive**, pick a route.
2. Select **Preview drive (no sensor data)** and choose **Driver: Keyboard**.
3. Click **Start: Preview drive**, then click into the 3D view so that it gets the keys.

| Key | Action |
|---|---|
| W or Up | Faster |
| S or Down | Slower, brake |
| A or Left, D or Right | Steer |
| Space | Emergency stop (stays on) |
| R | Back to the start |

**Stop** ends the drive. On the test computer the car moved at about 0.4 of real speed.

## 5. Record a drive

1. On **Drive**, choose a route:

   | Route | Length |
   |---|---|
   | `garage_exit_short` | 40 m, out of the garage |
   | `garage_hall_loop` | 200 m |
   | `garage_j1_loop` | 406 m |

2. Select **Run with rig**, keep **Record sensor data** on, and click **Start: Run with rig**.

The screen shows the expected time and disk use before you start, and the progress during the drive. When the drive is over, OpenRobotaxi opens **Recordings** by itself.

What to know:

- The first 45 to 50 seconds show **starting ...** and **waiting for the first frame ...**.
- The window reacts slowly during a drive. OpenRobotaxi slows itself down so that the drive gets the graphics card.
- **Stop** ends the drive early and keeps what was recorded.
- The recording is saved in `workspace/runs/<UTC time>_<route>/`. What the folder holds is described in [RECORDING_FORMAT.md](RECORDING_FORMAT.md).

How long it takes, measured on the test computer with one camera at 10 Hz and one Ouster OS1, after about 1 minute of start-up:

| Route | Driving time |
|---|---|
| `garage_exit_short` | about 1.7 minutes |
| `garage_hall_loop` | about 7 minutes |

More sensors and higher camera rates make a drive slower. The first drive in a new folder also takes longer: about 7 minutes instead of about 3.

## 6. Play the recording

On **Recordings**, the newest recording is at the top. Click it to see the camera pictures and the lidar points from above.

Drag the slider under the pictures and let go, or click **<** and **>**. The camera picture and the lidar points change together. There is no play button.

A finished drive is marked **Completed**, in green or, when its lidar scan quality is over the limit, in yellow. Its checks are listed on the right. Times are in UTC.

## 7. Export to ROS 2

The ROS 2 adapter converts a recording to a ROS 2 bag (MCAP). It needs no ROS installation. Set it up once as [adapters/ros2/README.md](../adapters/ros2/README.md) says, then:

```sh
adapters/ros2/.venv/bin/mybots-ros2 export <run folder> -o /tmp/try.mcap --image-transport compressed --deskew
```

The export takes a few seconds and prints the exact `ros2 bag play` command.

| Tool | How |
|---|---|
| Foxglove Studio | Open the `.mcap` file |
| ROS 2 Jazzy | `ros2 bag info /tmp/try.mcap`, then the `ros2 bag play` command that the export printed |
| RViz2 | While the bag plays: `rviz2 -d adapters/ros2/rviz/or68_first_drive.rviz --ros-args -p use_sim_time:=true`. This view file has not been tried in RViz2 yet |

Do not add `--clock`: the bag has its own `/clock`. Topics, frames and live mode are described in [ROS2_ADAPTER.md](ROS2_ADAPTER.md).

## 8. Rehearse a calibration

In the calibration room the car stands on a turntable and turns in front of targets. OpenRobotaxi records the turn and calculates where each sensor sits on the car.

1. Open **Calibration**. The screen shows an estimate of the time and the disk space.
2. Click **Start** and wait until the screen says **Finished - rehearsal, not judged**.

The run takes place in the background. The screen shows the deck angle and a progress bar; the 3D view does not show the car turning.

The **Checks** table then shows the measured values next to their limits. The files are in the run folder, `workspace/calibration/<UTC time>_<rig name>/`:

| File | Contents |
|---|---|
| `result.json` | Everything the table shows |
| `estimates/camera_<id>.json` | The measured position of each camera |
| `estimates/lidar_<id>.json` | The measured position of the lidar |

What to know:

- A run in the app is a rehearsal. It gives measured values, not an official pass or fail.
- The lidar position is calculated for the Ouster OS1 128x1024 only. Other lidars are recorded, and you can use their data with your own calibration software.
- Units, frames and the meaning of every value are described in [CALIBRATION_RESULTS.md](CALIBRATION_RESULTS.md).

## 9. Run without the app

The same drive runs from a terminal, without a desktop:

```sh
PYTHONPATH=packages/mybots_runtime python3 -m mybots_runtime.cli_run \
    --rig rigs/examples/or68_first_drive.rig.json --route garage_exit_short \
    --run-dir workspace/runs/my_run
```

The last lines print the result and the real-time factor (simulated seconds divided by real seconds).

Run one job at a time. A drive in the app and a drive from the terminal both need the graphics card.

## 10. Good to know

These look odd, but are normal:

| You see | Why |
|---|---|
| **Vehicle physics: 40 estimated values** (yellow) | Some values of the car are estimates. Always shown |
| **Messages from Isaac Sim (N)** | Messages of the simulator. A problem only if the button is red |
| The 3D view looks through the garage walls and roof | So that the car is never hidden |
| The glass ring at the roof lidar disappears during a live view | The simulator would otherwise block the lidar. It comes back |
| Yellow lines about ground blind zones on **Coverage** | What the sensors cannot see close to the car. Not an error |
| A few lidar scans marked **thinned** or **skipped** | Happens now and then in the simulator |
| Two identical drives do not give exactly the same lidar points | A limit of the simulator. See below |

**Lidar repeatability.** Walls and the ground are in the same place in two runs of the same drive. Single points are not: at object edges they can differ by more than 5 cm, and the brightness (intensity) of an object can differ between runs. Compare surfaces and point counts, not point by point.

## 11. If something goes wrong

**The app freezes.** A watchdog closes it: after about 1 minute when a sensor picture or live view hangs, and after about 5 minutes at any other moment. If a start hangs, press **Ctrl+C** in the terminal. At the next start, the first screen says that the last session was stopped.

The next start replaces the session log, so copy it first:

```sh
cp workspace/logs/studio-kit.log workspace/logs/problem-1.log
```

**Where the logs are** (under `workspace/`):

| What | Where |
|---|---|
| The app session | `logs/studio-kit.log` |
| A freeze ended by the watchdog | `logs/watchdog/` |
| One drive | `runs/<run>/`: `run.log`, `kit.log`, `error.txt` (if it failed), `summary.json` |

**Report a problem.** Open an issue and include:

1. What you did, in order: screen, buttons, rig, route, sensors.
2. What you saw (the exact message or a screenshot) and what you expected.
3. Your system, graphics card and Isaac Sim version.
4. The log files above.
