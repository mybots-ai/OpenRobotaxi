# Calibration results

**A rehearsal is not an official result.** In v0.2.0 the app runs calibration only as a rehearsal.

## What the screen shows

When the run ends, the Calibration screen shows **"Finished - rehearsal, not judged"** with a NOT JUDGED tag, then a
**Checks** table. Each row has:

| Column | Meaning |
|---|---|
| Check | The check and the sensor it is for, e.g. `Camera position: cam_owl (CAL-C)` (a camera), `Lidar position: roof_lidar (CAL-L)` (the lidar), `Frames during the turn: <id> (CAL-F1)` (enough frames over the turn), `Turntable settles before the turn (CAL-T1)`, `Full turn of the turntable (CAL-T2)` and `Turntable speed (CAL-T3)` |
| Part | One step inside the check (empty on the check's own row), e.g. `Picture error (median)` (C21) and `Position and angle error` (C22) for a camera, `Position error per axis` (C25) and `Angle error per axis` (C26) for the lidar |
| State | **"rehearsal (not judged)"** in a rehearsal, never PASS or FAIL. "not judged" means the step was not computed (see Reason); "reported only" means a sensor with no room rule, listed only |
| Measured | The value the run computed |
| Limit | The limit it would be compared with; "(from the run)" means the run wrote it itself |
| Reason | Why a step was not computed, if it was not |

The limits are ours (the frozen calibration rules, `tools/v020/calibration/frozen_limits_rev8.json`), not NVIDIA's.
One exception: the lidar position limit (C25) is the larger of 1 cm and the lidar's range accuracy from NVIDIA's
file (OS1: `rangeAccuracyM = 0.025`, `Isaac/Sensors/Ouster/OS1/OS1_REV7_128ch10hz1024res.usda:63` in the NVIDIA
asset cache).

## Where the files are

The files are in the run folder, `workspace/calibration/<UTC time>_<rig name>/`. In it:

- `result.json`: everything the table shows, one entry per check.
- `estimates/camera_<id>.json`: one per camera, with the measured camera position.
- `estimates/lidar_<id>.json`: the measured lidar position. Only for the OS1 on the roof mount; other lidars
  get "room calibration not available for this lidar" and no file.
- `sensors/<id>/meta.json`: the design position of each sensor (`extrinsic`), the one the results are compared with.
- `runner.log` and `studio_calibration.jsonl`: the logs.

## Frames and the sign rule

- **base_link** is the car's reference frame: the vehicle's axle midpoint on the ground, **+X forward, +Y left,
  +Z up** (+X forward and +Z up: docs/RECORDING_FORMAT.md; +Y left: docs/ROS2_ADAPTER.md).
- **Sign rule: every error is estimated minus design.** +0.002 m in X means the sensor was found 2 mm further
  forward than designed. A rotation error is the turn that takes the design orientation to the estimated one,
  positive counter-clockwise when you look down the axis from its + end (right-hand rule).

## What each value means

`estimates/camera_<id>.json`, under `result.authored`:

| Value | Unit | Frame | Meaning |
|---|---|---|---|
| `estimate.translation_m` | m | base_link | Measured position of the camera (its optical centre): the per-axis median over the frames of the turn that gave a pose (`frames_used`). A position, not an error. |
| `translation_error_m` | m | base_link axes X, Y, Z | Measured minus design position, per axis. |
| `estimate.rotation_error_base_link_deg` | deg | base_link axes X, Y, Z | Measured minus design orientation, as a small turn about each base_link axis (a rotation vector, median over frames). |
| `C21.median_px` | pixels | image | Median distance between where the targets' corners were seen and where the measured pose puts them. |
| `C22.max_trans_m` | m | base_link | The largest of the three translation errors, without its sign. |
| `C22.max_rot_deg` | deg | base_link | The largest of the three rotation errors, without its sign. |

The camera file has no design pose; it is in `sensors/<id>/meta.json` (`extrinsic`: its position is in base_link; its orientation is the camera optical frame: +Z
forward, +X right, +Y down). If no frame gave a pose, C21 and C22 say "no frame with a pose" and there is no
`estimate`.

`estimates/lidar_<id>.json`:

| Value | Unit | Frame | Meaning |
|---|---|---|---|
| `fitted.translation_m` | m | base_link | Measured position of the lidar's origin. |
| `fitted.quaternion_wxyz` | - (w, x, y, z) | lidar to base_link | Measured orientation of the lidar. |
| `design.translation_m`, `design.quaternion_wxyz` | m, - | base_link | The design position and orientation it is compared with. |
| `translation_error_m` | m | base_link axes X, Y, Z | Fitted minus design position, per axis. |
| `rotation_error_rpy_deg` | deg | the lidar's own design axes | Roll, pitch, yaw (ZYX Euler angles, about X, Y, Z) of the turn from the design to the fitted orientation. On the roof mount the design orientation is straight (quaternion 1, 0, 0, 0), so these are the base_link axes. |
| `C25.value_m` | m | base_link | The largest of the three translation errors, without its sign. |
| `C26.value_deg` | deg | lidar design axes | The largest of roll, pitch and yaw error, without its sign. |

If the lidar's position could not be fitted, `C25` and `C26` have `fit_possible: false` and a reason, and there is no
`fitted` pose or error in the file. Read that as "not computed", not as a large error.

## Details that are not on the Calibration screen

- **Turntable:** it turns at 6 deg/s, and its deck damping is 100000. Both are set by the campus (campus v0.6.6,
  `usd/layers/physics.usda:1819`, the `Turntable_Joint` drive) and cannot be changed in the app.
- **Size and time estimate:** the estimate on the screen ("Estimate: about ... GB written and about ... min.") comes
  from earlier runs: a camera writes about 3.1 MB per 1280x720 picture,
  a lidar the points per scan of its profile (80 % of them returned; 24 bytes per point for a lidar with rings and
  columns, 16 bytes otherwise), for 61 s of recording. The time is an estimate that has not been confirmed for every
  rig.
- **Calibration rules:** the limits are those of calibration rules version 8, fixed for this release
  (`tools/v020/calibration/frozen_limits_rev8.json`).
- **Wrong lens model check (C23):** the run also computes each camera's position with a deliberately wrong lens
  model. That wrong model must fail the picture-error check (C21) or the position check (C22); when it does, C23
  passes and the screen shows no reason for it. When the wrong model passes both checks, C23 fails and the screen
  shows the reason ("wrong model passes C21 and C22").
- **Lidars the calibration room cannot check:** the screen only says that the calibration room cannot check the lidar.
- **Sensor list:** every sensor the Sensors screen offers is supported in this release (docs/SUPPORTED_SENSORS.md).
