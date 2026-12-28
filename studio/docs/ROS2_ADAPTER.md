# ROS 2 adapter

**Status (v0.2.0):**
- **The numbers in this document were measured on recordings made before v0.2.0, with the earlier test vehicle.**
  They were not measured again with the OR68.
- **Offline export** (`mybots-ros2 export`): built and checked in real ROS 2 Jazzy (official container).
- **Live follow mode** (`mybots-ros2 live`): tested without GPU against a simulated writer, and before v0.2.0
  beside the real runtime (§2.3, §2.4, Known limitations).
- **Playback:** the default setup is the QoS file plus the player profile, both written beside each bag
  (Quickstart). It is what the tests judge. One node-clock sample of 15,620 was outside the test's limit (§1.9, point 4).
- **Recording format versions 1 to 4 are read** (§3); the version decides the reading path, and an unknown or missing
  version is refused. One runtime bug shows in recordings made up to v0.1.0 (the first lidar scan's pose, see Known
  limitations); the runtime is fixed since v0.1.1.
- Code and setup: `adapters/ros2/`.

---

## Quickstart

### Export a recording and play it

```sh
# 1. Export (no ROS needed). Writes out.mcap, out.qos_overrides.yaml and out.fastdds_player.xml.
mybots-ros2 export <recording_dir> -o out.mcap --deskew

# 2. Play (ROS 2 Jazzy): the default playback setup, one command with both files. The exporter prints it.
FASTRTPS_DEFAULT_PROFILES_FILE=out.fastdds_player.xml \
    ros2 bag play out.mcap --qos-profile-overrides-path out.qos_overrides.yaml

# 3. Every consumer runs on the bag's clock:
rviz2 -d adapters/ros2/rviz/or68_first_drive.rviz --ros-args -p use_sim_time:=true
ros2 run <your_package> <your_node> --ros-args -p use_sim_time:=true
```

- **Do not add `--clock`** to `ros2 bag play`. The bag has its own `/clock` topic, in scene time.
- **`use_sim_time:=true` on every node.** All stamps are scene time (seconds since the run's timeline start, a few
  seconds to minutes), not wall time. A node on wall time will reject every TF lookup.
- **The default playback setup is both files** (the command above): the lossless QoS file plus the player
  profile with a 50 ms heartbeat. It is what the tests judge, for exact evaluation and for image pipelines.
  What you see without them (measured, §1.9):

  | Play command | Every message arrives? | Arrives on time? |
  |---|---|---|
  | **QoS file + player profile** (the command above) | yes | yes: longest pause of a reliable topic 0.1 s |
  | QoS file only | yes | **no: reliable topics pause up to 3 s, then arrive in a burst.** Image pipelines can drop most frames |
  | Neither (plain `ros2 bag play`) | **no: 1 to 3 messages lost in some plays** | pauses up to 0.3 s |

  - `out.qos_overrides.yaml` makes the player keep every message until the subscriber has it. Plain rosbag2 keeps
    only the last 10 per topic, whatever the bag says.
  - `out.fastdds_player.xml` makes the player re-send a lost message within 50 ms. Fast DDS waits up to 3 s by
    default. Set the variable for the player process only. It works with Fast DDS, the default middleware of
    Jazzy; with another middleware it has no effect.
  - Fixed copies for the example rig: `adapters/ros2/qos_overrides.yaml`, `adapters/ros2/fastdds_player.xml`.
- **A node's clock follows `/clock` best-effort.** `rclpy` subscribes to `/clock` best-effort, whatever the
  publisher offers. A node's sim-time clock is therefore never ahead of the played `/clock`, usually equal to it,
  and sometimes one or two `/clock` messages (33 to 67 ms) behind. At the end of a play it can stop a few messages
  short of the last value. Do not wait for the clock to reach the bag's exact end time.
- **Image pipelines need a consumer that keeps up.** `image_proc`'s `rectify_node` drops frames when it cannot
  process them at the played rate: at 2× speed it dropped 8 to 23 of 90 Hawk frames (1920 × 1200) on the test
  machine (one NVIDIA L40S). If you see drops, play slower: `--rate 0.5`.

### Follow a run live

```sh
# in a ROS 2 Jazzy environment, while the run is recording into <run_dir>:
python3 -m mybots_ros2.cli live <run_dir> --deskew
```

- It only reads `<run_dir>` and cannot break the run, but it costs some run speed: beside the real runtime before
  v0.2.0, with a subscriber on every topic and `image_proc` rectify, the run's median real-time factor dropped
  2.80 % (§2.4). Start it before or during the run; started late, it first publishes everything from the start of
  the run.
- Consumers use `use_sim_time:=true`, as for a bag.
- **Expect a short delay.** Measured beside the real runtime before v0.2.0, from the data
  file's completion to its message (§2.3): reference rig camera median 0.017 to 0.019 s, lidar 0.018 to 0.019 s;
  mixed rig per topic cameras 0.019 / 0.020 s, lidars 0.015 to 0.030 s (p95 up to 0.106 s).
- It needs a run that records sensors. For Preview drive it exits and says so.
- Topics stay on this machine unless you pass `--allow-lan`.
- Tested beside the real runtime before v0.2.0, with the earlier test vehicle (§2.3, §2.4, Known limitations); not
  with the OR68.

### Topics

`<prefix>` is the sensor's `output.topic` in the rig; without one, `/sensing/camera/<id>` or `/sensing/lidar/<id>`.

| Topic | What you get |
|---|---|
| `/clock` | scene time |
| `/tf`, `/tf_static` | the frame tree below |
| `/ground_truth/odom` | the vehicle's exact pose in `map` and its speed. Ground truth, not an estimate |
| `<prefix>/image_raw` (or `/image_raw/compressed`), `<prefix>/camera_info` | camera image and its calibration |
| `<prefix>/lens_model` | the exact lens model and how well `camera_info` matches it (JSON, latched) |
| `<prefix>/points` | lidar points as recorded, with `intensity` and per-point time `t` |
| `<prefix>/points_deskewed` | with `--deskew`: the same points with the vehicle's motion during the scan removed |
| `<prefix>/scan_info` | per scan: flags for unusable scans (`collapsed`), missing scans, and whether TF exists at the stamp |
| `/mybots/recording_info` | what was recorded, with which rig and versions, and every warning (JSON, latched) |

### Frames

```
map ─▶ odom ─▶ base_link ─▶ <lidar id>
                        └─▶ <camera id> ─▶ <camera id>_optical
```

- `map`: +X east, +Y north, +Z up, metres. `odom` is the same as `map`.
- `base_link`: the vehicle, +X forward, +Y left, +Z up.
- Lidar points are in `<lidar id>`. Images and `camera_info` are in `<camera id>_optical` (+Z forward, +X right,
  +Y down).
- Frame names come from the sensor id in the rig, not from the topic.

### Lidar stamps

- A cloud's `header.stamp` is the **start** of the scan. Each point's `t` is its time after that, in nanoseconds.
- **Recordings in format 1** (before 2026-11-26): the first scan has no TF at its stamp (the run records its first
  pose 17 ms later). Its `scan_info` says `tf_unavailable_at_stamp: true`. Skip that scan, or use `scan_info.t_ns`.
- **Recordings in formats 2 to 4** (since 2026-11-26; v0.2.0 writes format 3): TF exists at every scan stamp (a
  pose at the run start and at every render-grid step).
- Drop scans whose `scan_info` says `collapsed: true`.
- Formats 2 to 4: a scan with `incomplete: true` in its `scan_info` misses part of its scan period (`coverage_gap_ns`).
  It is exported as recorded; decide in your consumer whether to use it.

### Camera lenses: what to know before you use `camera_info`

| Camera | `camera_info` | In plain words |
|---|---|---|
| Pinhole cameras, and those with plain radial distortion | exact | use it as usual |
| **Hawk** (fisheye) | `equidistant`, a fit: off by at most 0.05 px | use it as usual |
| **Owl** (235° fisheye) | `equidistant`, a fit: off by at most 0.49 px | **Only the part of the image within 90° of the viewing direction works with OpenCV and ROS tools** (`image_proc`, `cv2.fisheye`). About 22 % of the Owl's pixels are beyond 90°; there, those tools return wrong positions without an error. For that part, use the exact model on `<prefix>/lens_model` |
| Sensing 120° camera (SG8S-AR0820C-5300-G2A-H120YA) | exact for the image, but the image is a fisheye without distortion with empty corners, not the real lens | |

If a camera's fit is worse than 0.5 px, no `camera_info` is published for it; `lens_model` says why.

---

## 1. Offline export: recording → ROS 2 bag

```sh
mybots-ros2 export <recording_dir> -o <out.mcap> [--image-transport raw|compressed] [--deskew] [--deskew-frame sensor|map]
                   [--camera-info-max-error-px 0.5] [--sensors id,id] [--compression zstd|lz4|none] [--report r.json]
```

- **Output:** one MCAP file with profile `ros2`, `ros2msg` schemas and CDR messages. `ros2 bag info` and
  `ros2 bag play` (Jazzy) read it (§1.9).
- **Needs:** no ROS install, no Isaac, no GPU.
- **Reproducible:** no wall time is written anywhere. The same recording and options give the same file byte for
  byte on one machine (tested). Between different numpy builds, de-skewed clouds can differ in the last bit (§1.6).
- **Never silent:** every approximation, anomaly and unverified status is printed by the exporter, written into the
  latched `recording_info` topic, and into an MCAP metadata record of the same name.

### 1.1 Topics

**Sensor topics hang under a prefix.** The prefix is the rig's `output.topic` for that sensor. If the rig sets none,
it is `/sensing/camera/<id>` or `/sensing/lidar/<id>`. `<id>` is the rig's sensor id.

| Topic | Type | Stamp | Content |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | – | scene time: one message per control tick of the run and per stamp or log time used in the bag |
| `/tf_static` (latched) | `tf2_msgs/TFMessage` | bag start | `map → odom` (identity), `base_link → <id>` per sensor, `<id> → <id>_optical` per camera |
| `/tf` | `tf2_msgs/TFMessage` | pose time | `odom → base_link`: **every** recorded base_link pose (§1.3) |
| `/ground_truth/odom` | `nav_msgs/Odometry` | pose time | **ground truth**: the same pose, `frame_id` `map`, `child_frame_id` `base_link`, plus the recorded twist |
| `/mybots/recording_info` (latched) | `std_msgs/String` (JSON) | – | recording, rig, pins, per-sensor status, anomaly summaries, conventions (§1.7) |
| `<prefix>/image_raw` | `sensor_msgs/Image` (`rgb8`) | frame `t_ns` | with `--image-transport raw` (default) |
| `<prefix>/image_raw/compressed` | `sensor_msgs/CompressedImage` | frame `t_ns` | with `--image-transport compressed`: the recorded PNG / JPEG file bytes, unchanged |
| `<prefix>/camera_info` | `sensor_msgs/CameraInfo` | frame `t_ns` | one per image; absent when the model cannot represent the lens well enough (§1.4) |
| `<prefix>/lens_model` (latched) | `std_msgs/String` (JSON) | – | the exact recorded lens model, and the measured error of the CameraInfo |
| `<prefix>/points` | `sensor_msgs/PointCloud2` | scan start | the recorded points, sensor frame (§1.5) |
| `<prefix>/scan_info` | `std_msgs/String` (JSON) | – | one per scan: `t_ns`, scan window, point count, `collapsed`, `thinned`, `skipped_before_t_ns`, pose, `tf_at_stamp`, `tf_unavailable_at_stamp` and its reason |
| `<prefix>/points_deskewed` | `sensor_msgs/PointCloud2` | scan start | with `--deskew`: de-skewed points in the **sensor frame**, float32 (§1.6) |
| `<prefix>/points_deskewed_map` | `sensor_msgs/PointCloud2` | scan start | with `--deskew-frame map`: de-skewed points in `map`, float64 (§1.6) |

Rules:
- **Frame ids always come from the sensor id**, never from the topic: a lidar `roof_lidar` with
  `output.topic` `/sensing/lidar/roof` publishes `/sensing/lidar/roof/points` with `frame_id` `roof_lidar`.
- **Nothing is rewritten.** A sensor id that is not a valid ROS name token, or an `output.topic` that is not a valid
  absolute topic name, is refused with a message that says what to correct in the rig.
- **No duplicate topics.** If two sensors would publish the same topic (two cameras with the same `output.topic`),
  the export stops with a message naming both sensors, and writes no file. A sensor topic can never equal one of
  the fixed topics, because every sensor topic ends in a fixed leaf name (`image_raw`, `points`, …).
- **`/vehicle/odom` is not published.** It is reserved for a future simulated wheel odometry.
  `/ground_truth/odom` is exact: pose covariance 0, no drift, no noise.
- `/mybots/live_status` exists only in live mode (§2).

### 1.2 Time

- **Scene time only.** Scene time is the physics step count × dt, in integer nanoseconds since the timeline start
  (RECORDING_FORMAT.md). Every `header.stamp`, every `/clock` value and every MCAP log time is scene time.
- **Camera:** `header.stamp` = the frame's `t_ns` (the render's scene time).
- **Lidar:** `header.stamp` = **scan start**. This is the instant the recorded per-point offsets count from (the
  Ouster convention: stamp of the first measurement, per-point offsets after it).
  - **Formats 2 to 4** (recordings since 2026-11-26; v0.2.0 writes format 3): the stamp is the recorded `t_ns`, RTX's
    scan start (§3). The scan's pose time `t_ns` and its pose, both in the scan's `scan_info` message, are at the
    header stamp.
  - **Format 1 (recordings before 2026-11-26), the old case:** the stamp is `rtx_scan_end_ns` − scan period. The
    recording's single pose time of the scan, `t_ns`, lies in the middle of the scan window (50 ms after the scan
    start at 10 Hz). It is **not** the header stamp. It is in the scan's `scan_info` message, with the pose.
  - `lookupTransform(map, <id>, header.stamp)` gives the pose at the scan start, interpolated by tf2 between the two
    recorded poses around it (§1.3). To place a raw format-1 scan as the runtime's own checks do, look up TF at
    `scan_info.t_ns`. To place each point at its own time, use the `t` field, or the de-skewed topic.
- **MCAP log time** = the scene time at which the measurement was complete: camera `t_ns`; lidar scan end. So in a
  bag, a scan appears after the poses of its window.
- **`/clock` and playback:** the bag carries its own `/clock`. Play it without `--clock`, with consumers on
  `use_sim_time:=true`.

### 1.3 Frames (REP-103, REP-105)

```
map ──static, identity──▶ odom ──dynamic (ground truth)──▶ base_link ──static──▶ <lidar id>
                                                                     └─static──▶ <camera id> ──static──▶ <camera id>_optical
```

| Frame | Definition |
|---|---|
| `map` | the campus world = Lanelet2 local coordinates: +X east, +Y north, +Z up, metres; origin at the garage door threshold. This is already REP-103's ENU, so **no axis conversion is applied**: recorded map coordinates are exported unchanged |
| `odom` | identical to `map` (static identity). The exported motion is ground truth: it has no drift, so the REP-105 `map → odom` correction is zero. The frame exists so that REP-105 consumers find the usual chain |
| `base_link` | the vehicle's axle midpoint on the ground: +X forward, +Y left, +Z up |
| `<id>` (lidar) | the recorded sensor frame: +X forward (boresight), +Y left, +Z up. Points are in this frame |
| `<id>` (camera) | camera body: +X forward (viewing direction), +Y left, +Z up |
| `<id>_optical` | camera optical frame: +Z forward, +X right, +Y down. Images and CameraInfo use this frame |

- Mount poses come from the recording's `extrinsic` (base_link → data frame), which the runtime takes from the vehicle
  release. For a camera the recorded extrinsic is the optical frame; the body frame is derived from it with the fixed
  rotation `mybots_runtime.frames.Q_MOUNT_TO_ROS_OPTICAL`.
- **Dynamic poses: every pose of the recording's pose track is on `/tf`, exactly once.** In formats 2 to 4 the
  pose track is `poses.jsonl`: a pose at the run start and at every render-grid step (§3). In format 1 (the old
  case) it is each frame's `pose_map` and each lidar scan's `scene_poses`. Poses are exported as recorded (7
  decimals), never smoothed, and none is invented.
  - **Format 1 holds poses at the control rate (30 Hz), not at the physics rate (120 Hz).** `scene_poses` has
    one pose per control tick. With a lidar in the rig, `/tf` therefore has a sample every 33.3 ms; with cameras
    only, one per camera frame.
  - **In format 1 a scan's start stamp falls between two ticks** (in the test recordings exactly half-way, never on
    a tick). tf2 interpolates between the two recorded poses. Checked: that interpolation, from the exported `/tf`,
    equals the same interpolation of the recorded poses (difference 0).
  - **A scan whose start lies outside the recorded poses has no TF at its stamp, and says so.** No pose is ever
    repeated or extrapolated. Its `scan_info` carries `"tf_unavailable_at_stamp": true` and a
    `tf_unavailable_reason` with the times; `recording_info` counts such scans per lidar
    (`scans_without_tf_at_stamp`); the exporter prints a note. tf2 answers with an extrapolation error there.
    - **Formats 2 to 4 (recordings since 2026-11-26; v0.2.0 writes format 3) record a pose at the run start**, so
      the first scan has TF at its stamp like every other. The adapter's tests check this on the format-2 and
      format-3 test recordings: no scan starts outside the recorded pose span, and `scans_without_tf_at_stamp` is 0.
    - **Format 1 (recordings before 2026-11-26), the old case:** the first scan of every recording has no TF at its
      stamp. Its window starts 16.7 ms before the first recorded pose (window start 2.000 s, first pose 2.0167 s in
      both format-1 lidar test recordings).
    - The TF criteria apply to scans whose start lies within the recorded pose span.
- **Odometry twist:** `linear.x` = recorded longitudinal speed, `angular.z` = recorded yaw rate (from
  `events.jsonl` at the same tick). The other four components are not recorded and are 0. Where a pose has no
  recorded twist, twist covariance[0] is −1. Pose covariance is 0.
- Checked: a point taken through the exported chain lands within 0.9 µm of the result of the runtime's pipeline (bound 1 mm),
  with the test's own math and with real `tf2_ros` in the container.

### 1.4 Cameras and CameraInfo

`CameraInfo` uses the recording's own `intrinsics.camera_info` (K, D, R = identity, P = [K | 0], in pixels of the
recorded image; binning and ROI are 0 = full image).

**Rule: never approximate silently.** At export, for every camera, the CameraInfo model is compared with the exact
recorded model (`mybots_runtime.sensors.projection.project`) on rays that cover the whole image (1500 polar × 720
azimuth steps). The measured error goes into the `lens_model` side topic and into `recording_info`, with the limit
it was compared with. If the maximum exceeds `--camera-info-max-error-px` (default 0.5 px), **no CameraInfo is
published** for that camera; the image and the exact model still are.

| Recorded model | CameraInfo | Exact? | Measured (max / rms over the image) |
|---|---|---|---|
| pinhole (generic: old recordings only, removed 2026-12-17; and the 16 exact-pinhole profiles) | `plumb_bob`, D = 0 | yes | below 1e-9 px (rsd455) |
| `opencvPinhole` with k1, k2 (Visionary-T Mini, safeVisionary2) | `plumb_bob` [k1 k2 p1 p2 k3] | yes | below 1e-9 px (safeVisionary2) |
| `opencvPinhole` with k4..k6 | `rational_polynomial` | yes | no such recording exists; not measured |
| `fisheyePolynomial`: Hawk, 1920×1200 | `equidistant` (4 coefficients fitted to the f-theta polynomial) | **no** | **0.047 px / 0.012 px**, image reaches about 73° from the axis |
| `fisheyePolynomial`: Owl, 1920×1200 | `equidistant`, fitted | **no** | **0.491 px / 0.101 px**, image reaches 117.5° from the axis; see below |

**The Owl CameraInfo is published, with two warnings.** They are printed by the
exporter and written into `lens_model` (`camera_info.beyond_90_deg`, `max_error_limit_px`, `margin_to_limit_px`)
and `recording_info`:
1. **About 22 % of the Owl's pixels (measured 21.5 %) look at or beyond 90° from the optical axis.** OpenCV's fisheye
   functions divide by z, so they cannot project a ray at or beyond 90°, and ROS nodes built on them
   (`image_proc`, `image_geometry`) inherit this. **OpenCV-based consumers fail on that part of the image.** The
   coefficients themselves describe the lens there: r(θ) evaluated directly is within 0.491 px over the whole image.
2. **The fit error is 0.491 px against a limit of 0.5 px**: 0.009 px of margin. A recording at another resolution,
   or a slightly different fit, could cross the limit; then no CameraInfo is published.

**Two numbers exist for the Owl's fit error. They measure different things:**

| Number | Where | What it measures |
|---|---|---|
| **0.491 px** max, 0.101 px rms | this adapter (bag, docs) | the recorded coefficients against the exact lens model, on a dense grid of rays (1500 × 720) that land in the image, **up to the image corner at 117.5°**. The maximum is at the corner. The rms is over all those rays |
| **0.462 px** max, 0.118 px rms | the recording, `meta.json` `camera_info.fit_max_px` | the residual of the runtime's least-squares fit **at its own 400 sample angles** along one radius. The last sample is at 117.38° (0.999 × 117.5°), so the corner is not included. The rms is over those 400 equally spaced angles |

Both describe the same curve. The error stays below 0.23 px up to 116° and then rises steeply: 0.37 px at
117.0°, 0.46 px at 117.38°, 0.49 px at 117.5°. Only the four image corners are beyond 116° (the image's horizontal
edge is at about 100°, the vertical edge at 69°). `RECORDING_FORMAT.md` gives the Owl figure as 0.462 px (the
fit's own samples) and about 0.49 px (whole image).

**What else CameraInfo cannot represent exactly:**
1. **f-theta lenses (Hawk, Owl).** ROS has no f-theta polynomial model. The exact model (polynomial, centre, nominal
   size, max FOV) is on `<prefix>/lens_model` as `exact_model`, with the name of the function that projects with it.
2. **Hawk and Owl `physicalDistortionModel`.** The profiles author a second distortion model. RTX does not visibly
   apply it, so it is not part of the projection. It is carried verbatim in the side topic
   (`exact_model.physical_distortion`), not in CameraInfo.
3. **Thin-prism terms (`opencvPinhole` s1..s4).** ROS has no field for them. No current profile has them non-zero.
   If one does, the measured error decides whether CameraInfo is published.
4. **The Sensing 120° camera** (SG8S-AR0820C-5300-G2A-H120YA, the only supported Sensing fisheye) is rendered by
   Isaac 6.1 as an OpenCV fisheye without distortion (k1 to k4 = 0), with empty picture corners.
   Its CameraInfo is exact for the image as
   rendered, but the image is not the real lens. The recording's lens status is carried in `lens_status` and
   `recording_info`.
5. **Other fisheye models** (`fisheyeEquidistant`, `fisheyeOrthographic`, Kannala-Brandt, RadTanThinPrism) would get
   the runtime's `equidistant` fit and the same measured-error rule. No recording with such a lens exists, so this
   path is untested.

**Checked with real `image_proc`** (`rectify_node` in the container): the pinhole image passes through unchanged;
in the rectified Hawk and Owl images the AprilTags are found where the CameraInfo's P puts the surveyed corners
(median 1.27 px and 1.45 px).

### 1.5 Lidar

| Field | Type | Meaning |
|---|---|---|
| `x`, `y`, `z` | float32 | metres, sensor frame `<id>`; the recorded values, bit for bit |
| `intensity` | float32 | the recorded intensity, unchanged (RTX units, not calibrated) |
| `t` | uint32 | nanoseconds after `header.stamp` (scan start): the recorded `t_offset_ns` (Ouster convention; Velodyne drivers use float32 seconds named `time`). The recorded column is float32 holding whole nanoseconds; a value that would not convert exactly is refused |

- `height` 1, `width` = point count, little-endian, `point_step` 20 (16 without `t`).
- **Format 2 adds `channel` (int32):** RTX's channel id per point, as recorded (−1 = none). `point_step` is then 24.
- **No `ring` field in any format.** The channel is a laser line only for rotary profiles. Recordings made before
  v0.1.1 do not say which profiles those are; since v0.1.1 the runtime records each lidar's scan type, taken from its
  profile's own config (`lidar_scan_types` in `manifest.json`), but the adapter does not read it yet. Nothing is
  derived or guessed. Planned: the adapter will publish `ring` = `channel` for rotary
  profiles from the recorded scan type (§1.8). Not built yet.
- **Recordings before 2026-11-24** have no time column: the cloud has no `t` field, and `--deskew` is refused for
  that sensor with the reason.
- **Per-point time and de-skew.** In formats 3 and 4 (v0.2.0 writes format 3) each beam is cast from the sensor pose
  at its own firing time (motion BVH), so each point was measured from the pose at `stamp + t`: the raw cloud is
  skewed like a real spinning lidar's, and the `t` field plus `/tf` is what standard ROS de-skew nodes expect (§3). In
  the older formats the per-point time is the firing time, not the scene time: the simulator renders a scan from a few
  scene states in its window, so a point's geometry belongs to one of them, not to `stamp + t` exactly. In format 2
  that is the last render-grid step at or before `stamp + t`, so a standard de-skew by `t` with interpolated poses is
  up to one grid step × speed off; in format 1 it is a control tick (RECORDING_FORMAT.md "Lidar motion"), up to half a
  tick (16.7 ms × speed) off. The de-skewed topics use the recording's own rule.
- **Anomalies stay visible:**
  - a **skipped** scan has no message (nothing is invented). Its stamp is in `recording_info`
    (`sensors.<id>.anomalies.skipped_t_ns`), in the `scan_info` of the scan after the gap (`skipped_before_t_ns`), and
    on the exporter's report;
  - a **collapsed** or **thinned** scan is exported unchanged and flagged in its `scan_info`. Consumers should drop
    scans with `collapsed: true` (their points are not usable geometry; in the test recording such a scan also has
    all time offsets and intensities at 0).

### 1.6 De-skewed clouds (`--deskew`)

Both forms come from the recording's own de-skew rule. In format 1 (the old case) that is the runtime's function
`mybots_runtime.sensors.deskew.deskew_to_map`, which places each point with the base_link pose of the control tick
that rendered it; formats 2 to 4 have their own rule (§3).

| | Default: `--deskew` | `--deskew-frame map` |
|---|---|---|
| Topic | `<prefix>/points_deskewed` | `<prefix>/points_deskewed_map` |
| `frame_id` | the sensor frame `<id>` | `map` |
| x, y, z | float32 | float64: the function's output, unchanged |
| `header.stamp` | scan start | scan start |
| **Reference time** | **the scan start.** Every point is where the sensor would have seen it had the whole scan been captured at `header.stamp` | none: the points are already in the map |
| How it is made | the function's map points, taken into the sensor frame with the base_link pose **at the scan start** (interpolated between the two recorded poses around it by tf2's rule) | – |
| Checked | against the function's output transformed back: largest difference 0.0076 mm (float32 rounding at 200 m); taken back to `map` through the exported TF: 0.0093 mm | bit-exact against the function, 5,556,627 points |

- `intensity` and `t` are the raw values in both forms. The raw topic is identical with and without the option.
- A TF lookup at `header.stamp` takes the sensor-frame cloud to the de-skewed map points, because the pose used is
  the pose tf2 returns there.
- **First scan of a format-1 recording (the old case, §1.3):** no pose is recorded before its start, so the first
  recorded pose is used (16.7 ms later; the recording's de-skew rule does the same for that part of the window). Its
  `scan_info` says `tf_unavailable_at_stamp: true`: a TF lookup at its stamp fails, so that cloud cannot be taken to
  `map` by TF. Formats 2 to 4 record a pose at the run start, so their first scan has TF at its stamp like every
  other.
- Refused, with the reason, for a sensor without per-point times or `scene_poses`; in format 1 also for a scan period
  other than 100 ms (the runtime's rule is validated at 10 Hz only), in format 2 for a stream whose `meta.json` has no
  `timing.grid_hz`. Formats 2 to 4 de-skew any scan rate (§3).
- Marked three ways: the topic name, the frame, and `recording_info` (`sensors.<id>.deskewed`: topic, frame, data
  type, reference time).
- **Float reproducibility.** On one machine and one numpy build the output is bit-exact. Between numpy / BLAS
  builds the de-skewed coordinates can differ in the last bit, because `deskew_to_map` uses a matrix product.
  Measured between numpy 2.5.5 (the venv) and numpy 1.26.4 (the Jazzy container): at most 6e-14 m. The accepted
  tolerance across builds is 1e-9 m, for de-skewed coordinates only. This is not an error of the de-skew. Raw points,
  images, poses and stamps are bit-exact everywhere.

### 1.7 `recording_info`

One latched JSON message (also an MCAP metadata record). Contents:
- **recording:** schema, name, creation time, route, the app's commit, Isaac version, pins (tag and commit), step and
  session mode, physics and control rates, camera encoding, lens models, names of the vehicle estimates in use, the
  GPU-environment warning flag, the events hash;
- **rig:** name, SHA-256, validation issues (warnings), mount category overrides, and the rig file itself;
- **rtx_anomalies:** as in the manifest; per lidar the full anomaly summary (skipped stamps, collapsed and thinned
  indices, bad gaps);
- **per sensor:** type, profile, mount, rate, frame count, topic prefix and where it came from, topics, frame id,
  lens status, the CameraInfo result (published, exact, error, limit, the part beyond 90°), de-skew status;
- **profile verification status** per sensor: `verified`, `not verified` (with the table's reasons) or
  `not covered` (a profile missing from the table; an old recording with the generic pinhole, removed product-wide
  2026-12-17, exports as `not verified` with the removal reason). **It is looked up at export**, because recordings do not store it. The
  JSON says so (`looked_up`) and names the table: file, schema, creation date and SHA-256
  (`verification_table`). The git commit is not stamped, so that the export gives the same output wherever it runs;
- **odometry:** that `/ground_truth/odom` is ground truth, its frames, and that `/vehicle/odom` is reserved;
- **conventions:** time, frames, and the export options;
- **skipped_streams** (format 4 only, since 2026-12-22): one entry per stream that is not exported, with its id, its
  type and the note; the same notes are in `warnings`. See §3.1.

No local file path is written into the bag (checked).

### 1.8 Design for change: one reader

`adapters/ros2/mybots_ros2/reader.py` is the only module that opens recording files or knows an index key.
- `load()` reads a finished recording. `Follower` reads one that is being written (§2).
- Both give the rest the same typed objects: `Recording`, `SensorStream`, `CameraFrame`, `LidarScan` (`t_ns`,
  `scan_start_ns`, `scan_end_ns`, `pose`, `read_points()`, `read_rgb()`, `read_bytes()`), `CameraModel`, and
  `PoseTrack` (a recorded pose by exact time, or interpolated between two recorded poses).
- It refuses a run or stream schema it does not know, and two different poses for one time.

`plan.py` turns those objects into topics and messages. The export and the live publisher both use it.

**State in v0.2.0:**
- **Scan type per profile → `ring`: not built yet.** Since v0.1.1 the runtime records each lidar's scan type from its
  profile's own config (not a hand-kept list): `lidar_scan_types` in `manifest.json`. The reader does not read it
  yet, so `LidarPoints.ring` stays empty and only `channel` is published. `plan.py` publishes a `ring` field as soon
  as the reader gives one.
- **Scan 0's pose** (Known limitations): **fixed in the v0.1.1 runtime.** The adapter uses `poses.jsonl` as before;
  in recordings made up to v0.1.0 it flags such a scan (`scan_info.pose_map_approximate`, `pose_map_gap_m`).
- **Two thinning flags: done.** Since 2026-11-28 the runtime records a second flag
  beside the old one:

  | Flag | Rule in the runtime | Where it is recorded | In the adapter |
  |---|---|---|---|
  | `thinned` (older) | point count < 90 % of the largest count among the scan and its ±3 neighbours (`THIN_WINDOW` = 3) | the stream's anomaly summary, `thinned_indices` | `scan_info.thinned` |
  | `severely_thinned` (new) | point count < 70 % of the median of its ±5 neighbours, **or** a 1° elevation band with < 10 % of its neighbours' median | `sensors/<id>/scan_flags.json` (written when the stream closes), and the anomaly summary | `scan_info.severely_thinned` (§3) |

  The reader maps **both**: `scan_info.thinned` stays the old flag, and a separate `scan_info.severely_thinned`
  carries the new one, from `scan_flags.json` or else from the anomaly summary (`null` when neither has it). Live,
  `thinned` is provisional and `severely_thinned` is `null` (the new rule needs the 5 scans after it, and the file is
  written when the stream closes). The versioning rule that goes with it:
  **an added file does not need a version bump; a change of meaning does.** So the reader takes `scan_flags.json`
  when it is present and never requires it.
- **Format 3 (2026-11-30):** recording format 3 (motion BVH, de-skew by each point's own time) is read (§3).

### 1.9 Playback in real ROS 2 Jazzy

Checked in the official container `ros:jazzy-perception`, with `--network none`:

| Check | Result |
|---|---|
| `ros2 bag info` on all 12 fixture bags | reads them: topics, types, counts, start and duration equal the export |
| `ros2 bag play` with an `rclpy` subscriber on `use_sim_time` | every sensor message arrives with the recorded stamp and content (hashes against the recording files) |
| Latched topics | arrive at a transient-local subscriber: rosbag2 reads the bag's QoS metadata |
| `tf2_ros` lookups | within 0.9 µm of the runtime's pipeline; the one failure is the first scan's stamp in a format-1 recording (§1.3) |
| `image_proc` rectify | §1.4 |

**The play command: the default playback setup** (also printed by the exporter; both files are written beside
every bag):

```sh
FASTRTPS_DEFAULT_PROFILES_FILE=out.fastdds_player.xml \
    ros2 bag play out.mcap --qos-profile-overrides-path out.qos_overrides.yaml
```

What a user of `ros2 bag play` must know. None of it is specific to these bags; it was measured in the Jazzy
container (Fast DDS, one machine):

1. **Plain `ros2 bag play` can lose a message.** rosbag2 gives its publishers a keep-last-10 history whatever the
   bag's metadata says. When the first transmission of a message is lost and 10 newer ones follow before the
   subscriber asks again, the message is gone. Measured: 1 to 3 `/tf`, odometry or `/clock` messages lost in some
   plays (2 of 12 plays in the last run, 6 of 7,678 messages), none in others.
2. **With the QoS file alone, every message arrives, but late.** The file sets data topics to reliable keep-all and
   keeps latched topics transient-local, so a lost message can always be re-sent. Fast DDS re-sends on its writer
   heartbeat, 3 s by default. Until then a reliable subscriber receives nothing on that topic, then everything in a
   burst. Measured: a pause of 1 to 3 s on `/clock` in 8 to 11 of 12 plays, usually within the first 12 messages.
   Consequences seen: `rectify_node` (best-effort subscriptions, queue of 5) published as few as 9 of 90 frames in
   some plays (9, 10, 14, 52, 58, 88) because the CameraInfo arrived in a burst; a tf2 listener gets `/tf` up to 3 s
   late.
3. **With the QoS file and the player profile, every message arrives on time.** `fastdds_player.xml` sets the
   player's heartbeat to 50 ms. Measured over 52 plays: every message received, the longest `/clock` pause 0.1 s.
   `rectify_node` published 90 of 90 frames in each of the 21 plays that ran it at normal speed.
4. **A node's sim-time clock** reads `/clock` best-effort (`rclpy`). Against the time each `/clock` message was
   published, the node clock was never ahead (0 of 18,744 samples in 24 plays); it was equal in 95 to 96 % of
   samples, one message behind in 3 to 5 %, and two behind in 0.1 % (three behind once, in an earlier run). At the
   end of a play it can stop short of the last value (in the last run: 0 or 1 message).
5. **`rectify_node` must keep up.** At 2× speed it dropped frames in every play (67 to 82 of 90 with both files).
   At normal speed with both files it dropped none. At half speed with the QoS file alone it dropped none either.

**Troubleshooting notes**
- **Frames missing in an image pipeline, or TF arriving seconds late:** check that the player got *both* files.
  With the QoS file alone, reliable topics can pause up to 3 s and arrive in a burst (point 2).
- **Frames still missing with both files:** the consumer does not keep up. Play slower (`--rate 0.5`).
- **A middleware other than Fast DDS:** the player profile has no effect there. Untested.
- **Do not switch the player to sensor-data QoS** (best-effort images and clouds, as real drivers publish). It was
  tried as a per-topic profile and was worse on one machine: about half of the 1920 × 1200 images were lost at a
  best-effort subscriber (34 to 51 of 90 arrived), and `rectify_node` published 49 to 79 of 90. The exporter does
  not write such a profile.

### 1.10 Size and speed on the test machine (one NVIDIA L40S)

| Recording | Options | Bag | Export time |
|---|---|---|---|
| drive: 124 frames 960×540 + 121 scans | raw images, `--deskew` | 221 MB | about 4 s |
| the same | compressed images | 176 MB | about 1 s |
| Hawk: 90 frames 1920×1200 | raw images | 161 MB | about 6 s |

Raw images are stored as `rgb8` inside zstd chunks; `--image-transport compressed` keeps the recorded PNG bytes.
The exporter builds one message at a time.

---

## 2. Live follow mode: publishing a run while it is recorded

```sh
mybots-ros2 live <run_dir> [--image-transport raw|compressed] [--deskew] [--deskew-frame sensor|map] [--sensors id,id]
                 [--stall-timeout S] [--wait-start 30] [--max-idle S] [--qos-depth 10 | --qos-keep-all]
                 [--wait-subscribers S] [--publish-log file] [--allow-lan]
```

**What it is.** A separate process that reads the run directory while the runtime writes it, and publishes each
frame on ROS 2 as soon as it is complete on disk. The runtime is not changed. It uses standard ROS 2 Jazzy `rclpy`.

**What has been tested.** Everything below was tested without GPU unless it says "beside the real runtime": a
**simulated writer** replays an existing recording into a fresh directory with the runtime's own, unmodified writer
classes (`recording.StreamWriter`, `runlog.RunLog`), at the original wall pacing, faster, slower and unpaced.
**The run with the real runtime** was done before v0.2.0: delay in §2.3, run-speed
cost in §2.4, findings in Known limitations. Not repeated with the OR68.

### 2.1 The same messages as the export

The live publisher builds its messages with the same `plan.py` as the export. Tested in the container: every live
message equals the message of an offline export of the same recording, per topic, same count, same order
(1,844 messages for the drive recording). Three differences exist, by design:

| Difference | Why |
|---|---|
| Static transforms have stamp 0 | latched topics are published at the start, before any scene time is known |
| `recording_info` is published twice | first marked `"provisional": true` (the run is not finished: no anomaly summary, counts not final); the final one, equal to the export's, when the run closes |
| `scan_info.thinned` is provisional, and marked so | the recording's "thinned" rule compares a scan with its 3 neighbours on each side (`THIN_WINDOW` = 3 in the runtime), so it is final only 3 scans later. Live, the flag uses the scans so far, and every live `scan_info` carries `"thinned_provisional": true`. **The offline export is authoritative**; its `scan_info` has no such key. On the mixed fixture one live flag of 220 differs from the final one |

Live mode has one extra topic: `/mybots/live_status` (latched JSON, about once a second): state, published counts,
the `/clock` value, which sources it is waiting for, stalled sources, late messages.

### 2.2 Order and `/clock` (per topic, like a sensor driver)

- **Each topic in strict stamp order; each message as soon as its data is complete.** A camera frame is complete
  when its file and index line are written; a lidar scan when its last chunk is written. No sensor waits for
  another, as with real ROS sensor drivers: consumers align topics by header stamp and tf (`message_filters`), not
  by arrival order.
- **`/clock` is scene time from the pose track** (`poses.jsonl`, one line per render-grid step), strictly
  increasing, with the same values as the offline bag's `/clock`. Consumers use `use_sim_time:=true`.
- **No message is published ahead of `/clock`**, and only after `/tf` holds `map → base_link` at its stamp: the only
  wait is on the pose track (one line per step). `/ground_truth/odom` also waits for the events line at its time (its
  twist), on its own topic.
- **Latched topics** (`/tf_static`, `lens_model`, provisional `recording_info`) are published first, at the start.
- **The offline bag keeps one global order** (by log time; at each time `/clock`, `/tf`, odometry, data). Per topic
  the live and offline messages are identical; across topics the live interleaving differs.
- **Why it changed:** with one global order, every topic waited for the slowest stream. Measured beside the real
  runtime before v0.2.0:
  on the mixed rig at its real-time factor of 0.015, a 10 Hz lidar's period is 6.6 s of wall time: cameras were
  published 2.3 to 2.7 s (median) after their data was written, of which 0.04 s was the publisher's own work.
- Format 1 (no pose track; no runtime writes it any more) keeps the global merge described in §2.6.

### 2.3 Delay

Since v0.1.1 the runtime flushes each index, pose and event line (a measurement beside the real runtime v0.1.0
showed that its 8 KiB file buffer delayed publication by 2.3 s median). Delay is measured from the data file's completion (its modification
time) to the publication of its message. Measured beside the real runtime before v0.2.0; both passed the
test's limits (median at most 0.5 s for a camera, 1.5 s for a lidar):

- reference rig: camera median 0.017 to 0.019 s, lidar 0.018 to 0.019 s;
- mixed rig, per topic: cameras 0.019 / 0.020 s, lidars 0.015 to 0.030 s (p95 up to 0.106 s).

### 2.4 Effect on the run

| Property | Why | Tested |
|---|---|---|
| It writes nothing in the run directory | it opens files read-only; no lock, no temp file | it ran as another user without write permission on the directory; the directory after a followed replay equals the original recording file by file |
| It never blocks the writer | separate process; no shared lock, queue or pipe | with a simulated writer: writer lateness with and without publisher and subscriber, 3 runs each: median 0.18 ms vs 0.19 ms; 99th percentile 77.8 ms vs 77.5 ms; duration equal within 0.0001 % |
| **It costs some run speed** | it runs on the same computer as the run | beside the real runtime before v0.2.0 (reference rig), three runs without the publisher (A) and three with it, a subscriber on every topic and `image_proc` rectify on the camera (B), alternating; run speed as real-time factor (RTF): median RTF A 0.1359, B 0.1321: drop 2.80 %, within the 5 % cap: pass; 2 % goal not met |
| A crash has no effect | nothing connects it to the runtime | killed with SIGKILL at half of the replay: writer timing unchanged, directory equal; a publisher started afterwards published everything |
| A slow subscriber cannot block the run | at worst it slows or (keep-last) overruns the publisher; the processor time it takes counts in the cost above | by construction |

### 2.5 Half-written data is never published

A frame is published only when both are true:
1. its index line is complete (ends with a newline and parses), and
2. its data file is complete, checked from the file itself: a `.npy` has exactly the size its header states and the
   row count of the index line; a `.png` ends with its `IEND` chunk; a `.jpg` starts and ends with its markers.

A frame that is not ready holds back the later frames of its stream, so each topic stays in order. A `manifest.json`
or `meta.json` that is cut (being rewritten) is read again at the next poll. Tested: index lines without their
newline; data files missing, empty or cut at about 200 positions each; JSON files cut at every byte; and a writer
that writes every file in 1 KiB pieces while the follower polls as fast as it can.

### 2.6 Special situations

| Situation | Behaviour |
|---|---|
| **Recording is off** (the manifest says the run produces no sensor data, e.g. Preview drive) | exit code 3: "live ROS topics are unavailable: the run … records no sensor data". No ROS node is created, nothing is published |
| **No run** (the path does not exist, or no manifest appears within `--wait-start`) | exit code 4, with the reason. Nothing is published |
| **The publisher starts late** | it publishes the whole backlog from the start, in order, as fast as it can, then follows. Tested at half of the run and after the run closed |
| **The publisher crashes** | no effect on the run (§2.4). Start it again: it begins from the start of the run |
| **The run closes** | the final `recording_info` is published; the publisher waits for reliable subscribers, stays up `--linger` seconds, exits with 0 |
| **The run crashes** (never closes) | the publisher waits. `--max-idle S` makes it stop after S seconds without new data |
| **One sensor stops delivering** | formats 2 and 3: the other topics go on; that sensor's messages are published when its data comes, in order. Format 1 (global merge): nothing newer than that sensor's last time is published until it continues; with `--stall-timeout S` the other topics go on after S wall seconds and what the stalled sensor delivers later is published **late** and counted in `/mybots/live_status` |
| **The pose track stops** (the run stalls) | nothing newer than the last pose is published; `/mybots/live_status` says `waiting_for: ["poses"]` |

### 2.7 QoS and network

- Data topics: reliable, volatile, keep-last `--qos-depth` (10). With `--qos-keep-all` a slow reliable subscriber
  slows the publisher instead of losing messages (used in the tests).
- Latched topics: reliable, transient-local, keep-last 1.
- **Fast DDS writer profile:** the publisher applies to its own process the profile `ros2 bag play` uses
  (`fastdds_player.xml`: 50 ms heartbeat instead of Fast DDS's 3 s), so a lost fragment of a large raw image is
  re-sent to reliable subscribers within 50 ms. A profile file you set yourself (`FASTRTPS_DEFAULT_PROFILES_FILE`) is
  used instead; with another middleware nothing is applied. It does **not** help best-effort subscribers such as
  Jazzy's `image_proc` (measured beside the real runtime before v0.2.0: rectify
  losses about the same with 3 s and 50 ms; see "Known limitations").
- **Nothing leaves the machine by default:** the publisher sets `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
  `--allow-lan` is an explicit option. All tests ran in a container with `--network none`.

### 2.8 Why a separate process (the design choice)

| | A. Isaac ROS 2 bridge (OmniGraph nodes) | B. rclpy inside the runtime process | C. The adapter's publisher in a separate process (**built**) |
|---|---|---|---|
| Stamps | Isaac's simulation time at publish; the runtime's lidar corrections are not applied | the runtime's | the runtime's |
| Same content as the recording and the bag | no | yes | yes: the same reader objects and message plan |
| Extra GPU work | each helper adds a render product and writer; RTX anomaly rates rise with GPU load | none | none |
| Effect on the simulation loop | OmniGraph and DDS inside the Kit loop | serialisation and DDS share the GIL with the step loop | none inside the loop (the run-speed cost measured beside the real runtime: §2.4) |
| Stability risk | more Replicator / OmniGraph in a process with known hangs | rclpy and DDS threads inside Kit | a publisher crash cannot touch the run |

### 2.9 Not built

- **Runs that do not record** (Preview drive): follow mode has nothing to read. A later "tap" mode would hand each
  sample to a bounded, non-blocking queue in shared memory; the session never waits, and a full queue drops the
  oldest sample and counts it.
- **Commands in** (`/vehicle/cmd`, `/vehicle/emergency_stop`): a separate step through the existing
  command arbitration, applied at tick boundaries and logged in `events.jsonl`.

---

## 3. Recording format versions

Source: `docs/RECORDING_FORMAT.md` ("Format versions"), and real recordings made before v0.2.0, used read-only as
test fixtures.

| Format | Manifest / stream schema | How the adapter recognises it |
|---|---|---|
| 1 | `mybots.run/2` / `mybots.recording/1`, no `format_version` | the schema names, and no `sensor_timing` in the manifest |
| 2 | `mybots.run/3` / `mybots.recording/2`, `format_version` 2 | schema names and the version field, in the manifest and in every stream |
| 3 | `mybots.run/4` / `mybots.recording/3`, `format_version` 3 | the same, and every lidar's `timing.deskew_mapping` must start with `point_time` |
| 4 | `mybots.run/5` / `mybots.recording/4`, `format_version` 4 | the same as 3; camera and lidar streams are read and exported as format 3, every other stream is skipped with a note (§3.1) |

One table in
`reader.py` (`FORMATS`) holds every version-dependent choice; no other code compares a version number.

**What format 3 changes** (from the real recordings of v0.1.0):

| In the recording | In ROS |
|---|---|
| Motion BVH: each lidar beam is cast from the sensor pose at its own firing time | the raw cloud is skewed like a real spinning lidar's: the `t` field plus `/tf` is what standard ROS de-skew nodes expect |
| De-skew by point time | `--deskew` places each point with the pose at `stamp + t`, interpolated between the two recorded poses (`poses.jsonl`), with the point time rounded to 10 µs as the runtime does. Agrees with the runtime's `deskew_to_map(format_version=3)` to 6e-14 m on every scan of the two real runs |
| `scan_flags.json` (written when the stream closes) | `scan_info.severely_thinned` (bool) and `scan_info.insufficient_data`; `null` when the file is absent, and `null` in live mode until the run closes |
| `rtx_anomalies[<lidar>].far_field_report`, `render_settings`, each lidar's `rtx_prim` | carried verbatim in `/mybots/recording_info`; informational |
| `step_times.jsonl` | not published (wall clock) |

A format-3 lidar stream that does not say `point_time`, or a format-2 one that does, is refused.

**`scan_info.insufficient_data`.** `scan_flags.json` may hold
`insufficient_data`: `{<check name>: [scan indices]}`, written by the runtime's check tools after the run (for
example `m4_ground`: a scan with too few points for that check's fit, with complete frame coverage). The adapter
copies it and never derives it from the points: a scan's `insufficient_data` is the sorted list of the check names
whose index list contains the scan (`[]` when none does). It is `null` when the file or the key is absent. It is
information for consumers; the adapter judges nothing with it. The same data appears per stream in
`/mybots/recording_info` → `sensors.<id>.anomalies`.

**Refused, with the version found and the versions supported, before any file is written:** an unknown version or
schema; a missing version (`mybots.run/3` without the field); `mybots.run/2` with `sensor_timing` (the unversioned
any-rate recordings of 2026-11-26); a stream whose version differs from the manifest's.

**What format 2 changes in the output** (only what the real recordings contain):

| In the recording | In ROS |
|---|---|
| Lidar `t_ns` = RTX scan start | `header.stamp` = `t_ns`; log time = `rtx_scan_end_ns`. No more "end minus period" |
| Point columns `x y z intensity t_offset_ns channel` | fields `x y z intensity t channel`; `channel` int32 as recorded; no `ring` |
| `poses.jsonl`: the run start (`t0`) and every render-grid step | each line is one `/tf` and one `/ground_truth/odom` message. Index-line poses are not used for TF (they stay in `scan_info.pose_map`) |
| `incomplete`, `coverage_gap_ns` per scan | in `scan_info`; the count per lidar in the export notes. Format-1 scans carry `incomplete: null` |
| De-skew rule "grid floor" with `timing.grid_hz` | `--deskew` places each point with the pose of the last grid step at or before its time, taken from the pose track. Any scan rate (format 1 stays limited to 10 Hz) |
| Manifest `sensor_verification` | `recording_info` carries the recorded status and reasons, marked "recorded at run time". Format 1 keeps the export-time lookup |
| Manifest `sensor_timing`, `format_version` | copied into `recording_info.recording` |
| Camera `k`, `t_offset_from_grid_ns` | not published (the stamp is the capture time `t_ns`, as before) |
| `chunks`, `duplicates_removed`, `density_fingerprint` | not published |
| Lines flushed one by one | live mode also follows `poses.jsonl`; run beside the real runtime before v0.2.0 (§2.3) |

**Not in the recordings, so not implemented:** an interlace field (the format has none), a statement of which
profiles are rotary (needed for `ring`). Recordings made since v0.1.1 carry that statement (`lidar_scan_types`); the
adapter does not read it yet, so it publishes no `ring` field.

**Findings in the real recordings:**
- **The first lidar scan's pose is not the run-start pose** (a runtime bug, fixed in
  v0.1.1; see Known limitations). Its `pose_map`, stamped with `t_ns` = the run
  start, equals the pose of the first grid step, and its `scene_poses` do not hold the run-start pose. The difference
  is 1.23 mm on the 30 Hz grid fixture and 0.018 mm on the 300 Hz one. `poses.jsonl` holds the right pose, and the
  adapter uses it for TF and for the de-skew. The runtime's `deskew_to_map` (v0.1.0) used the first grid step's pose for the
  points of the first grid interval, so the two differ on scan 0 by the same amounts.
- **Live `thinned` can differ from the final one** for a scan (one scan of 220 on the mixed fixture). The live flag
  is provisional by design and marked `thinned_provisional` (§2.1): the final rule also looks at the scans that follow.

### 3.1 Stream types that are not exported

- **v0.2.0 exports cameras and lidars only.** No other stream type has a topic, a message, a TF frame (static or
  dynamic), a `header.frame_id`, a QoS override entry or a custom message type. There is no `sensor_msgs/Range`
  output and no ROS parameter. NVIDIA Physics Raycast was removed from the product; RTX Acoustic and radar are "Not
  available in v0.2.0. Planned for v0.3.0."
- **A format-4 recording opens.** Its camera and lidar streams are exported exactly as the same streams of a format-3
  recording (only `recording.schema`, `recording.format_version`, the notes and `time.lidar_stamp` in
  `/mybots/recording_info` differ). Each other stream is skipped with the runtime's note
  (`mybots_runtime.recording.skip_note`), for example:
  - `stream us_f02: NVIDIA Physics Raycast (type ultrasonic_raycast) was removed in v0.2.0; this stream is skipped, the rest of the recording opens`
  - `stream ua_f02: Ultrasonic (NVIDIA RTX Acoustic) (type ultrasonic_acoustic): Not available in v0.2.0. Planned for v0.3.0. This stream is skipped, the rest of the recording opens`
  - `stream rad_x: type radar is not supported by this reader; skipped` (any other type)
- **Where the note appears:** in the log (logger `mybots.recording`, WARNING, once per stream, also in live mode), in
  the export's notes (`warnings`, printed by the CLI), and in `/mybots/recording_info` under `skipped_streams` (id,
  type, note per stream).
- **What a skipped stream's files are used for:** only its `meta.json` is read (its version, then its type). Its
  extrinsic, `index.jsonl` and data files are never opened, so damage there does not refuse the recording. A stream
  of another format version refuses the whole recording, skipped or not (mixed versions).
- **What `/mybots/recording_info` still holds about such a sensor:** the copy of
  the recording's `rig.json` (`rig.file`) and the copied manifest fields stay unchanged; they are the recording's own
  description, not a stream, so they still name the skipped sensors (rig entries with their type and `output.topic`).
  Besides them only `skipped_streams` and the notes name such a sensor; nothing else in the bag does. A stream whose
  `meta.json` says camera or lidar is exported as such, whatever its rig entry says (the rig is not cross-checked), and
  a rig entry's `output.topic` of a skipped sensor claims no topic.
- **`--sensors`** naming a skipped stream is refused with its note (offline and live); nothing is written.
- **Live mode** behaves the same: the sequencer does not wait for a skipped stream once its folder shows its type,
  and the follower finishes when the run closes.
- **Formats 1 to 3 refuse such a stream**: a stream of any type other than camera or lidar refuses the whole
  recording (`sensor <id>: type '<type>' is not supported (camera, lidar)`), offline and live. The runtime's own
  `list_streams` skips by type in every format; the adapter stays stricter there.
- **An unknown, missing or damaged version is refused** (for example `mybots.run/6` with `format_version` 5; a
  `format_version` that is a string, a float, an explicit null or negative; a schema that does not match it).

---

## Known limitations

| Limitation | Size | Until |
|---|---|---|
| **Scan 0 of each lidar in recordings made up to v0.1.0 (formats 2 and 3): the recorded `pose_map` is not the pose at the stamp.** The runtime gave scan 0 the first grid step's pose and left the run-start pose out of its `scene_poses`. The version field cannot tell such a recording from a fixed one, so the adapter detects it from the data: a scan whose own `scene_poses` have no entry at or before its start is flagged `scan_info.pose_map_approximate: true`, with `pose_map_gap_m` (distance to the `poses.jsonl` pose at the stamp). `pose_map` itself stays as recorded. One warning per export or live session; the list is in `recording_info.pose_map_approximate`. `/tf`, odometry and `--deskew` use `poses.jsonl` and are not affected | **≤ 1.23 mm** on a 30 Hz grid (0.018 mm on a 300 Hz grid); scan 0 only | permanent for those recordings; the v0.1.1 runtime writes the right pose. `recording_info.recording.runtime_version` carries the manifest's value when present, as provenance only |
| **Live `scan_info.thinned` is provisional** (marked `thinned_provisional: true`). It can differ from the final flag | 1 of 220 scans on the mixed fixture | by design. Use the offline export, or the final `recording_info`, for the authoritative list |
| **No `ring` field**, only `channel` | – | not built yet: the runtime records each lidar's scan type since v0.1.1 (`lidar_scan_types`), but the adapter does not read it yet; reading it gives `ring` = `channel` for rotary profiles |
| **`rectify_node` and other best-effort consumers can drop frames** when the bag is played without the player profile, or faster than they can keep up | QoS file only: as few as 6 of 90 frames in one play; default setup: 0 lost in 24 plays at normal speed | use the default setup; play slower if the consumer is slow |
| **The node's sim-time clock reads `/clock` best-effort** (rclpy). It can be one or two `/clock` messages behind | default setup, 16 plays: never ahead; equal in 94 %, one message behind in 5.9 %, two behind in 0.08 % of samples; at most 34 ms of wall time behind | rclpy behaviour; documented |
| **Playback at rate 1 is not real time for large raw images on the test machine (NVIDIA L40S)**, and `image_proc` rectify can then lose frames. Consumer-side, resource-bound | delivered and rectified at rate 1: `cam_pinhole` 15.4 frames/s, 90 of 90; `cam_owl` 6.3, 90 of 90; `cam_hawk` (1920 × 1200, 30 Hz) 6.8, 90 of 90; `v3_cam_hawk` (1920 × 1200, 60 Hz) 8.0, 80 to 87 of 90 (losses among the first 13 frames). `cam_pinhole`: one scattered loss (63 of 90) in about 47 rate-1 plays; 0 losses in 20 judged slow plays | play slower (the rectify tests judge correctness at ≤ 5 frames/s: 90 of 90 on all four fixtures) |
| **Best-effort consumers beside a running Isaac session can miss large frames under load.** Jazzy's `image_proc` `rectify_node` subscribes to `image_raw` and `camera_info` best effort. Beside Isaac (load 4 to 6), a 1.5 MB raw image whose first delivery does not complete is re-sent only to reliable subscribers, so the best-effort node loses it. The adapter's reliable delivery is complete: the reliable checker received every image, equal to the offline export | live test before v0.2.0 (960 × 540 rgb8 camera): rectify lost **30.6 %, 26.5 %, 35.7 %** of 569 frames on the reference rig (2 Hz camera), **60.2 %** of 1,423 on the mixed rig. Images on time: 97 to 99 % rectified; images late at the reliable checker (median 12 to 13 ms): 1 to 9 % | subscribe reliably, or use the offline MCAP export (bag plays: 88 to 90 of 90 at rate 1). The 50 ms heartbeat profile does not help best-effort subscribers (§2.7) |
| **The RViz config (`adapters/ros2/rviz/or68_first_drive.rviz`) has not been loaded in RViz2** | – | not tried yet |
