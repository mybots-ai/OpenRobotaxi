# Run and sensor recording format

A deliberately simple on-disk format: files plus JSON lines, no ROS bag. The ROS 2 adapter (`adapters/ros2/`,
docs/ROS2_ADAPTER.md) converts this format to a ROS 2 bag and can follow a run while it is recorded. Writer: `mybots_runtime.recording`; reader helpers: `load_index`, `read_png`.

## Run directory
```
<run_dir>/
  manifest.json      mybots.run/4, format_version 3 (below; mybots.run/3 = format 2, mybots.run/2 = format 1)
  events.jsonl       one line per control tick (30 Hz): pose, speed, commands, controller state, wheel states
  poses.jsonl        the vehicle pose at the run start and at every render-grid step ("Time" below)
  summary.json       pass/fail per check with measured values, step time, timing breakdown
  route.json         the route actually driven (mybots.route/1: lanelet ids + resampled centreline, map frame)
  rig.json           a copy of the rig file used
  run.usda           the run stage: pinned campus entry + pinned vehicle physics entry (+ runtime overs)
  run.log            the Isaac process log (stdout/stderr)
  kit.log            the Kit log of the run
  step_times.jsonl   wall-clock time of each render-grid step (only in a run that records sensors)
  sensors/<id>/      one directory per rig sensor (below)
  heartbeat.json, watchdog_stacks.txt, watchdog_native.txt   the watchdog's own files (the two .txt files stay empty in a normal run)
  watchdog.json      only after a watchdog abort
  control.json, studio_launch.log, stop   only in a run started from the app: the held keys of Preview drive, the app's start log, the Stop request
  preview_snapshots/ only in a Preview drive
```

## Format versions
| `format_version` | Manifest schema | Stream `meta.json` schema | Since | Meaning of the changed records |
|---|---|---|---|---|
| 1 (implied by the schemas) | `mybots.run/2` | `mybots.recording/1` | until 2026-11-25 | lidar `t_ns` = the measured scene's sim time (fixed 2-tick pipeline latency); points `x y z intensity [t_offset_ns]`, t_offset relative to RTX's frame; legacy 30 Hz de-skew rule; physics 120 Hz |
| 2 | `mybots.run/3` | `mybots.recording/2` | 2026-11-26 | lidar `t_ns` = RTX scan start; points `x y z intensity t_offset_ns channel` (t_offset relative to `t_ns`); grid-floor de-skew with `grid_hz`; `poses.jsonl`; camera `k` / `t_offset_from_grid_ns`; physics 600 Hz |
| **3** | `mybots.run/4` | `mybots.recording/3` | 2026-11-29 | as 2, but recorded with **motion BVH on**: each lidar beam is cast from the sensor pose at its firing time, so de-skew places each point with the pose at `t_ns + t_offset_ns` (`deskew_to_map(..., format_version=3)`), not the grid floor; NVIDIA scan accumulation on the OmniLidar prim; `rtx_prim` (tickRate, scanRateBaseHz, accumulateOutputs, auxOutputType) and render settings recorded; `scan_flags.json` (severely thinned, insufficient data); `step_times.jsonl` (wall clock, not hashed) |
| **4** | `mybots.run/5` | `mybots.recording/4` | v0.2.0 (2026-12-16) | **not written by v0.2.0** (section "Ultrasonic streams (format 4)" below). Added for runs that contain an ultrasonic stream (`ultrasonic_raycast`, `ultrasonic_acoustic`). Camera and lidar streams of a format-4 run carry exactly the format-3 content (only `schema` / `format_version` differ). Runs without an ultrasonic stream stay format 3. Section "Ultrasonic streams (format 4)" below |

- Both files state `format_version`; unchanged fields keep their names.
- `recording.run_format(stream types)` picks the version a new run is written in: 3 for every run of v0.2.0.
- Unknown stream type (from format 4 on): a reader skips that stream with a visible note
  ("stream <id>: type <type> is not supported by this reader; skipped") and opens the rest; a `meta.json` without a
  `type` key is treated the same way (note "type None ..."; no recording written by this code lacks it)
  (`recording.list_streams`, the app's player, `recordings_core.timeline` `notes`); an unknown or missing
  `format_version` is still refused. The ROS 2 adapter reads format 4 the same way: camera and lidar streams as in
  format 3, a stream of another type skipped with a note (docs/ROS2_ADAPTER.md §3.1).
- `mybots_runtime.recording.load_index` dispatches on the version and **refuses unknown or missing versions** with a clear
  message (`UnsupportedRecording`).
- `load_index_v1` (the pre-any-rate path) refuses version 2.
- `deskew_to_map` refuses a version-2 row under the version-1 rule.
- Readers outside this repo (e.g. the ROS 2 adapter) must check `format_version` too.

## manifest.json (`mybots.run/4`, `format_version` 3)
| Key | Content |
|---|---|
| `pins`, `pins_loaded` | campus + vehicle release: tag, commit, checkout path; what was actually loaded (commit, dirty flag) |
| `layers` | SHA-256 of every resolved layer and asset; `outside_pins` (must be empty) |
| `rig` | file, **sha256**, name, validation issues (warnings) |
| `route_id` | e.g. `garage_hall_loop` |
| `physics_hz`, `physics_dt_s`, `control_hz`, `substeps` | step sizes: since 2026-11-26 600 Hz physics for every rig, 30 Hz control, 20 physics steps per control tick (before: 120 Hz, 4 substeps) |
| `sensor_timing` (since 2026-11-26) | the any-rate timing: `physics_hz`, `control_hz`, `grid_hz`, `grid_step_ns`, `render_policy` (`sync_every_grid_step` / `event_driven`), `gate_cameras`, per sensor {`type`, `rate_hz`, `chunked`, `on_grid`, `max_offset_ns`}, `deskew_mapping`, `contract` |
| `sensor_verification` (since 2026-11-26) | per enabled sensor at run time: `profile`, `status` (`verified` / `not verified` / `not covered`), `reasons`; `table`: the verification table's file, schema, created date, timing basis, source |
| `kit_args`, `time_of_day`, `isaac_sim` | renderer/exposure launch arguments, lighting variant, Isaac version |
| `estimates_in_use` | every vehicle quantity with status ESTIMATE |
| `gpu_environment` | `at_start` / `at_end`: other GPU processes (nvidia-smi: pid, name, MiB), other Isaac/Kit processes, `heavy` (≥ 500 MiB, not desktop, or Isaac/Kit), `warning`, `studio_monitor` (the parent app, PID-verified: label "Studio monitor, 10 Hz", MiB, `warns`; it does not warn while its loop is at 10 Hz); `during`: GPU utilisation mean/max and memory max sampled every 2 s. The runtime prints a `[session] WARNING` at start when `warning` is true. RTX lidar anomaly rates depend on GPU load |
| `studio_context` | `null` for a CLI run. For a run started from the app: `studio_pid`, `variant` (`garage_10hz` / `closed_10hz`), `planned` {stage, viewport, loop_hz}, the mode actually used (`stage` kept/closed, `viewport` off/on, `loop_hz` read back, null = unthrottled), `fallbacks` [{step, reason, used}], `as_planned`. Also in `summary.json` (`studio_context`, `studio_fallbacks`) |
| `sensor_assets` | Per sensor rendered from a profile USD: `asset`, `path`, `resolved` (`cache` / `remote` / `missing`), `sha256` (verified against the offline cache manifest), `problem` |
| `cameras_with_profile_lens` | Cameras rendered with their profile's own lens model (validated profiles), with the model name |
| `session_mode`, `step_mode`, `viewport_render` | `record` / `preview` (`live` only in recordings made before v0.2.0); `sync` (a render every grid step) / `event` (renders only at camera instants, no lidar) / `async` (preview); headless viewport render (default `false`) |
| `recording` | `camera_encoding` (`png` lossless default / `jpeg` opt-in lossy), `lossless`, `jpeg_quality` |
| `rig.mount_category_overrides` | sensors on a mount of another category: sensor, mount, categories, the rig's reason. Always empty since 2026-12-15 (such rigs are refused); kept so readers of format 3 need no change |
| `streams` | per sensor: `frames`, `t_first_ns`, `t_last_ns`, `rate_hz`, `dir` |
| `contacts` | vehicle-body contact reports (first time per collider pair) |
| `events_sha256`, `timing` | hash of events.jsonl (the determinism test compares it); render/record time totals |

## Time
**Any-rate timing (since 2026-11-26).** Fields were only added; the reader interface
(`load_index`, `meta.json`, `index.jsonl` keys, the point column order) is unchanged. One meaning changed: a lidar row's
`t_ns`.
- **Clock:** physics step count × 1/600 s, counted from the last reset. Grid steps are aligned to multiples of 1/G.
- **Camera frame:** `t_ns` = the capture instant on the render grid = `ref_ns` (ReferenceTime). Frames fall at k / rate
  after the reset. New per-frame fields: `k` (frame number), `t_offset_from_grid_ns` (capture − nominal k / rate; 0 when
  the rate is on the grid, otherwise within ±half a grid step; the bound is in meta.json `timing.max_offset_ns`).
- **Lidar scan:**
  - `t_ns` = **RTX's scan start** (the start of the configured period [k·P, (k+1)·P) on RTX's clock, which equals the
    sim clock); `rtx_scan_end_ns` = its end; `scan_period_ns`.
  - `pose_map` = the base_link pose at `t_ns` (interpolated between grid steps).
  - Point column `t_offset_ns` = the point's RTX time − `t_ns` (0 … period).
  - New fields:
    - `chunks`: RTX frames that delivered the points: `frame_start_ns`, `frame_end_ns`, `read_t_ns`, `frame_id`, `n`,
      `t_offset_reference` (`timestampNs`: the GMO definition, point time = timestampNs + timeOffsetNs; the fallbacks
      `frame_start` / `scan_start` only if RTX leaves timestampNs at 0).
    - `incomplete` (true when RTX frames leave a gap in the scan period) and
      `coverage_gap_ns`.
    - `duplicates_removed`: points delivered twice. The MRS1000 re-emits part of a scan as one end-of-period chunk.
    - `scene_poses`: base_link poses of the grid steps in the scan.
    - `delivered_t_ns`: the grid step at which the scan was written.
  - Removed: the fixed 2-tick pipeline latency (`LIDAR_PIPELINE_TICKS`). Recordings before 2026-11-26 keep the old
    meaning below.
- **De-skew (any-rate):** `mybots_runtime.sensors.deskew.deskew_to_map(points, row, extrinsic, grid_hz=meta["timing"]["grid_hz"])`
  places each point with the pose of the last grid step at or before `t_ns + t_offset_ns`.
- **Lidar points:** a 6th column `channel` = RTX `channelId` per point (−1 if RTX did not provide it). The first 5
  columns are unchanged. **Ring:** RTX provides `channelId` for every profile tested, but what it means
  depends on the profile.
  - **Rotary profiles** (Ouster, Hesai): `channelId` is the laser line, i.e. the ROS `ring`.
  - **Solid-state tables** (Example_Solid_State, SICK): every table entry is its own channel. Example_Solid_State has
    50,000 channel ids, not 50 lines, so `channel` is not a ring. A ring must be derived from the point's elevation
    against the profile's elevation table (`mybots_runtime.sensors.lidar_config`). The adapter should do so and say
    which profiles it derives.
- **meta.json** (per sensor): `timing` {`rate_hz`, `grid_hz`, `physics_hz`, `on_grid`, `max_offset_ns`, `chunked`,
  `stamp`, `deskew_mapping`}; lidar: `density_fingerprint` (points per 0.25° elevation bin and per range bin
  0–5 / 5–10 / 10–30 / 30–80 / 80+ m, summed over the run).
- **Manifest density flag:** `rtx_anomalies[<lidar>].density_variation` = {flag `rtx_far_field_density_variation`,
  numbers}. It is written when two same-input runs differ by more than 0.2 % inside the grazing band
  (`mybots_runtime.sensors.density`).

- **`poses.jsonl` (run dir, since 2026-11-26):** one line per pose, `{"t_ns", "pose_map": [x, y, z, qw,
  qx, qy, qz], "kind"}`. `kind` is `t0` for the scene pose at the end of each reset (before any sensor event) and `grid`
  for every render-grid step. These are the scene states the sensors render, so tf at any scan start or point time
  interpolates between two rendered scenes.
  - **Size:** about 120 bytes per line: 3.6 KB per simulated second on a 30 Hz grid, 36 KB/s on a 300 Hz grid.
  - **Not at physics rate P = 600 Hz:** that would be 72 KB/s plus a pose read on every physics step, and the sensors
    never see the states between grid steps.
- **Live readers:** every `index.jsonl` and `poses.jsonl` line is flushed when written (flush, not fsync), so a
  consumer tailing the files sees a frame as soon as it is recorded.

**Before 2026-11-26** (history; recordings of that period):
- **Clock:** `t_ns` is physics sim time in integer nanoseconds, i.e. physics step count × (1/120 s), counted from the
  timeline start at the last reset.
- **Events:** one per control tick; tick times step by 33.3 ms.
- **Camera frame:** `t_ns` is the render's sim time. Replicator `ReferenceTime` is stored as `ref_ns` and equals `t_ns`
  (tested).
- **Lidar scan:** `t_ns` is the sim time of the scene the scan measured. RTX lidar output arrives 2 control ticks after
  the scene it measured (measured pipeline latency: the garage-wall test fails by 5–20 cm without this
  correction). RTX's own stamps are kept as `rtx_scan_start_ns` / `rtx_scan_end_ns`, the delivery time as
  `delivered_t_ns`.
- **Lidar motion (since 2026-11-24):** `t_ns` / `pose_map` is ONE pose for a scan
  that spans 100 ms (10 Hz). The simulator renders the scan from the scene states of the (up to four) control ticks
  inside that window, so while the vehicle moves, points are displaced by up to about one tick × speed (measured: 6.7 cm
  at 2 m/s across the direction of travel). To de-skew, place each point with the pose of the tick that rendered it:
  with W0 = rtx_scan_end_ns − scan period: `t_scene = W0` for t_offset < TICK/2 (pose interpolated), otherwise
  `W0 + TICK/2 + TICK·floor((t_offset_ns − TICK/2)/TICK)` (TICK = 1/30 s; corrected 2026-11-24), using
  the scan's `scene_poses`. Implemented in `mybots_runtime.sensors.deskew.deskew_to_map()`; de-skewed garage-wall fits
  ≤ 1 cm.

## sensors/<id>/
- **`meta.json`** (`mybots.recording/3`, `format_version` 3; /2 = format 2, /1 = format 1):
  - `type`, `profile`, `rate_hz`, `mount`;
  - **`extrinsic`**: base_link → data frame, from the vehicle release mount data (plus the rig RPY/offset in recordings made before 2026-12-15; since then the design pose only), never
    hard-coded;
  - `extrinsic_usd_check`: the same transform read back from the composed stage (must agree).
  - **Camera:** `intrinsics` (`K` row-major 3×3, width, height, hfov, pinhole, no distortion) and `image` (encoding,
    convention).
  - **Camera with a profile lens** (validated lens profiles): `intrinsics.K` is null; `intrinsics.lens_model` = {model (fisheyePolynomial | opencvPinhole | ...), nominal_wh, render_wh, cx, cy, coefficients (poly | k, p, s | fx, fy), max_fov_deg, schemas} and `profile_camera_attributes` (the optical prim's authored values). Pixels of a point in the optical frame: `mybots_runtime.sensors.projection.project(lens_model, points)`; the lens works at the nominal size, mapped to the image by one isotropic scale (render width / nominal width).
  - Camera additions in v0.2.0 (additive within format 3): `intrinsics.lens_model.defaulted`
    (sorted list of OmniLensDistortion attributes NOT authored, so the schema fallback was used; `[]` = all authored;
    every recorded opencvPinhole / opencvFisheye lens model), `intrinsics.lens_model.model` may be `"opencvFisheye"`,
    and `intrinsics.sensing_opencv_fisheye_k0` (only the converted Sensing fisheyes in the product: decision, status
    per profile, fx, fy, formula, formula_source, cx_cy, imageSize, k, inputs, dropped). Old recordings lack them.
  - **`intrinsics.camera_info`** (every camera; used by the ROS 2 adapter, `sensor_msgs/CameraInfo` fields). All values are in the RECORDED image's pixels: `width`, `height`, `distortion_model`, `D`, `K` (3×3
    row-major), `R` (identity) and `P` (3×4, `[K | 0]`).
    - pinhole camera → `plumb_bob`, `D` = 0 (exact);
    - `opencvPinhole` lens → `plumb_bob` `[k1 k2 p1 p2 k3]`, or `rational_polynomial` `[k1 k2 p1 p2 k3 k4 k5 k6]` when
      k4..k6 ≠ 0. K is the lens' fx, fy, cx, cy scaled by render width / nominal width. `exact: true` unless thin-prism
      s1..s4 ≠ 0, which ROS cannot represent;
    - fisheye lenses (`fisheyePolynomial` f-theta, …): ROS has no f-theta model. The adapter publishes `equidistant`
      (OpenCV fisheye / Kannala-Brandt `[k1 k2 k3 k4]`, r = f·(θ + k1θ³ + k2θ⁵ + k3θ⁷ + k4θ⁹)) **fitted** to the lens
      over its field of view, with `exact: false`, `fit_max_px`, `fit_rms_px` and `fit_range_deg` (radial fit error, in
      recorded pixels). **`fit_max_px` is the maximum and `fit_rms_px` the RMS of the radial error |r_lens(θ) −
      r_fit(θ)| over the fit samples θ ∈ (0, `fit_range_deg`]** (400 samples; `fit_range_deg` = the lens' max FOV / 2, i.e. the
      whole lens field including the image corners). Owl at 1920×1200: fit_max_px **0.462**, fit_rms_px **0.118**,
      fit_range_deg 117.38 (2026-11-26). Evaluating the recorded coefficients on 20,000 θ samples gives the same max
      (0.4618 px). A re-fit with denser sampling yields slightly different coefficients and max ≈ 0.49 px (what the ROS 2
      adapter measured), so always use the recorded coefficients together with their recorded errors. Hawk at 1920×1200: max 0.05 px (checked against
      `cv2.fisheye.projectPoints`). Consumers needing the exact
      lens use `lens_model` with `mybots_runtime.sensors.projection.project`.
  - **Lidar:** `points` (dtype, columns, frame).
- **`index.jsonl`**, one line per frame:
  `{"i", "t_ns", "file", "pose_map": [x, y, z, qw, qx, qy, qz], ...}`.
  - `pose_map` is the base_link pose in the map frame at `t_ns`, so `T_map_sensor = pose_map ∘ extrinsic`.
  - Camera extras: `ref_ns`, `shape`, `tick`.
  - Lidar extras: `n`, `rtx_scan_start_ns`, `rtx_scan_end_ns`, `delivered_t_ns`, `frame_id`, `tick`,
    `azimuth_max_slice_share`, `collapsed`; since 2026-11-24 also `rtx_frame_start` / `rtx_frame_end` (RTX's
    `{t_ns, pos_m, orientation}` of the sensor) and `scene_poses` (`[[t_ns, [x, y, z, qw, qx, qy, qz]], ...]`: base_link
    poses of the control ticks in the scan window, for de-skewing).
  - Lidar point arrays: `float32`, columns `x, y, z, intensity, t_offset_ns` (sensor frame; `t_offset_ns` = RTX
    `timeOffsetNs` of the point within the scan; recordings before 2026-11-24 have the first 4 columns only).
  - **Collapsed-scan flag** (since 2026-11-22;
    RTX defect):
    - **Definition:** a scan is **collapsed** when **more than 50 % of its points lie in one 5° azimuth slice**.
    - **Slices:** fixed and aligned at multiples of 5° (azimuth = atan2(y, x) in the sensor frame, [−180°, 180°)).
    - **Fields:**
      - `azimuth_max_slice_share` is the largest share in any slice (normal scans of a 100° sensor: about 0.06);
      - `collapsed` is `true` / `false`.
    - **When it is not computed:** both fields are `null` for an empty scan, or for a profile whose horizontal FOV is
      < 20°. On such a sensor every scan would exceed 50 % in one slice by construction.
    - **Consumers should skip scans with `collapsed: true`.** Their points are not usable geometry.
    - Implemented in `mybots_runtime.sensors.lidar_quality`.
  - **Lidar anomaly summary**, written at close into the stream's `meta.json`
    `anomalies`:
    - `scans`, `expected_scans`, `period_ns`;
    - `thinned` / `thinned_indices`: a scan with < 90 % of the largest point count among its ±3 neighbours (a lost
      render sub-frame);
    - `collapsed` / `collapsed_indices`: the per-scan flag above;
    - `skipped` / `skipped_t_ns`: **the stamp of every missing scan**. A skipped scan is an isolated single-scan gap
      (two stamps exactly 2 periods apart);
    - `bad_gaps`: every other gap (two or more consecutive missing scans, or a gap that isn't a multiple of the period).
      A bad gap fails the run's timing check.
  - The same counts go into the manifest (`rtx_anomalies.<sensor>`: scans, expected_scans, thinned, collapsed,
    skipped, bad_gaps) and into the run's `summary.json` (`rtx_anomalies`).
  - Camera streams have no anomaly summary: no camera skip has been observed, so camera timing stays strict.
- **Camera frames:** `<i:06d>.png`, RGB8, in the **ROS optical frame** convention: row 0 is the top of the image, +X
  right, +Y down, +Z forward. The extrinsic is expressed in that optical frame.
  - **Opt-in lossy format** for long runs (`cli_run --camera-format jpeg --jpeg-quality 90`): `<i:06d>.jpg`, 4:4:4.
    It is recorded in `meta.json` `encoding` and in the manifest `recording`. PNG stays the default; a unit test pins
    the PNG bytes of the default path. Use `read_image` to read either.
- **Lidar scans:** `<i:06d>.npy`, float32 (N, 4) = x, y, z [m] in the **sensor frame** (+X forward, +Y left, +Z up; the
  mount frame) plus intensity. They are converted from RTX generic-model-output (spherical: azimuth°, elevation°,
  range m).

## Frames
- **map** = campus world = Lanelet2 local coordinates. The origin is at the garage door threshold.
- **base_link** = the vehicle's axle midpoint on the ground: +X forward, +Z up.
- **Mount frames:** +X boresight, +Z up (the vehicle release's frame conventions).

## Lidar scan type (since v0.1.1, an addition within format 3)
- **`manifest.json` `lidar_scan_types`:** `{sensor_id: "ROTARY" | "SOLID_STATE"}`, read at run time from each lidar's
  own profile config (the OmniLidar prim's `omni:sensor:Core:scanType`).
- **`meta.json` `rtx_prim`:** also carries `omni:sensor:Core:scanType`, next to `tickRate`, `scanRateBaseHz`,
  `accumulateOutputs` and `auxOutputType`.
- **ROS `ring`:** for `ROTARY` profiles `channel` is the laser line, i.e. the ring. For `SOLID_STATE` profiles every
  beam is its own channel, so a ring must be derived from elevation (see "Lidar points" above).
- **Not a format change:** only added, no existing meaning changes, so `format_version` stays 3. Format-3 recordings
  made by v0.1.0 lack the key: readers fall back to the profile table (`data/sensor_profiles/isaac-6.1.0.json`,
  `scan_type`).

## Runtime version and the scan-0 pose (since v0.1.1, an addition within format 3)
- **`manifest.json` `runtime_version`:** identifies the producing runtime (absent = v0.1.0 or earlier). It is
  provenance only.
- **Scan-0 defect, detected from the data (primary):** a scan whose own `scene_poses` have no entry at or before its
  scan start has an approximate `pose_map` (v0.1.0: scan 0, up to 1.23 mm measured). From v0.1.1, scan 0's
  `scene_poses` include the t0 pose and its `pose_map` is interpolated from it.
- The `poses.jsonl` t0 entry (`"kind": "t0"`) is present in v0.1.0 recordings too, so it does not identify the defect.
- Not a format change: `format_version` stays 3.

## Ultrasonic streams (format 4): not written and not played by v0.2.0
- v0.2.0 supports cameras and lidar. Radar and ultrasonic are not available yet and are planned for v0.3.0. Every run
  of v0.2.0 is written in format 3.
- Format 4 was added for two stream types, `ultrasonic_raycast` (NVIDIA Physics Raycast, removed in v0.2.0) and
  `ultrasonic_acoustic` (NVIDIA RTX Acoustic, not available in v0.2.0). The writer refuses both.
- **Old recordings still open.** A reader skips a stream of either type with a visible note and opens the rest:
  - "stream <id>: NVIDIA Physics Raycast (type ultrasonic_raycast) was removed in v0.2.0; this stream is skipped, the
    rest of the recording opens"
  - "stream <id>: Ultrasonic (NVIDIA RTX Acoustic) (type ultrasonic_acoustic): Not available in v0.2.0. Planned for
    v0.3.0. This stream is skipped, the rest of the recording opens"
  The note is shown on the Recordings screen and written to the log (logger `mybots.recording`). The files of the
  skipped stream are not changed.
- Camera and lidar streams of a format-4 run are read exactly as format 3.
- The ROS 2 adapter reads a format-4 recording the same way: camera and lidar streams as format 3, and each stream of
  another type skipped with the same note (docs/ROS2_ADAPTER.md §3.1).

## Calibration runs (v0.2.0, additions; not a format change)
`calibration/turntable.jsonl` one row per control tick
(30 Hz): `t_ns`, `physics_step`, `deck_yaw_deg` (measured, unwrapped), `deck_speed_deg_s`, `chassis_yaw_rel_deck_deg`
(recorded and displayed only; the calibration check judges with the per-physics-step pose); `calibration/result.json` the runner's result
copied byte for byte; manifest `calibration` {room_release {campus_tag, commit}, turntable_settings {name: {value,
source}}, result_sha256, track}.
Writer: `mybots_runtime.calibration_record`; the calibration runner calls it for the turntable track, the copied
`calibration/result.json` and its SHA-256.

## Interlaced lidars (none in Isaac 6.1)
No Isaac 6.1 lidar profile is interlaced: each has exactly one emitter state, and consecutive scans repeat the same beam
table (measured on the SICK profiles). The format has no interlace field. If a profile with
several emitter states appears, each output scan stays one configured period (as the device's ROS driver delivers it).
A field `interlace_phase` (= the emitter-state index, k mod states) would then be added with a new `format_version`.

