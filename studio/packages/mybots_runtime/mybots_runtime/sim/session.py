# Provenance: OS (mybots-workspace) @ 3acbaf201bfbffef727241e19baf6c5fd17e19da :
#   studio-kit/exts/mybots.studio/mybots/studio/rtx_runtime.py  (reuse with rewrite: sensor factory knowledge -
#   isaacsim.sensors.experimental.rtx lidar creation, fabricDefaultStageFrameHistoryCount >= 3 for annotators, Motion BVH
#   only with radar, every created sensor tracked and released on shutdown)
# Provenance: OR (mybots-vehicle-runtime) @ e9efba96dacd3c4855065a6f8cf630f05957a7b7 : runtime/sim/session.py
#   (reuse with rewrite: session lifecycle open/reset/step/close; sim-time stamping of sensor outputs)
"""Control API (docs/DESIGN.md section 3.2) - headless Isaac session for the PhysX Vehicle (the rig names the vehicle release).

    s = Session.open(rig="rigs/examples/or68_first_drive.rig.json", run_dir="runs/x")      # starts Isaac
    s.reset(spawn="garage_exit_lane")
    while ...:
        s.command(steer_rad=..., speed_mps=...)        # or accel_mps2=...; clamped to the vehicle release limits
        obs = s.step()                                 # one control period (33.3 ms: grid_hz/30 render steps)
        obs.t_sim, obs.pose_map, obs.twist, obs.wheels
    s.estop()                                          # latched until reset: emergency braking to standstill
    s.close()                                          # releases sensors in order, writes the manifest

Stepping (docs/RUNTIME_STEPPING.md, docs/ANY_RATE_TIMING.md; contract GATES_V010 R5-contract): physics always at
P = 600 Hz (mybots_runtime.sim.timing.PHYSICS_HZ); each rig renders on a grid G that divides P (one Kit update per grid
step, P/G physics steps each); the controller runs every 33.3 ms (G/30 grid steps). With a lidar every grid step is a
synchronous Replicator step; camera render products are enabled only on their capture steps when gated. The clock is
the physics step count x dt.
Sensors: one camera/lidar per rig entry, created as children of the vehicle mount prims (they move with the chassis);
recorded with physics sim time stamps (mybots_runtime.recording). A watchdog aborts a stalled process.
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Optional

from mybots_runtime import pins as pins_mod
from mybots_runtime.profiles import ProfileTable
from mybots_runtime.recording import PLANNED_STREAM_TYPES as ACOUSTIC_TYPES, StreamWriter, run_format
from mybots_runtime.rig import sensor_types as _sensor_types
from mybots_runtime.rig.model import Rig
from mybots_runtime.rig.validate import (errors as rig_errors, mount_category_overrides, simulation_blockers,
                                         validate as rig_validate)
from mybots_runtime.runlog import RunLog, repo_state
from mybots_runtime.sensors.lens import lens_of, renders_profile_lens
from mybots_runtime.sensors.lidar_prim import manifest_exceptions as sensor_manifest_exceptions
from mybots_runtime.sensors.lidar_quality import collapsed_flag
from mybots_runtime.sensors.models import lidar_spherical_to_xyz, sensor_extrinsic
from mybots_runtime.sim import timing as timing_mod
from mybots_runtime.sim.common import (VEH, WHEEL_LINKS, git_info, quat_from_ypr, rotate,
                                       usd_asset, ypr_from_quat)
from mybots_runtime.vehicle.release import VehicleRelease
from mybots_runtime.supervise import ENV_STARTUP_LIMIT
from mybots_runtime.watchdog import Watchdog
from mybots_runtime.gpu_env import hardware as gpu_env_hardware

NONVISUAL_SETTING = "/rtx/materialDb/nonVisualMaterialCSV/enabled"
# Lidar scans are stamped with RTX's own scan times (GATES_V010 R5-stamps); the earlier fixed pipeline latency
# (LIDAR_PIPELINE_TICKS = 2 control ticks) is no longer used.


def runtime_refusals(rig) -> list:
    """Why the runtime refuses a rig because of a sensor type that is not in this version (empty: none). Pure, called
    before Isaac starts. v0.2.0 (user decision 2026-12-22): radar and NVIDIA RTX Acoustic ("Not available in v0.2.0.
    Planned for v0.3.0.") and the removed NVIDIA Physics Raycast. Disabled sensors are refused too: such a rig is not
    a v0.2.0 rig."""
    out = []
    for s in rig.sensors:
        ref = _sensor_types.refusal(s.type)
        if ref:
            out.append(f"sensor {s.id} on mount {s.mount}: {ref[1]}")
    return out


def _runtime_version() -> str:
    from mybots_runtime import __version__
    return __version__


@dataclass
class Observation:
    t_ns: int
    t_sim: float
    pose_map: tuple            # (x, y, z, qw, qx, qy, qz) of base_link in the map frame
    yaw: float
    twist: dict                # {"v_long_mps", "yaw_rate_rps"}
    wheels: dict               # {fl: {"steer_rad", "omega_rps", "on_ground"}, ...}
    estopped: bool


@dataclass
class _Sensor:
    id: str
    type: str
    rate_hz: float
    every_ticks: int
    mount_path: str
    prim_path: str
    writer: StreamWriter
    handles: dict = field(default_factory=dict)
    last_scan: Optional[int] = None
    sched: object = None                                         # cameras: timing.CameraSchedule
    acc: list = field(default_factory=list)                      # lidars: chunks since the last scanComplete
    enabled: bool = True                                         # cameras: render product updates enabled


RUN_MODES = ("record", "preview")        # Session.open(mode=...); the command lines offer the same two


def app_startup_limit_s() -> float:
    """The start-up limit of a drive started by the app, in seconds (round 4, Q18); 0.0: none. Its supervisor passes it
    (mybots_runtime.supervise, MYBOTS_STARTUP_LIMIT_S) only for mybots-run --startup-limit, which only the app passes:
    gates and the command line have none. The calibration room opens through _open, not open, and never reads it."""
    try:
        v = float(os.environ.get(ENV_STARTUP_LIMIT) or 0.0)
    except ValueError:
        return 0.0
    return v if math.isfinite(v) and v > 0.0 else 0.0


class SessionError(RuntimeError):
    pass


class Session:
    # Extension points for a subclass (default: nothing added; the calibration room's RoomSession sets them, D5
    # 2026-12-17): Kit launch arguments of this process only (never a global Kit config: kit_isolation unchanged),
    # extra NVIDIA LidarSensor annotators, and extra per-return lidar columns that _lidar_extra_columns() returns.
    extra_kit_args: tuple = ()
    lidar_extra_annotators: tuple = ()
    lidar_extra_columns: tuple = ()
    startup_limit_s: float = 0.0          # a drive the app started: its start-up limit (open(); round 4, Q18)

    # ------------------------------------------------------------------ open
    @classmethod
    def open(cls, rig, run_dir, compat=str(pins_mod.DEFAULT_COMPAT), time_of_day="day", physics_hz=timing_mod.PHYSICS_HZ, control_hz=30,
             watchdog_s=60.0, startup_watchdog_s=600.0, route_id=None, width=960, height=540,
             camera_encoding="png", jpeg_quality=90, mode="record") -> "Session":
        """camera_encoding: "png" (lossless, default) or "jpeg" (opt-in lossy for long runs; recorded in the manifest).
        mode: "record" (default; synchronous Replicator step every tick - the recording contract, unchanged) or
        "preview" ("Preview drive (no sensor data)", DESIGN §3.12: NO RTX sensors are created and nothing is recorded
        under sensors/; the viewport renders a chase camera; plain app.update() stepping). Any other mode is refused
        before anything starts (the old live mode was removed on 2026-12-26, audit item 6)."""
        if mode not in RUN_MODES:
            raise SessionError(f"run mode {mode!r} is not a run mode (choose one of: {', '.join(RUN_MODES)})")
        s = cls()
        s.camera_encoding, s.jpeg_quality, s.mode = camera_encoding, int(jpeg_quality), mode
        s.step_mode = os.environ.get("MYBOTS_STEP_MODE", "sync")      # "sync" | "hybrid" | "async" (studies)
        # A drive the app started (round 4, Q18): no start-up phase without inner beats (the layer hashes, the sensors,
        # the stage open before the stage-load loop beats) is ended before its start-up limit; its supervisor ends a
        # start-up that does not finish at that limit. Without it every budget is as before.
        s.startup_limit_s = app_startup_limit_s()
        s._open(rig, Path(run_dir), compat, time_of_day, physics_hz, control_hz, watchdog_s,
                max(startup_watchdog_s, s.startup_limit_s), route_id)
        return s

    def _open(self, rig_path, run_dir, compat, time_of_day, physics_hz, control_hz, watchdog_s, startup_watchdog_s, route_id):
        self.run_dir = run_dir
        run_dir.mkdir(parents=True, exist_ok=True)
        self.physics_hz, self.control_hz = int(physics_hz), int(control_hz)
        if self.physics_hz % self.control_hz:
            raise SessionError("physics_hz must be a multiple of control_hz")
        self.substeps = self.physics_hz // self.control_hz           # physics steps per control tick
        self.dt_ns_phys = 1e9 / self.physics_hz
        # ---- pins, vehicle, rig (pure, before Isaac starts)
        self.rig_path = Path(rig_path)
        self.rig = Rig.load(self.rig_path)                           # refuses radar, RTX Acoustic and Physics Raycast (RigRefused)
        not_in_version = runtime_refusals(self.rig)                  # the same refusal for a rig object, before Isaac starts
        if not_in_version:
            raise SessionError("rig cannot be simulated: " + "; ".join(not_in_version))
        try:
            P = pins_mod.Pins.for_rig(self.rig, compat)              # the vehicle this rig was made for
        except pins_mod.VehicleNotInstalled as e:
            raise SessionError(f"rig {self.rig_path}: {e}")
        chk = P.check_all()
        if not chk.ok:
            raise SessionError("pins check failed: " + "; ".join(chk.problems))
        self.P = P
        env, vpin = P.environment, P.vehicle
        self.vehicle = VehicleRelease.from_pin(vpin)
        dyn = {k: q.value for k, q in self.vehicle.dynamics.items()}
        if dyn.get("suspension") != "physx_vehicle":
            raise SessionError(f"vehicle {vpin.tag} is not a PhysX Vehicle model (its dynamics.json must give suspension "
                               "'physx_vehicle')")
        self.dyn = dyn
        self.profiles = ProfileTable.load(P.isaac_version)
        issues = rig_validate(self.rig, self.vehicle, self.profiles, vpin.tag)
        if rig_errors(issues):
            raise SessionError("rig invalid: " + "; ".join(f"{i.where}: {i.message}" for i in rig_errors(issues)))
        blockers = simulation_blockers(self.rig, self.vehicle, self.profiles, int(self.control_hz))
        if blockers:
            raise SessionError("rig cannot be simulated: " + "; ".join(blockers))
        self.rig_issues = issues
        # any-rate timing: the rig's render grid (GATES_V010 R5-contract)
        self.rt = timing_mod.choose([] if self.mode == "preview" else timing_mod.rig_sensors(self.rig, self.profiles),
                                    self.physics_hz, self.control_hz)
        self.grid_hz = self.rt.grid_hz
        if self.physics_hz % self.grid_hz or self.grid_hz % self.control_hz:
            raise SessionError(f"render grid {self.grid_hz} Hz must divide physics {self.physics_hz} Hz and be a multiple of control {self.control_hz} Hz")
        self.substeps_grid = self.physics_hz // self.grid_hz              # physics steps per grid step
        self.grid_steps_per_tick = self.grid_hz // self.control_hz
        self.spawns = json.loads((env.checkout / env.extra["spawn_points"]).read_text())["spawn_points"]
        entry = env.checkout / env.entry
        phys_entry = vpin.checkout / vpin.extra["physics_entry"]
        self.log = RunLog(run_dir)
        # GPU environment (owner requirement 2026-11-23): lidar anomaly rates depend on GPU load
        from mybots_runtime import gpu_env
        self.studio_context = gpu_env.studio_context()      # None for a plain CLI run
        self.gpu_at_start = gpu_env.snapshot(self.studio_context)
        if self.studio_context is not None:
            sc = self.studio_context
            print(f"[session] started from the Studio (pid {sc.get('studio_pid')}): stage {sc.get('stage')}, viewport "
                  f"{sc.get('viewport')}, Studio loop {sc.get('loop_hz') or 'unthrottled'} Hz"
                  + (f"; FALLBACKS: {sc.get('fallbacks')}" if sc.get("fallbacks") else ""), flush=True)
        if self.gpu_at_start["warning"]:
            names = [f"{p.get('name') or p.get('cmd', '')[:60]} (pid {p['pid']}, {p.get('mem_mib', '?')} MiB)"
                     for p in self.gpu_at_start["heavy"]] + \
                    [f"Isaac/Kit pid {p['pid']}: {p['cmd'][:80]}" for p in self.gpu_at_start["other_isaac_kit_processes"]
                     if p["pid"] not in {h["pid"] for h in self.gpu_at_start["heavy"]}]
            print("[session] WARNING: other GPU-heavy / Isaac / Kit processes are running; RTX lidar anomaly rates "
                  "depend on GPU load: " + "; ".join(names), flush=True)
        self.gpu_sampler = gpu_env.GpuSampler().start()
        # ---- run stage (vehicle placed later by reset)
        self.run_usda = run_dir / "run.usda"
        self.run_usda.write_text(f"""#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
    subLayers = [
        {usd_asset(entry)}
    ]
)

over "World"
{{
    def Xform "Vehicle" (
        prepend references = {usd_asset(phys_entry)}
    )
    {{
        double3 xformOp:translate = (0, 0, 100)
        quatd xformOp:orient = (1, 0, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
    }}
}}
""")
        exposure = (["--/rtx/post/histogram/enabled=true", "--/rtx/post/histogram/useExposureClamping=false"]
                    if time_of_day == "night" else ["--/rtx/post/histogram/enabled=false"])
        # Kit's default log location is inside the (read-only) Isaac install, so Kit would log nowhere: log into the run dir
        self.kit_log_path = run_dir / "kit.log"
        self.kit_args = [f"--{NONVISUAL_SETTING}=false"] + exposure + [f"--/log/file={self.kit_log_path}", "--/log/enabled=true"]
        self.kit_args += list(self.extra_kit_args)                                                 # subclass (room)
        from isaacsim import SimulationApp                     # noqa: E402  (pxr only after this)
        from mybots_runtime.kit_isolation import cache_state, isolated   # no uploads, isolated Kit config (owner rule)
        self.kit_cache_at_start = cache_state("runtime")
        # motion BVH on (round 5h, GATES_V010 R5h-bvh): NVIDIA's supported configuration with multi-tick lidar ("Multi-tick
        # is enabled but motion BVH is not active. This is not supported."); without it RTX drops elevation bands
        # (severe thinning ~1 % of scans; 0 of 1,138 with it)
        self.app = SimulationApp(isolated({"headless": True, "width": width_default(), "height": 540, "enable_motion_bvh": True,
                                           "extra_args": self.kit_args},
                                          "runtime"))
        import carb
        self.carb = carb

        def kit_log():
            return str(self.kit_log_path) if self.kit_log_path.is_file() else carb.settings.get_settings().get("/log/file")
        self.watchdog = Watchdog(watchdog_s, run_dir, kit_log=kit_log)
        self.watchdog.start()
        with self.watchdog.phase("startup: stage load", startup_watchdog_s):
            self._load_stage(time_of_day, dyn)
        with self.watchdog.phase("startup: layer hashes", startup_watchdog_s):
            isaac_root = Path(os.environ.get("ISAAC_PATH", "/opt/IsaacSim")).resolve()
            self.deps = pins_mod.hash_dependencies(str(self.run_usda), P.roots(), allowed_extra=[run_dir, isaac_root])
            if self.deps["outside_pins"] or self.deps["unresolved"]:
                raise SessionError(f"layer check failed: outside {self.deps['outside_pins'][:5]} unresolved {self.deps['unresolved'][:5]}")
        if self.mode == "preview":
            self.sensors = {}                                     # no sensor data, by design (manifest: sensors_active [])
            self.rec_format = run_format([])                      # format 3, as before
            self.step_mode = "async"
        else:
            with self.watchdog.phase("startup: sensors", startup_watchdog_s):
                self._create_sensors()
        if self.mode == "record" and self.sensors:
            self.step_mode = "event" if self.rt.render_policy == "event_driven" else "sync"
        self.gate_cameras = bool(self.rt.gate_cameras and self.sensors and self.step_mode != "async")
        if self.sensors and os.environ.get("MYBOTS_RENDER_POLICY") == "sync":   # measurement only (event-driven gain):
            self.step_mode, self.gate_cameras = "sync", False                    # a full render every grid step; manifest
        # ---- control
        from mybots_runtime.vehicle.ackermann import AckermannController
        from mybots_runtime.vehicle.arbitration import CommandArbiter
        from mybots_runtime.vehicle.types import Limits
        from mybots_runtime.vehicle.wheel_torque import TorqueParams, WheelTorqueController
        self.limits = Limits(max_speed_mps=float(dyn["max_speed_mps"]), max_accel_mps2=float(dyn["max_accel_mps2"]),
                             max_steer_rad=math.radians(float(dyn["max_steer_deg"])),
                             max_steer_rate_rps=math.radians(float(dyn["max_steer_rate_dps"])),
                             brake_decel_mps2=float(dyn["max_decel_mps2"]), cmd_timeout_s=0.5)
        self.L, self.T, self.R = float(dyn["wheelbase_m"]), float(dyn["track_m"]), float(dyn["wheel_radius_m"])
        self.ctrl = AckermannController(self.L, self.T, self.R, self.limits)
        self.arb = CommandArbiter(self.limits.cmd_timeout_s, self.limits)
        keys = ("max_drive_torque_total_nm", "max_brake_torque_per_wheel_nm", "brake_balance_front",
                "hold_brake_torque_per_wheel_nm", "hold_speed_mps", "speed_kp_per_s", "speed_ki_per_s2")
        self.tq = WheelTorqueController(TorqueParams.from_dict(dict(mass_kg=dyn["mass_kg"], wheel_radius_m=self.R,
                                                                     **{k: dyn[k] for k in keys})))
        self._cmd = None
        self.tick = 0
        self.timing = dict(ticks=0, step_render_s=0.0, record_s=0.0)
        self._steptimes = open(run_dir / "step_times.jsonl", "w") if self.sensors else None   # not hashed (wall clock)
        s_ = self.carb.settings.get_settings()
        self.render_settings = {k: s_.get(k) for k in ("/rtx/hydra/supportMultiTickRate", "/rtx/rendering/perSensorTickTlas",
                                                       "/renderer/raytracingMotion/enabled", "/app/sensors/nv/lidar/outputBufferOnGPU",
                                                       "/rtx/rtxsensor/useHydraTimeAlways")} | getattr(self, "_loop_settings", {})
        self._prev_pose = None
        self.manifest = dict(
            schema=self.rec_format["run_schema"], format_version=self.rec_format["format_version"],
            studio=repo_state(),
            pins={k: {"tag": p.tag, "commit": p.commit, "checkout": str(p.checkout)} for k, p in P.pins.items()},
            pins_loaded=chk.loaded, isaac_sim=P.isaac_version, kit_args=self.kit_args,
            rig=dict(file=str(self.rig_path), sha256=hashlib.sha256(self.rig_path.read_bytes()).hexdigest(),
                     name=self.rig.name, issues=[f"{i.level} {i.code}: {i.message}" for i in issues],
                     mount_category_overrides=mount_category_overrides(self.rig, self.vehicle)),
            route_id=route_id, time_of_day=time_of_day, runtime_version=_runtime_version(),
            session_mode=self.mode, step_mode=self.step_mode, sensor_timing=dict(self.rt.manifest(), gate_cameras=self.gate_cameras,
                                                                              contract="GATES_V010 R5-contract"),
            sensor_verification=self._verification_manifest(), render_settings=self.render_settings,
            # v0.1.1: each lidar's scan type from its own profile config (OmniLidar prim omni:sensor:Core:scanType,
            # ROTARY / SOLID_STATE), for the ROS ring field
            lidar_scan_types={sid: (sn.writer.meta.get("rtx_prim") or {}).get("omni:sensor:Core:scanType")
                              for sid, sn in self.sensors.items() if sn.type == "lidar"}, viewport_render=self.viewport_render,
            viewport_render_reason=getattr(self, "viewport_render_reason", None),
            gpu_environment=dict(at_start=self.gpu_at_start),
            hardware=gpu_env_hardware(),
            studio_context=self.studio_context,
            kit_cache_at_start=getattr(self, "kit_cache_at_start", None),
            camera_lens_models={s.id: lens_of(s.profile.get("source", ""), s.profile.get("name", ""), self.profiles.isaac_version)
                                for s in self.rig.sensors if s.type == "camera" and s.enabled},
            sensor_assets=getattr(self, "sensor_assets", {}),
            cameras_with_profile_lens={sid: sn.writer.meta["intrinsics"].get("distortion") for sid, sn in self.sensors.items()
                                       if sn.type == "camera" and sn.writer.meta["intrinsics"].get("lens_model")},
            sensors_active=sorted(self.sensors) + (self.us.ids() if self.us else []),
            produces_sensor_data=bool(self.sensors) or bool(self.us),
            recording=dict(camera_encoding=self.camera_encoding, lossless=self.camera_encoding == "png",
                           **({"jpeg_quality": self.jpeg_quality} if self.camera_encoding == "jpeg" else {})), physics_hz=self.physics_hz, control_hz=self.control_hz,
            physics_dt_s=1.0 / self.physics_hz, substeps=self.substeps, vehicle_model="physx_vehicle",
            estimates_in_use=self.vehicle.estimates_in_use(),
            vehicle_simulation_exceptions=self.vehicle.simulation_exceptions.get("hidden_prims", []),
            # parts of NVIDIA's own sensor assets this run hides (data/sensor_simulation_exceptions.json; [] without an XT32)
            sensor_simulation_exceptions=sensor_manifest_exceptions({sid: sn.writer.meta for sid, sn in self.sensors.items()}),
            layers=self.deps, run_stage=str(self.run_usda),
            created_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()))
        if self.us:                                               # internal only: runs with an RTX Acoustic stream (format 4)
            self.manifest["ultrasonic"] = self.us.manifest()
        (run_dir / "rig.json").write_bytes(self.rig_path.read_bytes())
        self.log.write_manifest(**self.manifest)
        print(f"[session] open: campus {env.tag} vehicle {vpin.tag}; rig {self.rig.name}; "
              f"{self.physics_hz} Hz physics / {self.control_hz} Hz control", flush=True)

    def _load_stage(self, time_of_day, dyn):
        import omni.physx
        import omni.timeline
        import omni.usd
        from omni.physx.scripts.physicsUtils import PhysicsSchemaTools
        from pxr import PhysxSchema, UsdPhysics
        s = self.carb.settings.get_settings()
        s.set("/app/player/useFixedTimeStepping", True)
        s.set("/app/runLoops/main/rateLimitEnabled", False)
        s.set("/app/runLoops/main/rateLimitFrequency", self.grid_hz)
        # v0.1.1 audit: effective loop / multi-tick settings, recorded in manifest.render_settings (rewritten at close)
        self._loop_settings = ({k: s.get(k) for k in ("/app/player/useFixedTimeStepping", "/app/player/playSimulations",
                                                           "/app/runLoops/main/rateLimitEnabled", "/app/runLoops/main/rateLimitFrequency",
                                                           "/rtx/hydra/multiTickRateForcedFixedSimRate")})
        s.set("/rtx/post/aa/op", 0)                       # no temporal AA: a frame never blends previous frames
        s.set("/rtx/post/dlss/execMode", 0)
        if int(s.get("/app/settings/fabricDefaultStageFrameHistoryCount") or 0) < 3:    # annotators (OS lesson)
            s.set("/app/settings/fabricDefaultStageFrameHistoryCount", 3)
        ctx = omni.usd.get_context()
        ctx.open_stage(str(self.run_usda))
        while True:
            _, done, total = ctx.get_stage_loading_status()
            if done >= total and not ctx.get_stage_streaming_status():
                break
            self.app.update()
            self.watchdog.beat("stage loading")
        st = ctx.get_stage()
        st.SetEditTarget(st.GetRootLayer())
        world = st.GetPrimAtPath("/World")
        if world.GetVariantSets().HasVariantSet("timeOfDay"):
            world.GetVariantSets().GetVariantSet("timeOfDay").SetVariantSelection(time_of_day)
        scene = st.GetPrimAtPath("/World/PhysicsScene")
        PhysxSchema.PhysxSceneAPI.Apply(scene).CreateTimeStepsPerSecondAttr(self.physics_hz)
        vc = PhysxSchema.PhysxVehicleContextAPI.Apply(scene)
        vc.CreateUpdateModeAttr(PhysxSchema.Tokens.velocityChange)
        vc.CreateVerticalAxisAttr(PhysxSchema.Tokens.posZ)
        vc.CreateLongitudinalAxisAttr(PhysxSchema.Tokens.posX)
        from mybots_runtime.vehicle.physx_checks import vehicle_frame_problems
        probs = vehicle_frame_problems(st.GetPrimAtPath(f"{VEH}/base_link"))
        from mybots_runtime.vehicle.physx_checks import hidden_part_problems
        probs += hidden_part_problems(st.GetPrimAtPath(VEH), self.vehicle.simulation_exceptions)
        if probs:
            raise SessionError("vehicle asset check failed: " + "; ".join(probs))
        mu_tyre = float(dyn["tyre_static_friction"])            # the road governs: min(tyre, ground)
        mats = sorted((str(p.GetPath()), float(UsdPhysics.MaterialAPI(p).GetStaticFrictionAttr().Get() or 0.0))
                      for p in st.Traverse() if p.HasAPI(UsdPhysics.MaterialAPI) and not str(p.GetPath()).startswith(VEH))
        tbl = PhysxSchema.PhysxVehicleTireFrictionTable.Define(st, "/World/MyBotsTireFriction")
        tbl.CreateGroundMaterialsRel().SetTargets([m for m, _ in mats])
        tbl.CreateFrictionValuesAttr([min(mu_tyre, mu) for _, mu in mats])
        tbl.CreateDefaultFrictionValueAttr(min(mu_tyre, 0.7))
        for w in WHEEL_LINKS.values():
            st.GetPrimAtPath(f"{VEH}/base_link/{w}").GetRelationship("physxVehicleTire:frictionTable").SetTargets(["/World/MyBotsTireFriction"])
        PhysxSchema.PhysxContactReportAPI.Apply(st.GetPrimAtPath(f"{VEH}/base_link")).CreateThresholdAttr(0.0)
        st.GetRootLayer().Save()
        self.stage = st
        # The headless app's own viewport render is unused output: off by default for every mode (owner-approved
        # 2026-11-22; docs/SPEED_STUDY.md #5, -25 % step time, M4 suite 12/12). MYBOTS_VIEWPORT_RENDER=1 = study opt-out.
        # Preview: the viewport render feeds the PNG snapshots; with the frame stream (its own 640x360 render product)
        # the runtime sets MYBOTS_PREVIEW_VIEWPORT=0 and the viewport render stays off (2026-11-23).
        self.viewport_render = os.environ.get("MYBOTS_VIEWPORT_RENDER") == "1" or (
            self.mode == "preview" and os.environ.get("MYBOTS_PREVIEW_VIEWPORT", "1") != "0")
        # A rig without a camera has no camera render product. With the viewport render off too, the synchronous step
        # (rep.orchestrator.step) waits ~33 s per tick for a frame that never comes ("renderer failed to advance to the
        # scheduled frame"; v0.1.0 gate G1, 2026-11-24: lidar-only rigs ran at RTF 0.001). Such rigs keep the viewport
        # render on (RTF 0.20, as a camera rig). Rigs with a camera are unchanged.
        self.viewport_render_reason = "MYBOTS_VIEWPORT_RENDER=1" if os.environ.get("MYBOTS_VIEWPORT_RENDER") == "1" else (
            "preview" if self.viewport_render else None)
        has_camera = any(x.enabled and x.type == "camera" and x.profile.get("source") != "design_placeholder"
                         for x in self.rig.sensors)
        # Internal (v0.3.0 work, never in the product: rig/sensor_types.py THE INTERNAL SWITCH): the same for an RTX
        # Acoustic sensor (an RTX sensor that needs the render step; NOT CONFIRMED on the GPU that it would hang
        # without it - kept on as for lidars, the known-safe setting).
        if not self.viewport_render and self.mode != "preview" and not has_camera and \
                any(x.enabled and x.type in ("lidar",) + ACOUSTIC_TYPES for x in self.rig.sensors):
            self.viewport_render = True
            self.viewport_render_reason = "rig without a camera: the synchronous render step needs a render product"
        if self.mode == "preview":
            from pxr import UsdGeom
            cam = UsdGeom.Camera.Define(st, "/World/PreviewChaseCam")
            cam.CreateFocalLengthAttr(18.0); cam.CreateClippingRangeAttr((0.1, 2000.0))
            self._chase_op = UsdGeom.Xformable(cam).AddTransformOp()
            from omni.kit.viewport.utility import get_active_viewport
            get_active_viewport().camera_path = "/World/PreviewChaseCam"
        if not self.viewport_render:
            try:
                from omni.kit.viewport.utility import get_active_viewport
                vp = get_active_viewport()
                if vp is not None:
                    vp.updates_enabled = False
            except Exception as e:                                # noqa: BLE001
                print(f"[session] viewport disable failed: {e}", flush=True)
        self.phx = omni.physx.get_physx_interface()
        self.timeline = omni.timeline.get_timeline_interface()
        self.timeline.set_time_codes_per_second(self.grid_hz)
        self.timeline.set_target_framerate(self.grid_hz)
        self._nsteps = 0
        self._t_carry_ns = 0                                      # run time before the last R (RF-P1)
        self.us = None                                            # internal only: sim/ultrasonic_streams.UltrasonicStreams

        def _on_step(dt):
            self._nsteps += 1
        self._step_sub = self.phx.subscribe_physics_step_events(_on_step)
        self.contacts = {}

        def _on_contact(headers, data):
            for h in headers:
                k = (str(PhysicsSchemaTools.intToSdfPath(h.collider0)), str(PhysicsSchemaTools.intToSdfPath(h.collider1)))
                if k not in self.contacts:
                    self.contacts[k] = self.t_ns
        self._contact_sub = omni.physx.get_physx_simulation_interface().subscribe_contact_report_events(_on_contact)
        self.wheel_attr = {k: {n: st.GetPrimAtPath(f"{VEH}/base_link/{w}").GetAttribute(f"physxVehicleWheelController:{n}")
                               for n in ("driveTorque", "brakeTorque", "steerAngle")} for k, w in WHEEL_LINKS.items()}
        self._last_set = {}

    # ------------------------------------------------------------------ sensors
    def _create_sensors(self):
        import numpy as np
        import omni.replicator.core as rep
        import isaacsim.sensors.experimental.rtx as xr
        from pxr import Gf, UsdGeom
        from mybots_runtime import frames
        self.rep, self.xr, self.np = rep, xr, np
        self.sensors: Dict[str, _Sensor] = {}
        self.sensor_assets = self._require_cached_assets()        # offline cache only: a missing asset is an error
        # recording format: 3 for every run of the product; 4 only inside an internal-tool process with an RTX
        # Acoustic stream (D1 option A; rig/sensor_types.py THE INTERNAL SWITCH)
        self.rec_format = run_format([s.type for s in self.rig.sensors
                                      if s.enabled and s.profile.get("source") != "design_placeholder"])
        for s in self.rig.sensors:
            if not s.enabled or s.profile.get("source") == "design_placeholder":
                continue
            if s.type in ACOUSTIC_TYPES and _sensor_types.acoustic_internal():   # internal only: created below
                continue
            if s.type not in ("camera", "lidar"):
                ref = _sensor_types.refusal(s.type)
                raise SessionError(f"sensor {s.id}: " + (ref[1] if ref else f"type {s.type!r} has no runtime adapter"))
            m = self.vehicle.mounts[s.mount]
            mount_path = VEH + m.usd_path[len("/MyBots"):]
            if not self.stage.GetPrimAtPath(mount_path).IsValid():
                raise SessionError(f"mount prim {mount_path} not found")
            prof = self.profiles.get(s.profile["source"], s.type, s.profile["name"])
            rate = float(self.rt.sensors[s.id].rate_hz)
            ext = sensor_extrinsic(m.translation_m, m.quaternion_wxyz, s.type)
            t_local, q_local = frames.mount_local_pose(s)                  # relative to the mount prim: the mount itself
            prim_path = f"{mount_path}/{s.id}"
            if s.type == "camera":
                # one build path for the recording and the Studio preview (sim/camera_build.py, v0.2.0 preview fix)
                from mybots_runtime.sim import camera_build
                plan = camera_build.plan_camera(s, prof, self.profiles.isaac_version,
                                                (self.sensor_assets.get(s.id) or {}).get("path"))  # verified by _require_cached_assets
                camera_build.author_camera(self.stage, prim_path, plan, t_local, q_local, camera_build.clip_far_m(s))
                w, h = plan["width"], plan["height"]
                for _ in range(2):
                    self.app.update()
                rp = rep.create.render_product(prim_path, (int(w), int(h)))
                rgb = rep.AnnotatorRegistry.get_annotator("rgb"); rgb.attach([rp])
                reft = rep.AnnotatorRegistry.get_annotator("ReferenceTime"); reft.attach([rp])
                intr = camera_build.intrinsics_meta(plan)
                meta = dict(type="camera", profile=s.profile, rate_hz=rate, mount=s.mount, extrinsic=ext,
                            timing=self._sensor_timing_meta(s.id),
                            intrinsics=intr,
                            lens=lens_of(s.profile.get("source", ""), s.profile.get("name", ""), self.profiles.isaac_version),
                            image=dict(encoding="rgb8 PNG", convention="ROS optical frame: row 0 = top, +X right, +Y down, +Z forward"))
                handles = dict(rp=rp, rgb=rgb, reft=reft, tex=rp.hydra_texture)
            else:
                kw = dict(config=s.profile["name"], aux_output_level="EXTRA")
                if prof.raw.get("variant"):
                    kw.update(config=prof.raw.get("config"), variant=prof.raw["variant"])
                lid = xr.Lidar.create(prim_path, **kw)
                # round-5h fix: accumulateOutputs / auxOutputType on the actual OmniLidar prim (a child for SICK)
                from mybots_runtime.sensors import lidar_prim
                lidar_state = lidar_prim.configure(self.stage, prim_path, "EXTRA", accumulate=True)
                lidar_state["beam_origin"] = lidar_prim.place(self.stage, prim_path, t_local, q_local)
                # the XT32's own body mesh only (user decision 2026-12-25, section 5; None: nothing hidden), before the
                # sensor renders; recorded in meta.json rtx_prim and the manifest's sensor_simulation_exceptions
                lidar_state["own_body_hidden"] = lidar_prim.hide_own_body(self.stage, prim_path, s.profile,
                                                                          self.profiles.isaac_version)
                sensor = xr.LidarSensor(lid, annotators=["generic-model-output"] + list(self.lidar_extra_annotators))
                meta = dict(type="lidar", profile=s.profile, rate_hz=rate, mount=s.mount, extrinsic=ext,
                            timing=self._sensor_timing_meta(s.id), rtx_prim=lidar_state,
                            points=dict(dtype="float32", columns=["x", "y", "z", "intensity", "t_offset_ns", "channel"]
                                        + list(self.lidar_extra_columns),
                                        frame=ext["frame"],
                                        source="RTX generic-model-output (SPHERICAL az/el deg, range m) -> xyz",
                                        t_offset_ns="ns after the scan's t_ns (RTX point time - scan start)",
                                        channel="RTX channelId per point (the ROS 'ring'); -1 if RTX does not provide it"))
                handles = dict(lidar=lid, sensor=sensor, hfov_deg=prof.raw.get("hfov_deg") or 360.0)
            # the extrinsic recorded = the vehicle release mount pose (+ rig RPY/offset); cross-check the composed USD
            # sensor (for a lidar: the prim the beams start from), and refuse a wrong record (docs/LIDAR_ORIGIN.md)
            meta["extrinsic_usd_check"] = self._usd_extrinsic(prim_path, s.type)
            dt, dr = frames.pose_difference(ext, meta["extrinsic_usd_check"])
            if dt > 0.001 or dr > 0.1:
                raise SessionError(f"sensor {s.id}: recorded pose differs from the simulated sensor by {dt * 1000:.2f} mm / {dr:.3f} deg")
            self.sensors[s.id] = _Sensor(id=s.id, type=s.type, rate_hz=rate, every_ticks=1,
                                         mount_path=mount_path, prim_path=prim_path,
                                         writer=StreamWriter(self.run_dir, s.id, meta, camera_encoding=self.camera_encoding,
                                                             jpeg_quality=self.jpeg_quality,
                                                             format_version=self.rec_format["format_version"]),
                                         handles=handles)
        # Internal only (v0.3.0 work): NVIDIA RTX Acoustic streams, written in format 4 (sim/ultrasonic_streams.py).
        # In the product no rig reaches this (Rig.load, validation and runtime_refusals refuse the type), and
        # UltrasonicStreams.create refuses again unless the internal switch is on.
        if _sensor_types.acoustic_internal() and any(s.enabled and s.type in ACOUSTIC_TYPES for s in self.rig.sensors):
            from mybots_runtime.sim.ultrasonic_streams import UltrasonicStreams
            us = UltrasonicStreams(self.rig.sensors, self.vehicle, self.P.vehicle.data_dir,
                                   lambda usd: VEH + usd[len("/MyBots"):], self.run_dir, self.physics_hz,
                                   self.rec_format["format_version"])
            us.create(self.stage, self._checked_usd_extrinsic)
            self.us = us

    def _checked_usd_extrinsic(self, prim_path, typ, ext) -> dict:
        """Composed-USD pose of a sensor prim, refused if it is not the recorded design pose (as in _create_sensors)."""
        from mybots_runtime import frames
        got = self._usd_extrinsic(prim_path, typ)
        dt, dr = frames.pose_difference(ext, got)
        if dt > 0.001 or dr > 0.1:
            raise SessionError(f"{prim_path}: recorded pose differs from the simulated sensor by {dt * 1000:.2f} mm / {dr:.3f} deg")
        return got

    def _require_cached_assets(self) -> dict:
        """Every NVIDIA sensor asset this rig needs must be in the offline cache with its manifest hash (owner rule
        2026-11-23: launches use only the cache; a missing asset is a clear error, never a silent download). Lidars and
        radars are created from their profile USD; cameras only when they render their profile's own lens."""
        from mybots_runtime import asset_cache
        out = {}
        for s in self.rig.sensors:
            if not s.enabled or s.profile.get("source") != "isaac_rtx":
                continue
            if s.type in ACOUSTIC_TYPES:            # internal only; no USD asset: the Valeo file's sha256 is checked by load_attribute_set
                continue
            prof = self.profiles.get(s.profile["source"], s.type, s.profile["name"])
            needs = s.type != "camera" or renders_profile_lens("isaac_rtx", s.profile["name"], self.profiles.isaac_version)
            if needs and prof is not None and prof.raw.get("asset"):
                try:
                    out[s.id] = asset_cache.require(prof.raw["asset"], self.profiles.isaac_version, what=f"sensor {s.id}")
                except asset_cache.MissingAsset as e:
                    raise SessionError(str(e)) from None
        return out

    def _usd_extrinsic(self, prim_path, typ):
        """base_link -> sensor prim from the composed USD (vehicle placement independent), for the manifest cross-check."""
        from pxr import Gf, UsdGeom
        from mybots_runtime.sensors import lidar_prim
        prim = lidar_prim.omni_lidar_prim(self.stage, prim_path) if typ == "lidar" else self.stage.GetPrimAtPath(prim_path)
        xc = UsdGeom.XformCache(0)
        M = (lidar_prim.beam_matrix(xc, prim) if typ == "lidar" else xc.GetLocalToWorldTransform(prim)) * \
            xc.GetLocalToWorldTransform(self.stage.GetPrimAtPath(f"{VEH}/base_link")).GetInverse()
        t = M.ExtractTranslation()
        q = M.RemoveScaleShear().ExtractRotationQuat()
        from mybots_runtime import frames
        qq = (q.GetReal(), *q.GetImaginary())
        if typ == "camera":       # USD camera prim -> ROS optical: optical = usd_cam * (Q_MOUNT_TO_USD_CAMERA^-1 * Q_MOUNT_TO_ROS_OPTICAL)
            qq = frames.multiply(qq, frames.multiply(frames.conjugate(frames.Q_MOUNT_TO_USD_CAMERA), frames.Q_MOUNT_TO_ROS_OPTICAL))
        return dict(translation_m=[round(float(v), 6) for v in t], quaternion_wxyz=[round(float(v), 6) for v in frames.normalize(qq)])

    # ------------------------------------------------------------------ reset
    def reset(self, spawn="garage_exit_lane", settle_s=2.0):
        """Place the vehicle at a named spawn (campus data) or (x, y, yaw_deg); settle braked. Clears e-stop."""
        import numpy as np
        from pxr import Gf, UsdGeom
        if isinstance(spawn, str):
            sp = self.spawns[spawn]
            x, y, yaw_deg, z_hint = sp["xyz_m"][0], sp["xyz_m"][1], sp["yaw_deg"], float(sp["xyz_m"][2])
        else:
            x, y, yaw_deg = spawn[:3]
            z_hint = float(spawn[3]) if len(spawn) > 3 else 58.0
        # the run's first reset in a drive the app started (no step yet) is still its start-up (round 4, Q18): PhysX
        # starts with no beat until the settle loop; R and every later reset keep 300 s
        first = self.startup_limit_s and not self.tick
        with self.watchdog.phase("reset", max(300.0, self.startup_limit_s) if first else 300):
            playing = self.timeline.is_playing()
            again = playing and self.mode == "preview"        # R in a keyboard Preview drive (the run goes on)
            # RF-P1 (2026-12-27): after R the run goes on, so its clock and its contacts carry over. Before, t_ns
            # started again at 0 and the contacts were cleared: sim time, real-time factor, the collision check and
            # the live time were wrong after an R, and the times in poses.jsonl / events.jsonl went back. The run's
            # first reset and every record-mode reset start at t = 0 with no contacts, exactly as before.
            carry_ns = self.t_ns if again else 0
            carry_contacts = dict(self.contacts) if again else {}
            self.timeline.stop()
            if again:
                # R in a keyboard Preview drive (a reset while the timeline plays): the timeline applies a stop only
                # at the next frame (omni.timeline, docs/FRAME_INTEGRITY.md), which came after reset_simulation()
                # below, so PhysX dropped the car and never rebuilt it (getRigidBodyTransformation found nothing:
                # KeyError 'rotation' in _grid_pose; found 2026-12-27). Apply the stop now, so this reset runs like
                # the run's first one, where the timeline is still stopped. Record mode is left exactly as it was.
                self.timeline.commit()
            self.phx.start_simulation()
            sq = __import__("omni.physx", fromlist=["x"]).get_physx_scene_query_interface()

            def ground(px, py):
                hits = []

                def cb(h):
                    if not str(h.collision).startswith(VEH):
                        hits.append((h.distance, h.position[2]))
                    return True
                sq.raycast_all((px, py, z_hint + 1.5), (0.0, 0.0, -1.0), 200.0, cb)
                if not hits:
                    raise SessionError(f"no ground under ({px:.2f}, {py:.2f})")
                return min(hits)[1]
            yaw = math.radians(yaw_deg)
            fx, fy = math.cos(yaw), math.sin(yaw)
            zf, zr = ground(x + fx * self.L / 2, y + fy * self.L / 2), ground(x - fx * self.L / 2, y - fy * self.L / 2)
            zl, zrt = ground(x - fy * self.T / 2, y + fx * self.T / 2), ground(x + fy * self.T / 2, y - fx * self.T / 2)
            self.phx.reset_simulation()
            q = quat_from_ypr(yaw, -math.atan2(zf - zr, self.L), math.atan2(zl - zrt, self.T))
            xf = UsdGeom.Xformable(self.stage.GetPrimAtPath(VEH))
            ops = {op.GetOpName(): op for op in xf.GetOrderedXformOps()}
            ops["xformOp:translate"].Set(Gf.Vec3d(x, y, (zf + zr) / 2 + 0.01))
            ops["xformOp:orient"].Set(Gf.Quatd(q[0], Gf.Vec3d(*q[1:])))
            self.ctrl.reset(); self.arb.reset(); self.tq.reset()
            self._estopped = False
            self._nsteps = 0
            self._t_carry_ns = carry_ns                        # t_ns goes on from here (0 at a first reset)
            self.timeline.play()
            for s_ in self.sensors.values():                      # settle with every render product on
                self._set_enabled(s_, True)
            dbg = os.environ.get("MYBOTS_DEBUG_CLOCK")
            if dbg:
                print(f"[clock] after play: nsteps {self._nsteps} timeline {self.timeline.get_current_time():.6f}", flush=True)
            for i_ in range(int(settle_s * self.grid_hz)):
                self._apply(brake=True, steer=0.0, v_ref=0.0)
                if self.mode == "preview":                        # no Replicator in preview (no sensors)
                    self.app.update()
                else:
                    self.rep.orchestrator.step(rt_subframes=1, pause_timeline=False)
                if i_ == 0 and self._nsteps % self.substeps_grid:
                    self._align_grid_phase()
                if dbg and (i_ < 4 or i_ == int(settle_s * self.grid_hz) - 1):
                    print(f"[clock] settle {i_}: nsteps {self._nsteps} timeline {self.timeline.get_current_time():.6f}", flush=True)
                self.watchdog.beat("settle")
            self.contacts.clear()                              # contacts while settling do not count
            self.contacts.update(carry_contacts)               # the run's own contacts before an R stay
        self._prev_pose = None
        self._pose_hist = []
        for s_ in self.sensors.values():                          # sensor clocks start at the reset (t = 0)
            if s_.type == "lidar":
                from mybots_runtime.sensors.scan_assembly import ScanAssembler
                s_.asm = ScanAssembler(s_.rate_hz)
            if s_.type == "camera":
                s_.sched = timing_mod.CameraSchedule(s_.rate_hz, self.grid_hz, self.t_ns)   # k / rate after the reset
                if self.gate_cameras:
                    self._set_enabled(s_, False)
        if self.us:                                               # ultrasonic recording starts with the sensor clocks
            self.us.start()
        self.spawn = dict(name=spawn if isinstance(spawn, str) else None, xy=[x, y], yaw_deg=yaw_deg)
        # poses.jsonl (ROS 2 review 2026-11-26): the scene pose at run start (t0, before any sensor event) and at every
        # render-grid step, flushed per line, so tf exists at every scan start and interpolates between rendered scenes
        if getattr(self, "_poses_f", None) is None:
            self._poses_f = open(self.run_dir / "poses.jsonl", "a")
        pose0 = self._grid_pose()
        self._write_pose(self.t_ns, pose0, "t0")
        # v0.1.1 fix: scan 0 starts at t0, so the t0 pose seeds the pose history (pose_map and scene_poses of scan 0
        # used the first grid-step pose before, 1.23 mm off on the 30 Hz grid; found by the ROS 2 adapter)
        self._pose_hist = [(self.t_ns, pose0)]
        return self.observe()

    def _write_pose(self, t_ns: int, pose, kind: str = "grid"):
        self._poses_f.write(json.dumps(dict(t_ns=int(t_ns), pose_map=[round(float(v), 7) for v in pose], kind=kind),
                                       separators=(",", ":")) + "\n")
        if os.environ.get("MYBOTS_FLUSH_INDEX", "1") != "0":
            self._poses_f.flush()

    def wheel_row(self) -> list:
        """Steer angle (deg, + = left) and suspension travel from rest (m, + = compression) of fl, fr, rl, rr.
        Test tooling (run_route --wheel-log): not part of the recording format."""
        import omni.physx.bindings._physx as px
        rest, out = float(self.dyn["suspension_travel_m"]) / 2, []
        for k in ("fl", "fr", "rl", "rr"):
            w = self.phx.get_wheel_state(f"{VEH}/base_link/{WHEEL_LINKS[k]}")
            out += [math.degrees(float(self.wheel_attr[k]["steerAngle"].Get() or 0.0)), float(w[px.VEHICLE_WHEEL_STATE_SUSPENSION_JOUNCE]) - rest]
        return out

    # ------------------------------------------------------------------ control API
    def command(self, steer_rad: float, speed_mps: Optional[float] = None, accel_mps2: Optional[float] = None, source="api"):
        """Bicycle steer angle (+ left) and a speed target, or an acceleration (integrated into the speed target)."""
        from mybots_runtime.vehicle.types import DriveCommand
        if speed_mps is None:
            base = self._cmd.speed_mps if self._cmd else 0.0
            speed_mps = base + float(accel_mps2 or 0.0) / self.control_hz
        self._cmd = DriveCommand(float(speed_mps), float(steer_rad), False)
        self.arb.update(source, self.t_sim, self._cmd)

    def estop(self):
        """Latched until reset: brake at the vehicle's emergency deceleration to standstill, then hold."""
        self.arb.estop()
        self._estopped = True

    @property
    def t_ns(self) -> int:
        return getattr(self, "_t_carry_ns", 0) + int(round(self._nsteps * self.dt_ns_phys))

    @property
    def t_sim(self) -> float:
        return getattr(self, "_t_carry_ns", 0) / 1e9 + self._nsteps / self.physics_hz

    def _apply(self, brake: bool, steer: float, v_ref: float, emergency=False):
        from mybots_runtime.vehicle.types import DriveCommand
        dt = 1.0 / self.control_hz
        jt = self.ctrl.compute(DriveCommand(v_ref, steer, brake), dt)
        v = self._speed()
        decel = float(self.dyn["emergency_decel_mps2"] if emergency else self.dyn["max_decel_mps2"])
        drive, brk = self.tq.compute(self.ctrl.speed_ref, v, brake, decel, dt)
        steer_w = {"fl": jt.steer_pos["fl"], "fr": jt.steer_pos["fr"], "rl": 0.0, "rr": 0.0}
        for k, a in self.wheel_attr.items():
            for n, val in (("driveTorque", drive[k]), ("brakeTorque", brk[k]), ("steerAngle", steer_w[k])):
                val = float(val)
                if self._last_set.get((k, n)) != val:
                    a[n].Set(val)
                    self._last_set[(k, n)] = val
        self._applied = dict(steer_fl=jt.steer_pos["fl"], steer_fr=jt.steer_pos["fr"], speed_ref=self.ctrl.speed_ref,
                             drive_nm=drive, brake_nm=brk)

    def step(self) -> Observation:
        """Advance one control period; record due sensor frames; return the observation."""
        eff = self.arb.current(self.t_sim)
        if self._estopped or eff.estopped:
            self._apply(brake=True, steer=0.0, v_ref=0.0, emergency=True)
        else:
            self._apply(brake=eff.cmd.brake, steer=eff.cmd.steer_rad, v_ref=eff.cmd.speed_mps)
        if self.mode == "preview" and self._prev_pose is not None:
            self._update_chase(self._prev_pose[1])
        n0 = self._nsteps
        t0 = time.perf_counter()
        rec_s = 0.0
        for _j in range(self.grid_steps_per_tick):
            t_step0 = time.perf_counter()
            n1 = self._nsteps
            t_next = int(round((n1 + self.substeps_grid) * self.dt_ns_phys))
            due = [sn for sn in self.sensors.values() if sn.type == "camera" and sn.sched.is_due(t_next)]
            if self.gate_cameras:
                for sn in self.sensors.values():
                    if sn.type == "camera":
                        self._set_enabled(sn, sn in due)
            if self.step_mode == "async" or (self.step_mode == "event" and not due):
                self.app.update()                                 # nothing to render on this grid step
            else:
                self.rep.orchestrator.step(rt_subframes=1, pause_timeline=False)
            if self._nsteps - n1 != self.substeps_grid:
                raise SessionError(f"tick {self.tick + 1}: {self._nsteps - n1} physics steps in a grid step, expected {self.substeps_grid}")
            if getattr(self, "wheel_log", None) is not None:
                self.wheel_log.append(self.wheel_row())
            pose = self._grid_pose()
            self._write_pose(self.t_ns, pose)
            if self.sensors or self.us:
                tr = time.perf_counter()
                self._pose_hist.append((self.t_ns, pose))
                del self._pose_hist[:-max(8, int(0.6 * self.grid_hz))]      # >= 0.6 s of grid poses (scans <= 0.33 s)
                self._record_grid(self.t_ns, pose, due)
                if self.us:
                    self.us.on_grid_step(self.t_ns, self._pose_at_time)
                rec_s += time.perf_counter() - tr
            self.timing["grid_steps"] = self.timing.get("grid_steps", 0) + 1
            if self._steptimes is not None:                            # wall-clock per grid step (round 5h, item 3)
                self._steptimes.write(f'{{"t_ns":{self.t_ns},"wall_ms":{(time.perf_counter() - t_step0) * 1e3:.2f}}}\n')
            self.watchdog.beat(f"grid step {self.timing['grid_steps']}")
        t1 = time.perf_counter()
        self.timing["step_render_s"] += t1 - t0 - rec_s
        self.timing["record_s"] += rec_s
        self.tick += 1
        if self._nsteps - n0 != self.substeps:
            raise SessionError(f"tick {self.tick}: {self._nsteps - n0} physics steps, expected {self.substeps}")
        obs = self.observe()
        self._prev_pose = (obs.t_ns, obs.pose_map)
        self.timing["ticks"] += 1
        row = dict(t_ns=obs.t_ns, cmd_steer=round(eff.cmd.steer_rad, 6), cmd_speed=round(eff.cmd.speed_mps, 6),
                   stale=eff.stale, estop=obs.estopped, x=round(obs.pose_map[0], 6), y=round(obs.pose_map[1], 6),
                   z=round(obs.pose_map[2], 6), yaw=round(obs.yaw, 7), v=round(obs.twist["v_long_mps"], 6),
                   yaw_rate=round(obs.twist["yaw_rate_rps"], 6), speed_ref=round(self._applied["speed_ref"], 6),
                   steer_fl=round(self._applied["steer_fl"], 6), steer_fr=round(self._applied["steer_fr"], 6),
                   wheels={k: [round(w["steer_rad"], 6), round(w["omega_rps"], 5), int(w["on_ground"])] for k, w in obs.wheels.items()},
                   drive_nm={k: round(v, 3) for k, v in self._applied["drive_nm"].items()},
                   brake_nm={k: round(v, 3) for k, v in self._applied["brake_nm"].items()})
        self.log.event(row)
        self.watchdog.beat(f"tick {self.tick}")
        if os.environ.get("MYBOTS_TEST_STALL_AT_TICK") and self.tick == int(os.environ["MYBOTS_TEST_STALL_AT_TICK"]):
            time.sleep(10 ** 6)                                  # watchdog test hook: simulate a hung renderer
        if os.environ.get("MYBOTS_TEST_NATIVE_STALL_AT_TICK") and self.tick == int(os.environ["MYBOTS_TEST_NATIVE_STALL_AT_TICK"]):
            import ctypes
            ctypes.PyDLL(None).sleep(10 ** 6)                    # test hook: a native hang holding the GIL
        return obs

    def _update_chase(self, pose):
        """Preview drive: chase camera 7 m behind, 3 m above base_link, looking 4 m ahead (yaw only)."""
        from pxr import Gf
        yaw = ypr_from_quat(pose[3:])[0]
        f = Gf.Vec3d(math.cos(yaw), math.sin(yaw), 0.0)
        p = Gf.Vec3d(*pose[:3])
        view = Gf.Matrix4d().SetLookAt(p - 7.0 * f + Gf.Vec3d(0, 0, 3.0), p + 4.0 * f + Gf.Vec3d(0, 0, 0.8), Gf.Vec3d(0, 0, 1))
        self._chase_op.Set(view.GetInverse())

    def start_preview_stream(self, path, width: int = 640, height: int = 360):
        """Preview drive only: a render product on the chase camera, streamed every tick to `path` (shared memory,
        mybots_runtime.preview_stream). Not sensor data, not recorded; the recording path is untouched."""
        if self.mode != "preview":
            raise SessionError("the preview stream exists only in Preview drive")
        import omni.replicator.core as rep
        from mybots_runtime.preview_stream import FrameStreamWriter
        self._pv_rp = rep.create.render_product("/World/PreviewChaseCam", (int(width), int(height)))
        self._pv_rgb = rep.AnnotatorRegistry.get_annotator("rgb")
        self._pv_rgb.attach([self._pv_rp])
        self._pv_writer = FrameStreamWriter(path, width, height)
        self._pv_size = (int(width), int(height))

    def write_preview_frame(self, t_ns: int) -> bool:
        w = getattr(self, "_pv_writer", None)
        if w is None:
            return False
        import numpy as np
        a = np.asarray(self._pv_rgb.get_data())
        if a.ndim != 3 or a.shape[0] != self._pv_size[1] or a.shape[1] != self._pv_size[0]:
            return False                                          # the first frames can be empty
        w.write(a, t_ns)
        return True

    def snapshot_viewport(self, path):
        """Preview drive: save the chase-camera viewport image (a preview picture, NOT sensor data)."""
        from omni.kit.viewport.utility import capture_viewport_to_file, get_active_viewport
        capture_viewport_to_file(get_active_viewport(), str(path))

    def observe(self) -> Observation:
        from omni.physx.bindings import _physx as px
        tr = self.phx.get_rigidbody_transformation(f"{VEH}/base_link")
        x, y, z, w = [float(v) for v in tr["rotation"]]
        p = [float(v) for v in tr["position"]]
        q = (w, x, y, z)
        yaw = ypr_from_quat(q)[0]
        yaw_rate = 0.0
        if getattr(self, "_prev_yaw", None) is not None and self.tick:
            dy = (yaw - self._prev_yaw + math.pi) % (2 * math.pi) - math.pi
            yaw_rate = dy * self.control_hz
        self._prev_yaw = yaw
        wheels = {}
        for k, wl in WHEEL_LINKS.items():
            stt = self.phx.get_wheel_state(f"{VEH}/base_link/{wl}")
            wheels[k] = dict(steer_rad=float(stt[px.VEHICLE_WHEEL_STATE_STEER_ANGLE]),
                             omega_rps=float(stt[px.VEHICLE_WHEEL_STATE_ROTATION_SPEED]),
                             on_ground=bool(stt[px.VEHICLE_WHEEL_STATE_IS_ON_GROUND]))
        return Observation(t_ns=self.t_ns, t_sim=self.t_sim, pose_map=tuple(p) + q, yaw=yaw,
                           twist=dict(v_long_mps=self._speed(), yaw_rate_rps=yaw_rate), wheels=wheels,
                           estopped=bool(getattr(self, "_estopped", False)))

    def _speed(self) -> float:
        if self._nsteps == 0:                                 # before the first physics step after play
            return 0.0
        return float(self.phx.compute_vehicle_velocity(f"{VEH}/base_link", (1.0, 0.0, 0.0)))

    def _pose_at(self, t_ns: int, obs: Observation):
        """base_link pose at sim time t_ns (between the previous tick and this one): linear position, nlerp rotation."""
        prev = self._prev_pose
        if prev is None or not prev[0] <= t_ns <= obs.t_ns or obs.t_ns == prev[0]:
            return obs.pose_map
        f = (t_ns - prev[0]) / (obs.t_ns - prev[0])
        a, b = prev[1], obs.pose_map
        qa, qb = a[3:], b[3:]
        if sum(x * y for x, y in zip(qa, qb)) < 0:
            qb = tuple(-v for v in qb)
        q = [x + f * (y - x) for x, y in zip(qa, qb)]
        n = math.sqrt(sum(v * v for v in q))
        return tuple(x + f * (y - x) for x, y in zip(a[:3], b[:3])) + tuple(v / n for v in q)

    def _align_grid_phase(self):
        """Kit's first update after play() runs only a few physics steps (measured: 2 of 20 at 600 Hz / 30 Hz), which
        would put every later render instant off the 1/G grid that RTX lidar scan boundaries lie on (k x period from
        t = 0). One update with a shorter frame completes the grid step."""
        missing = self.substeps_grid - self._nsteps % self.substeps_grid
        hz = self.physics_hz / missing
        self.timeline.set_target_framerate(hz)
        self.timeline.set_time_codes_per_second(hz)
        self.rep.orchestrator.step(rt_subframes=1, pause_timeline=False) if self.mode != "preview" else self.app.update()
        self.timeline.set_time_codes_per_second(self.grid_hz)
        self.timeline.set_target_framerate(self.grid_hz)
        if self._nsteps % self.substeps_grid:
            raise SessionError(f"grid phase alignment failed: {self._nsteps} physics steps after play")

    # ------------------------------------------------------------------ any-rate recording helpers
    def _set_enabled(self, sn, want: bool):
        """Camera render product updates on / off (never for lidars: re-enabling re-initialises the RTX lidar)."""
        if sn.type != "camera" or sn.enabled == want:
            return
        sn.handles["tex"].set_updates_enabled(want)
        sn.enabled = want
        self.timing["camera_toggles"] = self.timing.get("camera_toggles", 0) + 1

    def _grid_pose(self):
        tr = self.phx.get_rigidbody_transformation(f"{VEH}/base_link")
        x, y, z, w = [float(v) for v in tr["rotation"]]
        return tuple(float(v) for v in tr["position"]) + (w, x, y, z)

    def _pose_at_time(self, t_ns: float):
        from mybots_runtime.sensors.deskew import _pose_lookup
        if len(self._pose_hist) < 2:
            return self._pose_hist[-1][1]
        return tuple(float(v) for v in _pose_lookup(self._pose_hist)([t_ns])[0])

    def _sensor_timing_meta(self, sid: str) -> dict:
        st = self.rt.sensors[sid]
        return dict(rate_hz=st.rate_hz, grid_hz=self.grid_hz, physics_hz=self.physics_hz, on_grid=st.on_grid,
                    max_offset_ns=st.max_offset_ns, chunked=st.chunked,
                    stamp=("capture time on the render grid (k / rate after the reset; t_offset_from_grid_ns = grid - nominal)"
                           if st.type == "camera" else "RTX scan start (first point); rtx_scan_end_ns; per-point t_offset_ns"),
                    deskew_mapping=deskew_mapping_text(self.rec_format["format_version"]))

    def _verification_manifest(self) -> dict:
        """Per-sensor profile verification status at run time (ROS 2 review 2026-11-26) + the table version."""
        from mybots_runtime import profile_verification as PV
        tab = PV.table_info()
        out = dict(table=tab, sensors={})
        for s in self.rig.sensors:
            if not s.enabled:
                continue
            v = PV.status(s.profile.get("source", ""), s.profile.get("name", ""), s.type)
            out["sensors"][s.id] = dict(profile=s.profile.get("name"), **v)
        return out

    def _record_grid(self, t_ns: int, pose, due):
        np, xr = self.np, self.xr
        for s in due:                                              # cameras whose capture instant is this grid step
            off = s.sched.due(t_ns)
            r = s.handles["reft"].get_data()
            ref_ns = int(r["referenceTimeNumerator"]) * 1_000_000_000 // max(int(r["referenceTimeDenominator"]), 1)
            img = np.asarray(s.handles["rgb"].get_data())
            if img.size == 0:
                raise SessionError(f"{s.id}: no image at {t_ns} ns")
            s.writer.write_image(t_ns, img, pose, ref_ns=ref_ns, tick=self.tick, t_offset_from_grid_ns=int(off),
                                 k=s.sched.k - 1)
        for s in self.sensors.values():
            if s.type != "lidar":
                continue
            data, _ = s.handles["sensor"].get_data("generic-model-output")
            if data is None:
                continue
            gm = xr.parse_generic_model_output_data(data)
            n = int(gm.numElements)
            kw = {}
            if n:
                kw["xyz"] = lidar_spherical_to_xyz(np.asarray(gm.x[:n]), np.asarray(gm.y[:n]), np.asarray(gm.z[:n]))
                kw["intensity"] = np.asarray(gm.scalar[:n], np.float32) if len(getattr(gm, "scalar", [])) >= n else None
                for key, attr in (("toff", "timeOffsetNs"), ("channel", "channelId")):
                    try:
                        v = np.asarray(getattr(gm, attr)[:n])
                        kw[key] = v if len(v) == n else None
                    except Exception:                               # noqa: BLE001
                        kw[key] = None
                if self.lidar_extra_columns:                        # subclass columns (room: matId, obj; D5)
                    kw["extra"] = self._lidar_extra_columns(s, gm, n)
            scans = s.asm.feed(n, int(gm.frameStart.timestampNs), int(gm.frameEnd.timestampNs), bool(gm.scanComplete),
                               frame_id=int(gm.frameId), read_t_ns=t_ns, ts_ns=int(getattr(gm, "timestampNs", 0) or 0), **kw)
            gm = data = None                                        # release the frame buffer views
            for sc in scans:
                self._write_scan(s, sc, t_ns)

    def _lidar_extra_columns(self, s, gm, n: int) -> dict:
        """{column name: (n,) values} for lidar_extra_columns, read from this GMO frame (subclass hook; never called
        when lidar_extra_columns is empty)."""
        return {}

    def _write_scan(self, s, sc: dict, t_ns: int):
        a, b = sc["t_ns"], sc["end_ns"]
        step = 1e9 / self.grid_hz
        az_share, collapsed = collapsed_flag(sc["xyz"], s.handles.get("hfov_deg"))
        from mybots_runtime.sensors.scan_assembly import scan_pose_and_scene
        pose_a, scene = scan_pose_and_scene(self._pose_hist, a, b, step)
        s.writer.write_points(a, sc["points"], pose_a, rtx_scan_start_ns=a, rtx_scan_end_ns=b,
                              scan_period_ns=int(b - a), chunks=sc["chunks"],
                              duplicates_removed=sc["duplicates_removed"],
                              incomplete=sc["incomplete"], coverage_gap_ns=sc["coverage_gap_ns"],
                              scene_poses=scene,
                              azimuth_max_slice_share=az_share, collapsed=collapsed, delivered_t_ns=int(t_ns), tick=self.tick)

    # ------------------------------------------------------------------ close
    def close(self, summary: Optional[dict] = None) -> dict:
        """Release sensors in order (annotators -> render products -> lidar sensor objects, before any new sensor or
        stage teardown: the in-process lidar lesson), stop the timeline, finish the manifest."""
        streams = {}
        if getattr(self, "_poses_f", None) is not None:
            self._poses_f.close()
            self._poses_f = None
        if getattr(self, "_steptimes", None) is not None:
            self._steptimes.close()
            self._steptimes = None
        for s in list(self.sensors.values()):
            streams[s.id] = s.writer.close()
            for key in ("rgb", "reft"):
                a = s.handles.get(key)
                if a is not None:
                    try:
                        a.detach()
                    except Exception:
                        pass
            rp = s.handles.get("rp")
            if rp is not None:
                try:
                    rp.destroy()
                except Exception:
                    pass
            s.handles.clear()                                    # LidarSensor / Lidar objects released here
        self.sensors.clear()
        if getattr(self, "us", None):
            streams.update(self.us.close())
            self.manifest.setdefault("ultrasonic", {})["release_errors"] = list(self.us.release_errors)
            self.us = None
        try:
            self.timeline.stop()
        except Exception:
            pass
        self._step_sub = self._contact_sub = None
        from mybots_runtime import gpu_env
        self.manifest["gpu_environment"] = dict(self.manifest.get("gpu_environment", {}), during=self.gpu_sampler.stop(),
                                                at_end=gpu_env.snapshot(self.studio_context))
        self.manifest["rtx_anomalies"] = {sid: {k: st["anomalies"][k] for k in ("scans", "expected_scans", "thinned", "collapsed", "skipped",
                                                                          "severely_thinned", "incomplete")}
                                          | {"bad_gaps": len(st["anomalies"]["bad_gaps"])}
                                          for sid, st in streams.items() if "anomalies" in st}
        self.manifest.update(streams=streams, timing={k: round(v, 3) if isinstance(v, float) else v for k, v in self.timing.items()}, contacts=[dict(t_ns=t, a=a, b=b) for (a, b), t in sorted(self.contacts.items(), key=lambda kv: kv[1])],
                             events_sha256=None)
        self.log.close(summary)
        self.manifest["events_sha256"] = self.log.events_sha256()
        self.log.write_manifest(**self.manifest)
        self.watchdog.stop()
        return self.manifest


def deskew_mapping_text(format_version: int) -> str:
    """meta.json timing.deskew_mapping. Format 3: the text as before (byte-identical); format 4 (lidar content = format
    3, D1 option A) names its own version."""
    if format_version == 3:
        return ("point_time (motion BVH: each beam is cast from the sensor pose at its firing time; "
                "mybots_runtime.sensors.deskew, format_version 3)")
    if format_version == 4:
        return ("point_time (motion BVH: each beam is cast from the sensor pose at its firing time; "
                "mybots_runtime.sensors.deskew, format_version 4, de-skewed as format_version 3)")
    raise ValueError(f"no de-skew mapping text for format {format_version!r}")


def width_default():
    return 960
