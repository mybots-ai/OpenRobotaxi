"""Kit side of the calibration-room runner (plan section 13 (a)-(c)). NOT RUN YET: first run = GPU job C8.

RoomSession is the runtime Session (packages/mybots_runtime/mybots_runtime/sim/session.py, S's recorder) with the
room's additions. Taken unchanged from the Session: Kit start with kit_isolation (profile "runtime"; no upload, isolated
Kit root, offline asset cache), the run stage (pinned campus entry + OR68 physics entry), pins check, rig validation,
layer hashes and the leak check, the runtime vehicle setup (PhysX vehicle context + tyre friction table,
session.py:334-353, the item plan section 13 (c) asks for), NVIDIA camera and lidar sensors on their design mounts and
their recording (sensors/<id>/, format 3, every frame stamped t_ns = physics step x 1/600 s), poses.jsonl, manifest.json.

Added here (each before play unless said otherwise):
- the v0.6.6 room content check on the composed stage (room_inputs.check_room_stage; refuses, never re-authors the
  campus' turntable or drive) and the drive damping read back (D14);
- D21: usd_authoring.disable_sticky_tire on the chassis (our root layer only), composed values read back before play
  and at the end;
- the chassis-to-deck FixedJoint, authored disabled (route b, C2), frames and enable after the settle;
- deck and chassis mass / inertia as PhysX computes them (kit_stage.query_rigid_body_mass, D17), timeline stopped;
  the deck's density per collider with its source (usd_authoring.density_readback, D17 "density recorded", C8 F4);
- with --ultrasonic: Agent U's NVIDIA heads on all 8 OR68 ultrasonic design mounts (identity local pose):
  Physics Raycast (nv_ultrasonic_raycast.create_prims, reportHitPrimPaths true, read every 60th physics step = P4) and
  RTX Acoustic (nv_ultrasonic_acoustic.create_prims with the approved Valeo_USV_222 set); the composed pose of every
  head prim is checked against mounts.json like the session's camera / lidar check (1 mm, 0.1 deg, session.py:470-472);
  the authored rayDirections and reportHitPrimPaths are read back into each stream's meta.json (C30, C37);
- a physics-step subscription that reads, EVERY physics step, PhysX's own deck orientation (kit_stage.physx_orientation,
  the approved read-back fix), the deck's PhysX angular velocity about z as C2 read it (kit_stage.angular_velocity_z,
  USD physics:angularVelocity written back with /physics/updateVelocitiesToUsd; not judged, C8 F5) and the chassis
  rigid-body pose, feeds the Raycast reader, and calls the runner's
  per-step hook (360 deg cut and STOP check at the step they happen);
- per render-grid step (hooked on Session._write_pose, kind "grid"): Acoustic frames (one row per distinct NVIDIA frame)
  and, on control ticks, S's 30 Hz turntable track (P5) through S's calibration_record.TurntableTrack;
- D5 (user decision 2026-12-17): lidar matId and objId per return with the campus objId / matid_run.py method
  (lidar_objid.py): the Kit launch argument --/rtx-transient/stableIds/enabled=true of this process
  (Session.extra_kit_args; no global Kit config, kit_isolation unchanged), NVIDIA's stable-id-map annotator on every
  lidar (Session.lidar_extra_annotators), two extra point columns "matId" and "obj" (Session.lidar_extra_columns,
  filled by _lidar_extra_columns), and sensors/<id>/<id>_objects.json per lidar written in room_close with the
  non-visual material(s) bound to each object (usd_authoring.nonvisual_bindings); NOT CONFIRMED until the C8 re-run
  (no Kit run of this code);
- room_close: manifest.json "calibration" = S's calibration_record.manifest_block (room release, turntable settings
  each {value, source}, result_sha256 None until runner.main copies result.json with S's copy_result) plus C's "room"
  block. The ultrasonic heads are written to room files (room_record.py): S's format-4 ultrasonic writer exists
  (sensors/us_record.py) but S's ultrasonic rig types are REFUSED, so the Session does not create those streams.
NOT CONFIRMED until C8 (no Kit run of this file): that a drive target written from inside the physics-step callback
acts on the next physics step (the runner records the step it was written at; C8 shows the first step with braking);
that vehicleEnabled / jointEnabled / joint frames written while the timeline plays act as in C2's physx step mode;
that observe() works on a disabled vehicle (guarded below); Raycast and Acoustic inside the Session's render loop.
"""
from __future__ import annotations

import math
import os
import time
from pathlib import Path

import kit_stage as K
import lidar_objid as LO
import room_inputs as RI
import room_record as RR
import usd_authoring as U
from mybots_runtime.sim.session import VEH, Observation, Session, SessionError

JOINT = "/World/CalibrationHall/Chassis_To_Deck"
# T3 (user order 2026-12-17, verbatim: "Use the same setting in C8 and in every judged room run, and record it in each
# run's preflight."): every room run (rehearsal and judged) sets this one value at load (_velocities_to_usd); a read-back
# that differs refuses the run. omni.physx-110.3.2 bindings/_physx.pyi:33, :4164 (SETTING_UPDATE_VELOCITIES_TO_USD).
VELOCITIES_TO_USD_KEY = "/physics/updateVelocitiesToUsd"
VELOCITIES_TO_USD_VALUE = True
CHASSIS = f"{VEH}/base_link"


def _quat_dot(a, b) -> float:
    return abs(sum(x * y for x, y in zip(a, b)))


class RoomSession(Session):
    # D5 (user decision 2026-12-17): lidar matId + objId per return with the campus / matid_run.py method
    # (lidar_objid.py): the Kit launch argument of THIS process (no global Kit config), NVIDIA's stable-id-map annotator
    # on every lidar, two extra point columns; the objects table per lidar is written in room_close
    extra_kit_args = (LO.LAUNCH_ARG,)
    lidar_extra_annotators = (LO.ANNOTATOR,)
    lidar_extra_columns = LO.COLUMNS

    @classmethod
    def open_room(cls, rig, run_dir, compat, damping: float, ultrasonic=(), physics_hz: int = 600,
                  watchdog_s: float = 60.0, startup_watchdog_s: float = 600.0) -> "RoomSession":
        """As Session.open (session.py:99-112, mode "record", PNG, day), with the room configuration set before _open
        so that _load_stage can apply it before play."""
        ultrasonic = RI.ultrasonic_option(",".join(ultrasonic))   # the one refusal rule, also for a direct call (review
        #                                                           2026-12-22): Raycast always, Acoustic outside the internal entry
        s = cls()
        s.camera_encoding, s.jpeg_quality, s.mode = "png", 90, "record"
        s.step_mode = os.environ.get("MYBOTS_STEP_MODE", "sync")
        s.room = dict(damping=float(damping), ultrasonic=tuple(ultrasonic), errors=[])
        s._room_n, s._room_hook, s._room_error = 0, None, None
        s._hook_wall_s, s._hook_calls = 0.0, 0
        s._step_mismatch = 0
        s._lidar_objs = {}                                 # lidar id -> lidar_objid.RunObjects (D5)
        try:
            s._open(rig, Path(run_dir), compat, "day", physics_hz, 30, watchdog_s, startup_watchdog_s, None)
        except BaseException as e:
            # Kit may already run (SimulationApp starts before the stage load and the room check): hand the partly
            # opened session to the caller, so that it can close Kit with the run's exit code (C8, 2026-12-17: a
            # refused room exited 0 because nobody closed the app with exit code 1)
            e.partial_session = s
            raise
        return s

    # ------------------------------------------------------------------ load (before play)
    def _load_stage(self, time_of_day, dyn):
        super()._load_stage(time_of_day, dyn)              # incl. the runtime vehicle setup (session.py:334-353)
        st, R = self.stage, self.room
        R["content"] = RI.check_room_stage(st, R["damping"])          # refuses a campus without the v0.6.6 content
        R["vehicle_setup"] = self._vehicle_setup_readback()
        self.chassis = K.find_vehicle_body(st)
        if self.chassis != CHASSIS:
            raise SessionError(f"vehicle body {self.chassis}, expected {CHASSIS}")
        R["d21_before_play"] = U.disable_sticky_tire(st, self.chassis)
        U.add_fixed_joint(st, JOINT, U.TURNTABLE, self.chassis, enabled=False, frames_now=False)
        R["deck_mass"] = K.query_rigid_body_mass(self.app, st, U.TURNTABLE)        # timeline stopped (as C1 / C2)
        R["deck_density"] = U.density_readback(st, U.TURNTABLE)        # D17: the density used, with its source (C8 F4)
        R["velocities_to_usd"] = self._velocities_to_usd()
        R["chassis_mass"] = K.query_rigid_body_mass(self.app, st, self.chassis)
        self._ultrasonic_setup()
        st.GetRootLayer().Save()                           # run.usda on disk = what ran (incl. D21, joint, heads)
        self._room_sub = self.phx.subscribe_physics_step_events(self._room_on_step)
        self._track = RR.TrackAdapter(self.run_dir)
        self._deck_prev_track = None

    def _velocities_to_usd(self) -> dict:
        """C8 F5 (not judged): PhysX writes the bodies' velocities to USD physics:velocity / physics:angularVelocity
        only with the setting /physics/updateVelocitiesToUsd (omni.physx-110.3.2 bindings/_physx.pyi:33 and :4164,
        SETTING_UPDATE_VELOCITIES_TO_USD; the C2 try-out got the same write with update_transformations(...,
        updateVelocitiesToUsd=True), _physx.pyi:1911-1919, kit_stage.Stepper(velocities=True)). Set true here so that
        step_sample can read the deck's PhysX angular velocity as C2 did (kit_stage.angular_velocity_z); the value
        before and after is recorded. It only adds a write-back to USD; no physics setting is changed (NOT CONFIRMED
        in Kit until the C8 re-run)."""
        s = self.carb.settings.get_settings()
        key = VELOCITIES_TO_USD_KEY
        before = s.get(key)
        s.set(key, VELOCITIES_TO_USD_VALUE)
        after = s.get(key)
        if after != VELOCITIES_TO_USD_VALUE:                # T3: the same setting in every room run, or no run
            raise SessionError(f"{key} read back {after!r} after setting {VELOCITIES_TO_USD_VALUE!r}: every room run "
                               f"must use the same value (user order 2026-12-17)")
        return dict(setting=key, before=before, after=after, value=VELOCITIES_TO_USD_VALUE,
                    applied="at load, identically in every room run (rehearsal and judged)",
                    source="omni.physx-110.3.2 bindings/_physx.pyi:33, :4164 (SETTING_UPDATE_VELOCITIES_TO_USD)")

    def _vehicle_setup_readback(self) -> dict:
        """The runtime vehicle setup as composed (plan section 13 item 2: "vehicle context and tyre friction table
        present")."""
        sc = self.stage.GetPrimAtPath("/World/PhysicsScene")
        out = {n: str(sc.GetAttribute(n).Get()) for n in ("physxVehicleContext:updateMode",
                                                          "physxVehicleContext:verticalAxis",
                                                          "physxVehicleContext:longitudinalAxis")}
        tbl = self.stage.GetPrimAtPath("/World/MyBotsTireFriction")
        out["tyre_friction_table"] = bool(tbl)
        if not tbl or any(v in ("None", "") for v in out.values() if isinstance(v, str)):
            raise SessionError(f"runtime vehicle setup missing: {out}")
        return out

    def _ultrasonic_setup(self):
        R = self.room
        self._raycast = self._acoustic = None
        self._us_files = {}
        if not R["ultrasonic"]:
            return
        import omni.kit.app
        from mybots_runtime.sensors import us_heads as NR     # head list (pure); see room_inputs.ultrasonic_option
        em = omni.kit.app.get_app().get_extension_manager()
        mount_of = (lambda usd_path: VEH + usd_path[len("/MyBots"):])
        heads = NR.heads_from_vehicle(self.P.vehicle.data_dir, mount_of)
        if len(heads) != 8:
            raise SessionError(f"{len(heads)} ultrasonic heads in the vehicle data, the OR68 has 8")
        mounts = {k: m for k, m in __import__("json").loads((self.P.vehicle.data_dir / "mounts.json").read_text())
                  ["mounts"].items() if m.get("category") == "ultrasonic"}
        R["ultrasonic_heads"] = {}
        if "raycast" in R["ultrasonic"]:                      # never reached in v0.2.0: room_inputs.ultrasonic_option refuses it
            import sys as _sys
            _sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "raycast_evidence"))
            import nv_ultrasonic_raycast as NR                # evidence-only adapter (removed from the product 2026-12-22)
            em.set_extension_enabled_immediate("isaacsim.sensors.experimental.physics", True)
            prims = NR.create_prims(self.stage, heads)
            for h in heads:
                p = self.stage.GetPrimAtPath(prims[h.slot])
                authored = {n: p.GetAttribute(n).Get() for n in ("reportHitPrimPaths", "minRange", "maxRange",
                                                                 "outputFrameOfReference", "numRays")}
                dirs = p.GetAttribute("rayDirections").Get()
                if authored["reportHitPrimPaths"] is not True:
                    raise SessionError(f"{h.slot}: reportHitPrimPaths read back {authored['reportHitPrimPaths']} (C37 needs true)")
                meta = dict(nvidia_prim=prims[h.slot], head=h.__dict__, mount=mounts[h.slot],
                            authored={k: (v if isinstance(v, (bool, int, float)) or v is None else str(v))
                                      for k, v in authored.items()},
                            authored_ray_directions_sensor=[[float(c) for c in d] for d in dirs],
                            ray_directions_source="IsaacRaycastSensor rayDirections as composed on the stage "
                                                  "(read back after create_prims; sensor frame, +X boresight)",
                            usd_check=self._head_usd_check(prims[h.slot], mounts[h.slot]),
                            range_method=RR.RANGE_METHOD, depth_reference=RR.DEPTH_REFERENCE,
                            hit_positions_frame=RR.HIT_POSITIONS_FRAME, physics_hz=self.physics_hz,
                            read_every_n_steps=NR.steps_per_sample(self.physics_hz, h.rate_hz))
                self._us_files[("raycast", h.slot)] = RR.StreamFiles(self.run_dir, "raycast", h.slot, meta)
                R["ultrasonic_heads"].setdefault(h.slot, {})["raycast"] = dict(
                    prim=prims[h.slot], reportHitPrimPaths=authored["reportHitPrimPaths"], rays=len(dirs))
            self._raycast = NR.Reader(heads, prims, physics_hz=self.physics_hz)
        if "acoustic" in R["ultrasonic"]:
            from mybots_runtime.sensors import nv_ultrasonic_acoustic as NA
            em.set_extension_enabled_immediate("isaacsim.sensors.experimental.rtx", True)
            attrs = NA.load_attribute_set()                       # checks NVIDIA's Valeo_USV_222.json sha256
            made = NA.create_prims(self.stage, {h.slot: h.mount_prim for h in heads}, attrs)
            self._acoustic = NA.attach({k: v["path"] for k, v in made.items()}, attrs["aux_output_level"].value)
            self._NA = NA
            src = NA.source_manifest()
            for h in heads:
                meta = dict(nvidia_prim=made[h.slot]["path"], head=h.__dict__, mount=mounts[h.slot],
                            authored={k: (v if isinstance(v, (bool, int, float, str)) or v is None else str(v))
                                      for k, v in made[h.slot]["authored"].items()},
                            sources=made[h.slot]["sources"], attribute_set=src,
                            usd_check=self._head_usd_check(made[h.slot]["path"], mounts[h.slot]),
                            rows="one per distinct NVIDIA frame (frameStart); NVIDIA GMO elements unchanged in <i>.npz")
                self._us_files[("acoustic", h.slot)] = RR.StreamFiles(self.run_dir, "acoustic", h.slot, meta)
                R["ultrasonic_heads"].setdefault(h.slot, {})["acoustic"] = dict(prim=made[h.slot]["path"])

    def _head_usd_check(self, prim_path: str, mount: dict) -> dict:
        """base_link -> head prim from the composed USD vs the design mount (mounts.json translation_m,
        quaternion_wxyz); refuses more than 1 mm / 0.1 deg (the session's camera / lidar threshold, session.py:470-472)."""
        from pxr import UsdGeom
        from mybots_runtime import frames
        xc = UsdGeom.XformCache(0)
        M = xc.GetLocalToWorldTransform(self.stage.GetPrimAtPath(prim_path)) * \
            xc.GetLocalToWorldTransform(self.stage.GetPrimAtPath(CHASSIS)).GetInverse()
        t = M.ExtractTranslation()
        q = M.RemoveScaleShear().ExtractRotationQuat()
        got = dict(translation_m=[float(v) for v in t], quaternion_wxyz=[float(q.GetReal()), *map(float, q.GetImaginary())])
        dt, dr = frames.pose_difference(dict(translation_m=mount["translation_m"], quaternion_wxyz=mount["quaternion_wxyz"]), got)
        if dt > 0.001 or dr > 0.1:
            raise SessionError(f"{prim_path}: composed pose differs from the design mount by {dt * 1000:.2f} mm / {dr:.3f} deg")
        return dict(got, d_mm=round(dt * 1000, 4), d_deg=round(dr, 5))

    # ------------------------------------------------------------------ per physics step
    def reset(self, spawn="hall_turntable", settle_s=3.0):
        self._room_n = 0                                   # the session's _nsteps is zeroed before play too
        return super().reset(spawn=spawn, settle_s=settle_s)

    def _room_on_step(self, dt):
        self._room_n += 1
        hook = self._room_hook
        if self._raycast is not None:
            # CAL-F1 Raycast needs every scheduled read step accounted for: valid readings as rows; readings NVIDIA marks
            # invalid (U's Reader.invalid) and readings that raised go to invalid_reads.jsonl (S's us_record form)
            n_inv = len(self._raycast.invalid)
            t_ns = int(round(self._room_n * 1e9 / self.physics_hz))
            try:
                for smp in self._raycast.on_physics_step(self._room_n):
                    self._us_files[("raycast", smp.slot)].row(RR.raycast_row(smp))
            except Exception as e:                         # noqa: BLE001 - raised after the grid step (check_hook)
                for slot, n in self._raycast._n.items():
                    if self._room_n % n == 0:
                        self._us_files[("raycast", slot)].invalid(t_ns, self._room_n, f"exception {type(e).__name__}: {e}")
                self._room_error = self._room_error or f"raycast read at step {self._room_n}: {type(e).__name__}: {e}"
            for slot, step in self._raycast.invalid[n_inv:]:
                self._us_files[("raycast", slot)].invalid(int(round(step * 1e9 / self.physics_hz)), step,
                                                          "nvidia is_valid false or not numRays depths")
        if hook is None:
            return
        t0 = time.perf_counter()
        try:
            hook(self.step_sample())
        except Exception as e:                             # noqa: BLE001
            self._room_error = self._room_error or f"step hook at step {self._room_n}: {type(e).__name__}: {e}"
        self._hook_wall_s += time.perf_counter() - t0
        self._hook_calls += 1

    def step_sample(self) -> dict:
        """The read-back of this physics step: PhysX deck orientation (judged; approved read-back fix), the deck's USD
        rotate-op yaw (information), the chassis rigid-body pose from PhysX."""
        deck = K.physx_orientation(U.TURNTABLE)
        ch = self.phx.get_rigidbody_transformation(self.chassis)
        if not ch or not ch.get("ret_val"):
            raise K.PhysxReadbackMissing(f"PhysX has no rigid body at {self.chassis}")
        cq = [float(v) for v in ch["rotation"]]
        n = self._room_n
        wz = K.angular_velocity_z(self.stage, U.TURNTABLE)        # C8 F5: PhysX deck speed as C2 read it (deg/s)
        return dict(step=n, t_s=n / self.physics_hz, deck_yaw_deg=deck["yaw_deg"], deck_quat_xyzw=deck["rotation_xyzw"],
                    deck_angvel_z_dps=float("nan") if wz is None else wz,
                    deck_yaw_usd_deg=K.world_pose(self.stage, U.TURNTABLE)[3], chassis_yaw_deg=K.yaw_from_xyzw(cq),
                    chassis_pos=[float(v) for v in ch["position"]], chassis_quat_xyzw=cq, session_step=self._nsteps,
                    frames={})

    def check_hook(self):
        if self._room_error:
            raise SessionError(self._room_error)

    # ------------------------------------------------------------------ per render-grid step
    def _lidar_extra_columns(self, s, gm, n: int) -> dict:
        """D5: GMO matId and the run-wide objId index per return (lidar_objid.RunObjects.columns, never raises)."""
        objs = self._lidar_objs.get(s.id)
        if objs is None:
            objs = self._lidar_objs[s.id] = LO.RunObjects(s.id)
        return objs.columns(gm, n, lambda: s.handles["sensor"].get_data(LO.ANNOTATOR),
                            self.xr.parse_stable_id_map_data)

    def _write_lidar_objects(self) -> dict:
        """D5: sensors/<id>/<id>_objects.json per lidar (index -> stable ID, prim path, returns) with the non-visual
        material(s) bound to each object's prim on the composed stage (usd_authoring.nonvisual_bindings, as
        matid_run.py _close); any failure is recorded, never raised (the recording is closed either way)."""
        out = {}
        for sid, objs in self._lidar_objs.items():
            try:
                path = self.sensors[sid].writer.side_path(f"{sid}_objects.json")
                summ = objs.write(path)
                import json as _json
                d = _json.loads(path.read_text())
                for r in d["objects"]:
                    r["nonvisual"] = U.nonvisual_bindings(self.stage, r["path"]) if r["path"] else []
                path.write_text(_json.dumps(d, indent=1) + "\n")
                out[sid] = summ
            except Exception as e:                         # noqa: BLE001 - information for CAL-P2, never stops close
                out[sid] = dict(error=f"{type(e).__name__}: {e}")
        return out

    def _write_pose(self, t_ns: int, pose, kind: str = "grid"):
        super()._write_pose(t_ns, pose, kind)
        if kind != "grid":
            return
        if self._nsteps != self._room_n:
            self._step_mismatch += 1
        if self._acoustic is not None:
            for slot, sensor in self._acoustic.items():
                fr = self._NA.read_frame(slot, sensor)
                if fr is None:
                    continue
                self._us_files[("acoustic", slot)].row(
                    dict(t_ns=int(t_ns), physics_step=int(self._nsteps), frame_start_ns=fr.frame_start_ns,
                         frame_end_ns=fr.frame_end_ns, num_samples_per_sgw=fr.num_samples_per_sgw, num_sgws=fr.num_sgws,
                         num_elements=fr.num_elements, aux_type=fr.aux_type, split_note=fr.split_note),
                    arrays=fr.elements, dedupe_key=(fr.frame_start_ns, fr.frame_end_ns))
        if self._nsteps % self.substeps == 0 and getattr(self, "_track", None) is not None:   # control tick: P5 track
            try:
                s = self.step_sample()
                self._track.add(self._nsteps, self.physics_hz, s["deck_yaw_deg"], s["chassis_yaw_deg"])
            except Exception as e:                         # noqa: BLE001
                self.room["errors"].append(f"turntable track at step {self._nsteps}: {e}")

    def observe(self) -> Observation:
        """The session's observation; with physxVehicle:vehicleEnabled false the vehicle queries may fail (UNKNOWN):
        then the rigid-body pose only (no wheels, speed NaN), never a made-up value."""
        try:
            return super().observe()
        except Exception as e:                             # noqa: BLE001
            self.room.setdefault("observe_fallbacks", 0)
            self.room["observe_fallbacks"] += 1
            tr = self.phx.get_rigidbody_transformation(CHASSIS)
            x, y, z, w = [float(v) for v in tr["rotation"]]
            q = (w, x, y, z)
            yaw = K.yaw_from_xyzw([x, y, z, w])
            self.room["observe_fallback_reason"] = f"{type(e).__name__}: {e}"
            return Observation(t_ns=self.t_ns, t_sim=self.t_sim, pose_map=tuple(float(v) for v in tr["position"]) + q,
                               yaw=math.radians(yaw), twist=dict(v_long_mps=float("nan"), yaw_rate_rps=float("nan")),
                               wheels={}, estopped=False)

    # ------------------------------------------------------------------ end
    def room_close(self, calibration_manifest: dict) -> dict:
        """D21 read back at the end, ultrasonic files closed, the room block into S's manifest (`calibration`, as the
        format proposal section 4 names it), then Session.close (streams, manifest)."""
        self._room_hook = None
        self.room["d21_at_end"] = U.sticky_tire_values(self.stage, self.chassis)
        self.room["drive_damping_at_end"] = float(self.stage.GetPrimAtPath(U.TURNTABLE_JOINT)
                                                  .GetAttribute("drive:angular:physics:damping").Get())
        self.room["hook"] = dict(calls=self._hook_calls, wall_s=round(self._hook_wall_s, 3),
                                 wall_us_per_step=round(1e6 * self._hook_wall_s / max(self._hook_calls, 1), 2),
                                 session_step_mismatch_grid_steps=self._step_mismatch)
        files = {f"{o}/{s}": f.close() for (o, s), f in self._us_files.items()}
        files["turntable_track"] = self._track.close()
        self.room["files"] = files
        self.room["lidar_objects"] = self._write_lidar_objects()          # D5, before Session.close releases sensors
        from mybots_runtime import calibration_record as CR
        cm = dict(calibration_manifest)
        block = CR.manifest_block(cm.pop("campus")["tag"], self.P.environment.commit, cm.pop("turntable_settings"),
                                  None)                    # result_sha256: set by runner.main after result.json
        self.manifest["calibration"] = dict(block, **cm, room=self.room)
        self._room_sub = None
        return self.close(dict(calibration=True))
