"""Kit / PhysX helpers shared by the try-outs and the runner's Isaac backend. NOT RUN YET.

Every launch is isolated (owner rule 2026-11-23, mybots_runtime.kit_isolation; no crash or telemetry upload, never the
global Kit config). Assets come only from the pinned releases and the local offline cache (lead decision 2026-12-16).
The run stage is our own root layer over the pinned campus entry (and the OR68 physics entry), as in
mybots_runtime/sim/session.py:154-200; the campus and vehicle files are never written.

NOT CONFIRMED until C1: that IPhysx.update_simulation / update_transformations step the scene without the timeline
playing in 6.1 (the 'timeline' step mode is the fallback).
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "packages" / "mybots_runtime"))

VEHICLE = "/World/Vehicle"


def start_app(profile: str = "tools"):
    from isaacsim import SimulationApp
    from mybots_runtime.kit_isolation import isolated
    return SimulationApp(isolated({"headless": True}, profile))


class PinsCheckFailed(RuntimeError):
    """The pinned campus / vehicle checkout is not exactly the pinned tag + commit, has local changes, or misses a
    pinned file. Raised before Kit starts; the job does not run."""


def pins(check: str | bool = "all", compat=None):
    """(environment pin, vehicle pin), checked as the runtime requires on every run (pins.py:3-4): check="all" runs
    Pins.check_all() (as sim/session.py:130-132), check="environment" only the campus (for a
    run without vehicle), check=False skips it (unit tests only). Pure python: call it before start_app()."""
    from mybots_runtime.pins import DEFAULT_COMPAT, Pins
    P = Pins.load(compat or DEFAULT_COMPAT)
    if check:
        if check not in ("all", "environment"):
            raise ValueError(f"check must be 'all', 'environment' or False, not {check!r}")
        chk = P.check_all() if check == "all" else P.check("environment")
        if not chk.ok:
            raise PinsCheckFailed("pins check failed: " + "; ".join(chk.problems))
    return P.environment, P.vehicle


def layer_hashes(run_usda: Path, env, vpin, run_dir: Path) -> dict:
    """SHA-256 of every layer / asset the run stage resolves to, and the leak check, exactly as the runtime session
    (sim/session.py:225-229): allowed roots = the pinned checkouts, the run folder and the Isaac install. Raises if a
    file resolves outside them or does not resolve. Needs pxr (inside Kit, after start_app)."""
    import os
    from mybots_runtime import pins as pins_mod
    isaac_root = Path(os.environ.get("ISAAC_PATH", "/opt/IsaacSim")).resolve()
    roots = [env.checkout.resolve()] + ([vpin.checkout.resolve()] if vpin is not None else [])
    deps = pins_mod.hash_dependencies(str(run_usda), roots, allowed_extra=[Path(run_dir).resolve(), isaac_root])
    if deps["outside_pins"] or deps["unresolved"]:
        raise PinsCheckFailed(f"layer check failed: outside {deps['outside_pins'][:5]} unresolved {deps['unresolved'][:5]}")
    return deps


def usd_asset(path) -> str:
    p = str(path)
    return f"@@@{p}@@@" if "@" in p else f"@{p}@"           # same as mybots_runtime.sim.common.usd_asset


def spawn(env, name: str) -> dict:
    sp = json.loads((env.checkout / env.extra["spawn_points"]).read_text())["spawn_points"][name]
    return dict(name=name, xyz_m=list(sp["xyz_m"]), yaw_deg=float(sp["yaw_deg"]))


def write_run_usda(out_dir: Path, env, vpin=None, spawn_name: str = "hall_turntable", z_lift_m: float = 0.02) -> Path:
    """Root layer = our overrides; sublayer = pinned campus entry; optional OR68 physics entry at the spawn."""
    out_dir.mkdir(parents=True, exist_ok=True)
    veh = ""
    if vpin is not None:
        sp = spawn(env, spawn_name)
        x, y, z = sp["xyz_m"]
        h = math.radians(sp["yaw_deg"]) / 2
        veh = f"""
    def Xform "Vehicle" (
        prepend references = {usd_asset(vpin.checkout / vpin.extra["physics_entry"])}
    )
    {{
        double3 xformOp:translate = ({x}, {y}, {z + z_lift_m})
        quatd xformOp:orient = ({math.cos(h)}, 0, 0, {math.sin(h)})
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
    }}"""
    p = out_dir / "tryout.usda"
    p.write_text(f"""#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
    subLayers = [
        {usd_asset(env.checkout / env.entry)}
    ]
)

over "World"
{{{veh}
}}
""")
    return p


def open_stage(app, path: Path):
    import omni.usd
    ctx = omni.usd.get_context()
    ctx.open_stage(str(path))
    while True:
        _, done, total = ctx.get_stage_loading_status()
        if done >= total and not ctx.get_stage_streaming_status():
            break
        app.update()
    st = ctx.get_stage()
    st.SetEditTarget(st.GetRootLayer())
    return st


def set_physics_hz(stage, hz: int) -> list:
    from pxr import PhysxSchema, Usd, UsdPhysics
    scenes = [p for p in Usd.PrimRange(stage.GetPseudoRoot()) if p.IsA(UsdPhysics.Scene)]
    for p in scenes:
        PhysxSchema.PhysxSceneAPI.Apply(p).CreateTimeStepsPerSecondAttr().Set(int(hz))
    return [str(p.GetPath()) for p in scenes]


def apply_runtime_vehicle_setup(stage, mu_tyre: float) -> dict:
    """What the runtime authors in its own root layer once the stage is open (mybots_runtime/sim/session.py:334-353),
    so that our try-out stage matches the Studio's run stage:
      - PhysxVehicleContextAPI on /World/PhysicsScene, updateMode velocityChange, verticalAxis posZ, longitudinalAxis
        posX (session.py:336-339). Neither the campus scene (campus v0.6.5 usd/layers/physics_scene.usda:10-14) nor the
        vehicle physics entry (no PhysicsScene at all) carries it; NVIDIA requires it on the scene before the
        simulation starts (omni.physx.vehicle-110.3.2 docs/dynamic_authoring.rst:13; PhysxSchema schema.usda:2538-2606,
        verticalAxis / longitudinalAxis default "undefined"). Without it PhysX logs "vehicle is being created but the
        stage has no matching physics scene prim with PhysxVehicleContextAPI applied" (C2 run 1, every case).
      - the tyre friction table /World/MyBotsTireFriction: per ground material min(tyre, ground static friction),
        default min(tyre, 0.7), bound to the four wheels (session.py:342-353).
    Contact reporting (session.py:354) is left out: it only feeds the runtime's recorder."""
    from pxr import PhysxSchema, UsdPhysics
    from mybots_runtime.sim.common import VEH, WHEEL_LINKS
    scene = stage.GetPrimAtPath("/World/PhysicsScene")
    if not scene:
        raise RuntimeError("/World/PhysicsScene missing (campus physics_scene.usda)")
    vc = PhysxSchema.PhysxVehicleContextAPI.Apply(scene)
    vc.CreateUpdateModeAttr(PhysxSchema.Tokens.velocityChange)
    vc.CreateVerticalAxisAttr(PhysxSchema.Tokens.posZ)
    vc.CreateLongitudinalAxisAttr(PhysxSchema.Tokens.posX)
    mats = sorted((str(p.GetPath()), float(UsdPhysics.MaterialAPI(p).GetStaticFrictionAttr().Get() or 0.0))
                  for p in stage.Traverse() if p.HasAPI(UsdPhysics.MaterialAPI) and not str(p.GetPath()).startswith(VEH))
    tbl = PhysxSchema.PhysxVehicleTireFrictionTable.Define(stage, "/World/MyBotsTireFriction")
    tbl.CreateGroundMaterialsRel().SetTargets([m for m, _ in mats])
    tbl.CreateFrictionValuesAttr([min(mu_tyre, mu) for _, mu in mats])
    tbl.CreateDefaultFrictionValueAttr(min(mu_tyre, 0.7))
    for w in WHEEL_LINKS.values():
        stage.GetPrimAtPath(f"{VEH}/base_link/{w}").GetRelationship("physxVehicleTire:frictionTable").SetTargets(
            ["/World/MyBotsTireFriction"])
    return dict(scene=str(scene.GetPath()), vehicle_context=dict(updateMode="velocityChange", verticalAxis="posZ",
                                                                 longitudinalAxis="posX"),
                tyre_friction=dict(mu_tyre=mu_tyre, materials=len(mats), default=min(mu_tyre, 0.7)))


def world_rt(stage, path: str):
    """(3x3 rotation for column vectors, translation) of a prim's composed world transform, scale removed
    (USD matrices are row-vector: world = local * M, so R = M[:3,:3] transposed)."""
    from pxr import Gf, Usd, UsdGeom
    m = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    m = Gf.Matrix4d(m).RemoveScaleShear()
    rot = [[float(m[c][r]) for c in range(3)] for r in range(3)]
    t = m.ExtractTranslation()
    return rot, [float(t[0]), float(t[1]), float(t[2])]


def angular_velocity_z(stage, path: str):
    """PhysX's own angular velocity about z (deg/s), as written to USD physics:angularVelocity when the Stepper runs
    with velocities=True (update_transformations(..., updateVelocitiesToUsd=True), _physx.pyi:1911-1919; attribute
    units deg/s, usdPhysics/schema.usda:185-193). None if not written."""
    a = stage.GetPrimAtPath(path).GetAttribute("physics:angularVelocity")
    v = a.Get() if a else None
    return None if v is None else float(v[2])


def wheel_states(vehicle_root: str = VEHICLE) -> dict:
    """PhysX vehicle wheel state of the four OR68 wheels (get_wheel_state, _physx.pyi:1653-1680; same call as
    sim/session.py:642): on ground, ground actor, suspension force and tyre force (N, world). Shows whether the vehicle
    simulation still pushes on the chassis after physxVehicle:vehicleEnabled = false."""
    import omni.physx.bindings._physx as px
    from omni.physx import get_physx_interface
    from mybots_runtime.sim.common import WHEEL_LINKS
    phx, out = get_physx_interface(), {}
    for k, w in WHEEL_LINKS.items():
        try:
            s = phx.get_wheel_state(f"{vehicle_root}/base_link/{w}") or {}
        except Exception as e:                                       # noqa: BLE001
            out[k] = dict(error=f"{type(e).__name__}: {e}")
            continue

        def vec(key):
            v = s.get(key)
            return None if v is None else [round(float(x), 3) for x in v]
        out[k] = dict(n_keys=len(s), on_ground=s.get(px.VEHICLE_WHEEL_STATE_IS_ON_GROUND),
                      ground_actor=s.get(px.VEHICLE_WHEEL_STATE_GROUND_ACTOR),
                      suspension_force=vec(px.VEHICLE_WHEEL_STATE_SUSPENSION_FORCE),
                      tire_force=vec(px.VEHICLE_WHEEL_STATE_TIRE_FORCE))
    return out


def find_vehicle_body(stage, root=VEHICLE):
    """The OR68 rigid body that carries PhysxVehicleAPI (mybots_or68_physics.usda:16); falls back to the first
    rigid body under the vehicle."""
    from pxr import PhysxSchema, Usd, UsdPhysics
    first_rb = None
    for p in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if p.HasAPI(PhysxSchema.PhysxVehicleAPI):
            return str(p.GetPath())
        if first_rb is None and p.HasAPI(UsdPhysics.RigidBodyAPI):
            first_rb = str(p.GetPath())
    return first_rb


def world_pose(stage, path: str):
    """(x, y, z, yaw_deg) of a prim from its composed world transform (read back, never commanded)."""
    from pxr import Gf, Usd, UsdGeom
    m = UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    t = m.ExtractTranslation()
    xa = m.TransformDir(Gf.Vec3d(1, 0, 0))
    return float(t[0]), float(t[1]), float(t[2]), math.degrees(math.atan2(xa[1], xa[0]))


def query_rigid_body_mass(app, stage, prim_path: str, max_updates: int = 600) -> dict:
    """Mass, diagonal inertia, centre of mass and principal axes of a rigid body as PhysX computes them (colliders and
    density included), read back with NVIDIA's property query: omni.physx get_physx_property_query_interface()
    .query_prim(..., query_mode=QUERY_RIGID_BODY_WITH_COLLIDERS) (omni.physx-110.3.2, bindings/_physx.pyi:1147-1161,
    sha256 23ea6ea0070a56fccee5d90843186e2b1a430f5112800a9549b8becdb88480b4; same call as NVIDIA's own
    scripts/propertyQueryRigidBody.py:131-140, sha256 6365eb50ebd690f08c5da18038d51b1ab5b238c1a56423919ac2f0149ff44ede).
    The answer comes through callbacks on later app updates; this pumps app.update() until finished (at most
    max_updates). NOT CONFIRMED until C1 runs that the callbacks arrive with the timeline stopped."""
    from omni.physx import get_physx_property_query_interface
    from omni.physx.bindings._physx import PhysxPropertyQueryMode, PhysxPropertyQueryResult
    from pxr import PhysicsSchemaTools, UsdUtils
    out = dict(prim=prim_path, source="PhysX property query (QUERY_RIGID_BODY_WITH_COLLIDERS)")
    done = [False]

    def on_body(info):
        if info.result != PhysxPropertyQueryResult.VALID:
            out["error"] = info.result.name
            return
        out.update(mass_kg=float(info.mass), diagonal_inertia=[float(v) for v in info.inertia],
                   center_of_mass=[float(v) for v in info.center_of_mass],
                   principal_axes_xyzw=[float(v) for v in info.principal_axes])

    def on_done():
        done[0] = True

    get_physx_property_query_interface().query_prim(
        stage_id=UsdUtils.StageCache.Get().Insert(stage).ToLongInt(),
        prim_id=PhysicsSchemaTools.sdfPathToInt(stage.GetPrimAtPath(prim_path).GetPath()),
        query_mode=PhysxPropertyQueryMode.QUERY_RIGID_BODY_WITH_COLLIDERS,
        timeout_ms=60000, finished_fn=on_done, rigid_body_fn=on_body)
    n = 0
    while not done[0] and n < max_updates:
        app.update()
        n += 1
    out["finished"], out["app_updates"] = done[0], n
    return out


def yaw_from_xyzw(q) -> float:
    """Yaw (deg, about +Z) of a quaternion given as (x, y, z, w), the order omni.physx returns
    (get_rigidbody_transformation, _physx.pyi:1606-1619)."""
    x, y, z, w = (float(v) for v in q)
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def physx_pose(path: str) -> dict:
    """Diagnostics only (values ROUNDED: never use for a judged angle; the judged deck yaw is physx_orientation).
    The rigid body pose PhysX itself holds (not the USD we wrote): omni.physx get_physx_interface()
    .get_rigidbody_transformation(path) (omni.physx-110.3.2 bindings/_physx.pyi:1606-1619, sha256
    23ea6ea0070a56fccee5d90843186e2b1a430f5112800a9549b8becdb88480b4). found=False means PhysX has no rigid body at
    that path."""
    from omni.physx import get_physx_interface
    r = get_physx_interface().get_rigidbody_transformation(path)
    if not r or not r.get("ret_val"):
        return dict(path=path, found=False)
    p, q = r["position"], r["rotation"]
    return dict(path=path, found=True, xyz=[round(float(v), 5) for v in p], yaw_deg=round(yaw_from_xyzw(q), 4),
                rotation_xyzw=[round(float(v), 6) for v in q])


class PhysxReadbackMissing(RuntimeError):
    """PhysX holds no rigid body at the path: the judged deck yaw cannot be read (never falls back to USD)."""


def physx_orientation(path: str) -> dict:
    """APPROVED read-back fix (user answers round 2, 2026-12-16, item 2: "Read-back fix (PhysX orientation for the deck
    angle and the 360° cut): APPROVED"). PhysX's own rigid-body orientation, UNROUNDED: get_physx_interface()
    .get_rigidbody_transformation(path) (omni.physx-110.3.2 bindings/_physx.pyi:1606-1619, sha256
    23ea6ea0070a56fccee5d90843186e2b1a430f5112800a9549b8becdb88480b4), quaternion in (x, y, z, w) order, yaw by atan2
    (yaw_from_xyzw). Not the deck's USD xformOp:rotateXYZ, whose write-back cannot show a yaw between 0 and 0.0396 deg
    (rules CAL-T2). Raises PhysxReadbackMissing when PhysX has no body there. NOT CONFIRMED in Kit until the C8
    rehearsal (no Kit run of this function yet)."""
    from omni.physx import get_physx_interface
    r = get_physx_interface().get_rigidbody_transformation(path)
    if not r or not r.get("ret_val"):
        raise PhysxReadbackMissing(f"PhysX has no rigid body at {path}")
    q = [float(v) for v in r["rotation"]]
    return dict(rotation_xyzw=q, yaw_deg=yaw_from_xyzw(q), position=[float(v) for v in r["position"]])


def raycast_down(x: float, y: float, z_from: float = 2.0, dist: float = 5.0) -> dict:
    """Closest PhysX collider straight below (x, y): NVIDIA scene query raycast_closest (_physx.pyi:2176-2195;
    'hit' key as NVIDIA's RaycastsDemo.py:113-116, omni.physx.demos-110.3.2, sha256
    5747180705957d4958d8aade47d713d7de821d41be4de3a11da407dcd536b5a2). Shows which collider PhysX really has there."""
    import carb
    from omni.physx import get_physx_scene_query_interface
    h = get_physx_scene_query_interface().raycast_closest(carb.Float3(x, y, z_from), carb.Float3(0.0, 0.0, -1.0), dist)
    if not h or not h.get("hit"):
        return dict(at=[x, y], hit=False)
    return dict(at=[x, y], hit=True, z=round(float(h["position"][2]), 5), collision=str(h.get("collision")),
                rigid_body=str(h.get("rigidBody")))


class PhysxWatch:
    """Records, from before the simulation starts: (1) NVIDIA's physics error event stream (USD_LOAD_ERROR, PHYSX_ERROR,
    ...; _physx.pyi:769-783, subscription as omni.physx.tests PhysicsRigidBodyAPI.py:1944-1945, sha256
    28071caf339491649873aa44adeb1840d8644afdba730f69eae37f627e6eba76) and (2) the PhysX objects created for chosen
    prims (subscribe_object_changed_notifications, _physx.pyi:1836-1848; same test file :540-566)."""

    def __init__(self, prefixes):
        from omni.physx import get_physx_interface
        from pxr import PhysicsSchemaTools
        self.prefixes, self.errors, self.created, self.destroyed = tuple(prefixes), [], [], []
        self._iface, self._p2s = get_physx_interface(), PhysicsSchemaTools.intToSdfPath

        def on_err(ev):
            self.errors.append(dict(type=int(ev.type), text=str(ev.payload.get("errorString", ""))[:400]))

        def keep(path_int, lst, physx_type):
            p = str(self._p2s(path_int))
            if p.startswith(self.prefixes):
                lst.append(dict(path=p, physx_type=int(physx_type)))
        self._stream = self._iface.get_error_event_stream()
        self._err_sub = self._stream.create_subscription_to_pop(on_err)
        self._obj_sub = self._iface.subscribe_object_changed_notifications(
            object_creation_fn=lambda p, i, t: keep(p, self.created, t),
            object_destruction_fn=lambda p, i, t: keep(p, self.destroyed, t),
            stop_callback_when_sim_stopped=False)

    def pump(self):
        """Deliver queued error events (the 'physx' step mode does not run the Kit main loop that normally pumps)."""
        try:
            self._stream.pump()
        except Exception as e:                                       # noqa: BLE001
            self.errors.append(dict(type=-1, text=f"pump failed: {e}"))

    def summary(self) -> dict:
        self.pump()
        return dict(errors=list(self.errors), created=list(self.created), destroyed=list(self.destroyed),
                    created_paths=sorted({c["path"] for c in self.created}))

    def close(self):
        try:
            self._iface.unsubscribe_object_change_notifications(self._obj_sub)
        except Exception as e:                                       # noqa: BLE001
            print(f"[physx-watch] close: {e}", flush=True)
        self._err_sub = None


def usd_physics_state(stage, paths) -> dict:
    """Composed USD physics state of the given prims (what PhysX is asked to build), read back after authoring."""
    names = ("physics:rigidBodyEnabled", "physics:kinematicEnabled", "physics:collisionEnabled", "physics:approximation",
             "purpose", "visibility", "physics:jointEnabled", "physics:axis", "physics:localPos0", "physics:localPos1",
             "drive:angular:physics:type", "drive:angular:physics:stiffness", "drive:angular:physics:damping",
             "drive:angular:physics:targetVelocity", "drive:angular:physics:maxForce", "physics:mass")
    rels = ("physics:body0", "physics:body1", "physics:filteredPairs", "physics:simulationOwner")
    out = {}
    for path in paths:
        p = stage.GetPrimAtPath(path)
        if not p:
            out[path] = dict(exists=False)
            continue
        d = dict(exists=True, active=p.IsActive(), type=str(p.GetTypeName()), instanceable=p.IsInstanceable(),
                 instance_proxy=p.IsInstanceProxy(), api=[str(a) for a in p.GetAppliedSchemas()])
        for n in names:
            a = p.GetAttribute(n)
            if a and a.HasValue():
                v = a.Get()
                d[n] = v if isinstance(v, (bool, int, float, str)) else str(v)
        for n in rels:
            r = p.GetRelationship(n)
            if r and r.HasAuthoredTargets():
                d[n] = [str(t) for t in r.GetTargets()]
        out[path] = d
    return out


class Stepper:
    """Fixed-step physics. mode 'physx': IPhysx.update_simulation + update_transformations (USD written back; with
    velocities=True also the bodies' velocities, _physx.pyi:1911-1919); mode 'timeline': timeline playing, one
    app.update per step (fallback; velocities are then whatever Kit writes)."""

    def __init__(self, app, hz: int, mode: str = "physx", velocities: bool = False):
        import omni.physx
        import omni.timeline
        self.app, self.dt, self.mode, self.t, self.velocities = app, 1.0 / hz, mode, 0.0, bool(velocities)
        self.phx = omni.physx.get_physx_interface()
        self.timeline = omni.timeline.get_timeline_interface()
        if mode == "physx":
            self.phx.start_simulation()
        else:
            import carb.settings
            s = carb.settings.get_settings()
            s.set("/app/player/useFixedTimeStepping", True)
            s.set("/app/runLoops/main/rateLimitEnabled", False)
            self.timeline.set_time_codes_per_second(hz)
            self.timeline.set_target_framerate(hz)
            self.timeline.play()

    def step(self) -> float:
        if self.mode == "physx":
            self.phx.update_simulation(self.dt, self.t)
            self.phx.update_transformations(False, True, self.velocities)   # velocities: physics:angularVelocity
        else:
            self.app.update()
        self.t += self.dt
        return self.t

    def close(self):
        try:
            if self.mode == "timeline":
                self.timeline.stop()
            else:
                self.phx.reset_simulation()
        except Exception as e:                                       # noqa: BLE001
            print(f"[stepper] close: {e}", flush=True)
