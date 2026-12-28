"""USD authoring of the turntable joint and the chassis-to-deck joint (lead decision 2026-12-16).

Only NVIDIA / OpenUSD physics schemas are used (UsdPhysics in /opt/IsaacSim, omni.usd.libs-1.0.3,
usdPhysics/schema.usda sha256 1c7983c65001b1d7f7aeb1588f6f13eedd30cf16abd2c8f8b8e1867095bce063):
  PhysicsRevoluteJoint :581, PhysicsFixedJoint :733, PhysicsDriveAPI :784 (targetVelocity deg/s :836-843,
  damping :846, stiffness :855, maxForce default inf :814), PhysicsFilteredPairsAPI :447,
  joint collisionEnabled default false :543.
In the try-outs this is authored into the try-out's own root layer over the pinned campus (a session-layer copy);
the campus files are never written. In v0.6.6 the same authoring moves into campus tools/enrich_usd.py.
pxr is imported inside the functions (pxr only after SimulationApp in the Kit scripts).
"""
from __future__ import annotations

TURNTABLE = "/World/CalibrationHall/Turntable"
TURNTABLE_JOINT = "/World/CalibrationHall/Turntable_Joint"
HALL = "/World/CalibrationHall"
PAD_C = (0.0, -30.0, 0.0)                    # campus build_calibration_hall.py PAD_C; Turntable xform translate


def colliders_under(stage, root_path):
    from pxr import Usd, UsdPhysics
    root = stage.GetPrimAtPath(root_path)
    return [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.CollisionAPI)] if root else []


# Static hall colliders the dynamic deck intersects at rest (read from campus v0.6.5, pinned then, with pxr, 2026-12-16;
# used only by the C1/C2 try-outs: from v0.6.6 the campus authors the dynamic turntable itself):
#   CalHall_Floor          slab top z 0.008; deck z 0.004-0.014 (build_calibration_hall.py:23-24,185): 4 mm overlap
#   CalHall_TurntableRing  flat triangle-mesh annulus at z 0.0088, r 3.30-3.46 about (0, -30); deck radius 3.30: the
#                          ring's inner edge lies inside the deck's thickness, on the deck's rim
# Both are static floor trim; a dynamic deck must not touch them (it would be pressed against them while the joint
# holds it). FilteredPairsAPI (usdPhysics schema.usda:447-470) filters exactly these pairs and nothing else.
DECK_FILTERED = ("CalHall_Floor", "CalHall_TurntableRing")


def floor_colliders(stage, names=DECK_FILTERED):
    """Collider prims of the static hall trim the deck intersects (DECK_FILTERED)."""
    return [p for p in colliders_under(stage, HALL)
            if any(f"/{n}/" in str(p.GetPath()) + "/" for n in names) and not str(p.GetPath()).startswith(TURNTABLE + "/")]


def make_turntable_dynamic(stage, deck_approx="convexHull", rail_approx="convexDecomposition") -> dict:
    """Kinematic -> dynamic; triangle-mesh colliders -> approximations a dynamic body may use (NVIDIA collision doc:
    triangle meshes only for static or kinematic bodies); filter the deck against the static hall trim it intersects
    (DECK_FILTERED: slab and turntable ring). Raises if any of them is not found (no silent partial filter)."""
    from pxr import UsdPhysics
    tt = stage.GetPrimAtPath(TURNTABLE)
    if not tt:
        raise RuntimeError(f"{TURNTABLE} missing")
    UsdPhysics.RigidBodyAPI.Apply(tt).CreateKinematicEnabledAttr().Set(False)
    changed = {}
    for c in colliders_under(stage, TURNTABLE):
        approx = rail_approx if "Rail" in c.GetName() else deck_approx
        UsdPhysics.MeshCollisionAPI.Apply(c).CreateApproximationAttr().Set(approx)
        changed[str(c.GetPath())] = approx
    floors = floor_colliders(stage)
    missing = [n for n in DECK_FILTERED if not any(f"/{n}/" in str(p.GetPath()) + "/" for p in floors)]
    if missing:
        raise RuntimeError(f"deck filter targets not found: {missing}")
    fp = UsdPhysics.FilteredPairsAPI.Apply(tt)
    fp.CreateFilteredPairsRel().SetTargets([p.GetPath() for p in floors])
    return dict(colliders=changed, filtered_against=[str(p.GetPath()) for p in floors])


def add_turntable_drive(stage, damping: float, target_dps: float = 0.0, max_force=None) -> str:
    """RevoluteJoint world -> deck about +Z through PAD_C, with a pure velocity drive (stiffness 0, damping > 0;
    NVIDIA joints doc 'pure velocity drive')."""
    from pxr import Gf, Sdf, UsdPhysics
    j = UsdPhysics.RevoluteJoint.Define(stage, TURNTABLE_JOINT)
    j.CreateAxisAttr("Z")
    j.CreateBody1Rel().SetTargets([Sdf.Path(TURNTABLE)])            # body0 empty = world
    j.CreateLocalPos0Attr(Gf.Vec3f(*PAD_C))
    j.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(0.0)
    d.CreateDampingAttr(float(damping))
    d.CreateTargetVelocityAttr(float(target_dps))
    if max_force is not None:                                       # schema default inf when not authored
        d.CreateMaxForceAttr(float(max_force))
    return TURNTABLE_JOINT


def set_target_velocity(stage, dps: float) -> None:
    from pxr import UsdPhysics
    UsdPhysics.DriveAPI(stage.GetPrimAtPath(TURNTABLE_JOINT), "angular").GetTargetVelocityAttr().Set(float(dps))


def get_target_velocity(stage) -> float:
    """The drive target as composed in USD (read back, deg/s)."""
    from pxr import UsdPhysics
    return float(UsdPhysics.DriveAPI(stage.GetPrimAtPath(TURNTABLE_JOINT), "angular").GetTargetVelocityAttr().Get())


def _world(stage, path):
    from pxr import Usd, UsdGeom
    return UsdGeom.Xformable(stage.GetPrimAtPath(path)).ComputeLocalToWorldTransform(Usd.TimeCode.Default())


def fixed_joint_frames(stage, deck_path: str, chassis_path: str):
    """Joint frame at the chassis origin: local frame 0 in the deck's frame = deck_world^-1 * chassis_world,
    local frame 1 = identity. Taken from the current (settled) poses so enabling the joint moves nothing.
    Note: scale on the deck xform is 1 (phase-1 pxr read), so the inverse is a rigid transform."""
    from pxr import Gf
    rel = _world(stage, chassis_path) * _world(stage, deck_path).GetInverse()     # USD row-vector convention
    rel = Gf.Matrix4d(rel).RemoveScaleShear()
    pos = rel.ExtractTranslation()
    q = rel.ExtractRotationQuat()
    return Gf.Vec3f(*pos), Gf.Quatf(float(q.GetReal()), Gf.Vec3f(*q.GetImaginary()))


def add_fixed_joint(stage, joint_path: str, deck_path: str, chassis_path: str, enabled: bool = True,
                    frames_now: bool = True) -> str:
    """Route (a): define after settle with frames_now=True. Route (b): define before play with enabled=False and
    frames_now=False, then call update_fixed_joint_frames() and enable_joint() after settle."""
    from pxr import Gf, Sdf, UsdPhysics
    j = UsdPhysics.FixedJoint.Define(stage, joint_path)
    j.CreateBody0Rel().SetTargets([Sdf.Path(deck_path)])
    j.CreateBody1Rel().SetTargets([Sdf.Path(chassis_path)])
    j.CreateCollisionEnabledAttr(False)                              # chassis never collides with deck or rails
    j.CreateJointEnabledAttr(bool(enabled))
    if frames_now:
        p0, r0 = fixed_joint_frames(stage, deck_path, chassis_path)
        j.CreateLocalPos0Attr(p0)
        j.CreateLocalRot0Attr(r0)
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    return joint_path


def update_fixed_joint_frames(stage, joint_path: str, deck_path: str, chassis_path: str) -> None:
    from pxr import UsdPhysics
    j = UsdPhysics.FixedJoint(stage.GetPrimAtPath(joint_path))
    p0, r0 = fixed_joint_frames(stage, deck_path, chassis_path)
    j.CreateLocalPos0Attr().Set(p0)
    j.CreateLocalRot0Attr().Set(r0)


def enable_joint(stage, joint_path: str, enabled: bool = True) -> None:
    from pxr import UsdPhysics
    UsdPhysics.Joint(stage.GetPrimAtPath(joint_path)).CreateJointEnabledAttr().Set(bool(enabled))


STICKY_ATTRS = ("physxVehicle:longitudinalStickyTireThresholdTime", "physxVehicle:lateralStickyTireThresholdTime",
                "physxVehicle:longitudinalStickyTireDamping", "physxVehicle:lateralStickyTireDamping",
                "physxVehicle:longitudinalStickyTireThresholdSpeed", "physxVehicle:lateralStickyTireThresholdSpeed")


def sticky_tire_values(stage, vehicle_path: str) -> dict:
    """Composed values of the PhysX vehicle sticky-tire attributes on the vehicle prim (read back from the stage
    PhysX parses; None = not authored anywhere, schema default applies)."""
    p = stage.GetPrimAtPath(vehicle_path)
    out = {}
    for n in STICKY_ATTRS:
        a = p.GetAttribute(n) if p else None
        v = a.Get() if a else None
        out[n] = None if v is None else float(v)
    return out


def disable_sticky_tire(stage, vehicle_path: str, threshold_time_s: float = 1.0e6) -> dict:
    """Keep the OR68 out of the PhysX vehicle "sticky tire" regime for the calibration-room stage only (our root
    layer, before play; vehicle files untouched). PhysxSchema schema.usda:4144-4219: a tyre enters the regime when its
    speed stays below ...ThresholdSpeed for ...ThresholdTime (both 'greater or equal 0'); the tyre forces are then
    replaced by velocity constraints that pull the velocity to zero at ...Damping per second. C2 run 2: the car enters
    it during the 3 s settle (OR68 authors 0.2 m/s, 1 s, damping 200: mybots_or68_physics.usda:31-36) and the
    constraints keep braking the chassis after vehicleEnabled = false. Here: threshold time 1e6 s (never reached in a
    run) and damping 0 (a constraint that still formed would not pull). Authored before play because the vehicle
    update that would read a later change no longer runs once the vehicle is disabled (UNKNOWN otherwise).
    Returns the composed values read back after authoring."""
    p = stage.GetPrimAtPath(vehicle_path)
    if not p:
        raise RuntimeError(f"{vehicle_path} missing")
    from pxr import Sdf
    for n, v in ((STICKY_ATTRS[0], threshold_time_s), (STICKY_ATTRS[1], threshold_time_s),
                 (STICKY_ATTRS[2], 0.0), (STICKY_ATTRS[3], 0.0)):
        p.CreateAttribute(n, Sdf.ValueTypeNames.Float, custom=True).Set(float(v))
    return sticky_tire_values(stage, vehicle_path)


def set_vehicle_enabled(stage, vehicle_path: str, enabled: bool) -> bool:
    """physxVehicle:vehicleEnabled (PhysxSchema schema.usda:3974-3993). Returns False if the attribute is absent."""
    a = stage.GetPrimAtPath(vehicle_path).GetAttribute("physxVehicle:vehicleEnabled")
    if not a:
        return False
    a.Set(bool(enabled))
    return True


# PhysX default density when nothing is authored: 1000 kg/m^3, i.e. 1000 * metersPerUnit^3 / kilogramsPerUnit in stage
# units. Source: NVIDIA's own omni.physx tests (no schema or API doc states it): omni.physx.tests-110.3.2
# omni/physxtests/testBases/massTestBase.py:26 `self.defaultDensity = 1000.0 * mpu * mpu * mpu / kgpu` (sha256
# 78011cb403ced83bd472cec4e775203883b3aeccefa7d29626c77c3e3a2dae76) and tests/PhysicsMassAPI.py:762 "mass is default
# density 1000*volume" (sha256 d37d4bc13fef9ddd737d367f9db6df2663fbc2ee02805e288a4fb8177387d9b6).
PHYSX_DEFAULT_DENSITY_KG_M3 = 1000.0
# T4 (2026-12-17): the record text, exactly as given; the test-code citations are kept beside it.
PHYSX_DEFAULT_DENSITY_SOURCE = "PhysX default 1000 kg/m³, source: NVIDIA test code, no doc"
PHYSX_DEFAULT_DENSITY_CITATIONS = ("omni.physx.tests-110.3.2 omni/physxtests/testBases/massTestBase.py:26 "
                                   "`self.defaultDensity = 1000.0 * mpu * mpu * mpu / kgpu`; tests/PhysicsMassAPI.py:762 "
                                   "\"mass is default density 1000*volume\" (test code, not an API doc; docs/SIM_FINDINGS.md "
                                   "SF-3)")


def _authored_nonzero(prim, name):
    a = prim.GetAttribute(name) if prim else None
    if not a or not a.HasAuthoredValue():
        return None
    v = a.Get()
    return float(v) if v is not None and float(v) != 0.0 else None


def density_readback(stage, body_path: str) -> dict:
    """D17 (C8 F4): the density PhysX uses for each collider of a rigid body, read from the composed stage with pxr.
    Precedence (UsdPhysics schema.usda PhysicsMassAPI physics:density doc, :231-242, omni.usd.libs-1.0.3, sha256
    1c7983c6...): mass before density; a prim's own non-zero density before its parents' ("child's prim's density
    overrides parent prim's density"); the bound physics material's density (PhysicsMaterialAPI, :385-387) weakest;
    0.0 is ignored; nothing authored = PHYSX_DEFAULT_DENSITY_SOURCE. The material is the one UsdShade binds for purpose
    "physics" (falls back to the all-purpose binding). Densities in kg/m^3 (stage values x kilogramsPerUnit /
    metersPerUnit^3). Read-back of authoring only: the mass PhysX computes is kit_stage.query_rigid_body_mass."""
    from pxr import UsdGeom, UsdPhysics, UsdShade
    body = stage.GetPrimAtPath(body_path)
    if not body:
        raise ValueError(f"no prim at {body_path}")
    mpu = float(UsdGeom.GetStageMetersPerUnit(stage))
    kpu = float(UsdPhysics.GetStageKilogramsPerUnit(stage))
    to_si = kpu / mpu ** 3
    out = dict(body=body_path, meters_per_unit=mpu, kilograms_per_unit=kpu,
               body_mass_authored_kg=None if _authored_nonzero(body, "physics:mass") is None
               else _authored_nonzero(body, "physics:mass") * kpu, colliders={})
    for c in colliders_under(stage, body_path):
        row = dict(approximation=str(c.GetAttribute("physics:approximation").Get())
                   if c.GetAttribute("physics:approximation") else None)
        m = _authored_nonzero(c, "physics:mass")
        if m is not None:
            row["mass_authored_kg"] = m * kpu
        p, dens = c, None
        while p and dens is None:                              # collider, then its parents up to the body
            d = _authored_nonzero(p, "physics:density")
            if d is not None:
                dens = (d * to_si, f"physics:density authored on {p.GetPath()}")
            if p == body:
                break
            p = p.GetParent()
        mat, _ = UsdShade.MaterialBindingAPI(c).ComputeBoundMaterial("physics")
        mprim = mat.GetPrim() if mat else None
        row["physics_material"] = str(mprim.GetPath()) if mprim else None
        if mprim and mprim.HasAPI(UsdPhysics.MaterialAPI):
            md = mprim.GetAttribute("physics:density").Get() if mprim.GetAttribute("physics:density") else None
            row["material_density_authored"] = None if md is None else float(md)
            if dens is None and md:
                dens = (float(md) * to_si, f"physics:density of the bound physics material {mprim.GetPath()}")
        if dens is None:
            dens = (PHYSX_DEFAULT_DENSITY_KG_M3, PHYSX_DEFAULT_DENSITY_SOURCE)
            row["source_citations"] = PHYSX_DEFAULT_DENSITY_CITATIONS
        row.update(density_kg_m3=dens[0], source=dens[1])
        out["colliders"][str(c.GetPath())] = row
    used = {(r["density_kg_m3"], r["source"]) for r in out["colliders"].values()}
    out["density_used_kg_m3"] = next(iter(used))[0] if len({u[0] for u in used}) == 1 else "per collider"
    out["density_source"] = next(iter(used))[1] if len(used) == 1 else "per collider"
    if any(r["source"] == PHYSX_DEFAULT_DENSITY_SOURCE for r in out["colliders"].values()):
        out["density_source_citations"] = PHYSX_DEFAULT_DENSITY_CITATIONS
    if out["body_mass_authored_kg"] is not None:
        out["note"] = "body physics:mass authored: it takes precedence over every density (schema.usda :236-237)"
    return out


# ---------------------------------------------------------------------------------------------- D5: CAL-P2 expectation
NONVISUAL_PREFIX = "omni:simready:nonvisual"   # NVIDIA default prefix, non_visual_material.py:37-38, :53-55


def nonvisual_bindings(stage, path: str) -> list:
    """The non-visual material(s) bound to the prim at `path`, as tools/gates/or68/matid_run.py _close reads them: a
    Mesh with GeomSubsets bound to materials -> one entry per subset, else the prim's own bound material. Each entry:
    {prim, material, base, coating, attributes (list), tagged}; tokens as NVIDIA's encoder reads them (attributes
    `omni:simready:nonvisual:base / :coating / :attributes`, non_visual_material.py:243-254; a scalar or token[]
    attributes value as its _as_attribute_list, :79-100). Empty when the prim does not exist."""
    from pxr import UsdGeom, UsdShade
    p = stage.GetPrimAtPath(path) if path else None
    if not p or not p.IsValid():
        return []
    subs = [x.GetPrim() for x in UsdShade.MaterialBindingAPI(p).GetMaterialBindSubsets()] if p.IsA(UsdGeom.Mesh) else []
    out = []
    for q in subs or [p]:
        m, _ = UsdShade.MaterialBindingAPI(q).ComputeBoundMaterial()
        if not m:
            continue
        mp = m.GetPrim()

        def tok(name):
            a = mp.GetAttribute(f"{NONVISUAL_PREFIX}:{name}")
            return a.Get() if a and a.HasAuthoredValue() else None
        attrs = tok("attributes")
        attrs = ["none"] if attrs is None else ([attrs] if isinstance(attrs, str) else [str(v) for v in attrs] or ["none"])
        base = tok("base")
        out.append(dict(prim=str(q.GetPath()), material=str(mp.GetPath()), base=base, coating=tok("coating"),
                        attributes=attrs, tagged=base is not None))
    return out


def nonvisual_bindings_under(stage, prefix: str) -> list:
    """nonvisual_bindings of the prim at `prefix` if it is a Mesh or GeomSubset, else of every Mesh below it; one entry
    per distinct (material, prim). For the CAL-P2 targets (estimators/lidar.py p2_targets)."""
    from pxr import Usd, UsdGeom
    p = stage.GetPrimAtPath(prefix)
    if not p or not p.IsValid():
        return []
    if p.IsA(UsdGeom.Mesh) or p.IsA(UsdGeom.Subset):
        return nonvisual_bindings(stage, prefix)
    out = []
    for q in Usd.PrimRange(p):
        if q.IsA(UsdGeom.Mesh):
            out += nonvisual_bindings(stage, str(q.GetPath()))
    return out
