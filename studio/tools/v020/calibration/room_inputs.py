"""Inputs of a calibration-room run, checked before anything is loaded (pure python) or right after the stage opens
(pxr). Every refusal raises RoomRefused with the reason; nothing is ever silently replaced or defaulted.

1. Campus version (task 2026-12-16, lead): the campus release is an INPUT of the run (--campus-tag, with the pins file
   --compat). The run refuses when the pins file pins another campus than the one asked for, and refuses a campus
   without the v0.6.6 calibration content (plan section 6; round 3 item 1: "calibration_content requiring a dynamic
   body + revolute joint + drive") rather than silently use it. The Studio pins v0.6.6 (data/compatibility.json,
   commit 1d3be90d, tag v0.6.6 of 2026-12-16, release copy ../releases/MyBots-Campus@v0.6.6).
2. Room targets (pure): the pinned campus data/calibration_targets_world.json must carry the two ultrasonic poles of
   plan section 5 / campus change 2 (`ultrasonic_poles`, diameter 0.075 m, C6). The key layout follows the plan's
   change list (GT["ultrasonic_poles"] = [{name, diameter_m, axis_xy, z_range, source}]); CONFIRMED against the v0.6.6
   release copy on 2026-12-16 (room_targets reads both poles; extra keys azimuth_deg, range_from_centre_m are not used).
   A different layout is REFUSED, never guessed.
3. Stage content (pxr, after the stage opens, before play): dynamic Turntable, Turntable_Joint (revolute, world ->
   Turntable, axis Z) with an angular drive (stiffness 0, damping > 0, equal to the run's --damping: D14 read back),
   the deck's filtered pairs (floor, ring), both poles with colliders (CAL-P5).
4. Rig (pure): S's loader and validator (mybots_runtime.rig), the vehicle the rig was made for, no radar, no rig error,
   no simulation blocker; the same calls the runtime session makes (sim/session.py:121-144) so a refusal happens
   before Kit starts.
"""
from __future__ import annotations

import hashlib
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
REQUIRED_CAMPUS = "v0.6.6"                        # first campus with the calibration content (plan section 6)
TURNTABLE = "/World/CalibrationHall/Turntable"
TURNTABLE_JOINT = "/World/CalibrationHall/Turntable_Joint"
HALL = "/World/CalibrationHall"
POLE_NAMES = ("CalUSPole_A", "CalUSPole_B")       # plan section 5
POLE_DIAMETER_M = 0.075                           # C6, CITED Bosch USS Gen 6 factsheet
FILTERED = ("CalHall_Floor", "CalHall_TurntableRing")   # plan section 6 change 7


class RoomRefused(RuntimeError):
    """The run's inputs are not the approved room: refused before anything is judged."""


def tag_tuple(tag: str):
    m = re.fullmatch(r"v(\d+)\.(\d+)\.(\d+)", str(tag or ""))
    if not m:
        raise RoomRefused(f"campus tag {tag!r} is not of the form vX.Y.Z")
    return tuple(int(x) for x in m.groups())


def campus_input(compat_path, campus_tag: str) -> dict:
    """The campus the run asks for must be the one the pins file pins, and at least REQUIRED_CAMPUS. Pure."""
    compat_path = Path(compat_path)
    doc = json.loads(compat_path.read_text())
    env = doc["environment"]
    if tag_tuple(campus_tag) < tag_tuple(REQUIRED_CAMPUS):
        raise RoomRefused(f"campus {campus_tag} has no calibration-room content (dynamic turntable, Turntable_Joint, "
                          f"ultrasonic poles): the room needs {REQUIRED_CAMPUS} or later")
    if env["tag"] != campus_tag:
        raise RoomRefused(f"the run asks for campus {campus_tag}, but {compat_path} pins {env['tag']} "
                          f"(commit {env['commit'][:8]}); pin {campus_tag} first or pass the pins file that does")
    return dict(tag=env["tag"], commit=env["commit"], compat=str(compat_path),
                compat_sha256=hashlib.sha256(compat_path.read_bytes()).hexdigest())


def room_targets(env_checkout) -> dict:
    """The surveyed targets of the pinned campus, with the two ultrasonic poles required. Pure."""
    p = Path(env_checkout) / "data" / "calibration_targets_world.json"
    if not p.is_file():
        raise RoomRefused(f"{p} missing")
    raw = p.read_bytes()
    d = json.loads(raw)
    poles = d.get("ultrasonic_poles")
    if not isinstance(poles, list):
        raise RoomRefused(f"{p} has no 'ultrasonic_poles': not the v0.6.6 calibration content (plan section 6 change 2)")
    by = {q.get("name"): q for q in poles}
    if sorted(by) != sorted(POLE_NAMES):
        raise RoomRefused(f"{p}: ultrasonic_poles are {sorted(by)}, expected {list(POLE_NAMES)}")
    out = {}
    for n in POLE_NAMES:
        q = by[n]
        try:
            dia, axis, z = float(q["diameter_m"]), [float(v) for v in q["axis_xy"]], [float(v) for v in q["z_range"]]
        except (KeyError, TypeError, ValueError) as e:
            raise RoomRefused(f"{p}: pole {n} lacks diameter_m / axis_xy / z_range ({e})") from None
        if abs(dia - POLE_DIAMETER_M) > 1e-9:
            raise RoomRefused(f"{p}: pole {n} diameter {dia} m, the approved reference object is 0.075 m (C6)")
        if len(axis) != 2 or len(z) != 2 or not z[0] < z[1]:
            raise RoomRefused(f"{p}: pole {n} axis_xy / z_range malformed")
        out[n] = dict(axis_xy=axis, z_range=z, diameter_m=dia, source=q.get("source"))
    return dict(path=str(p), sha256=hashlib.sha256(raw).hexdigest(), poles=out, data=d)


def _ancestors(prim):
    p = prim.GetParent()
    while p and p.IsValid() and not p.IsPseudoRoot():
        yield p
        p = p.GetParent()


def check_room_stage(stage, damping_expected: float) -> dict:
    """The v0.6.6 calibration content on the composed stage (pxr; after open, before play). Raises RoomRefused with
    every missing item; returns what was read (for the run manifest)."""
    from pxr import Usd, UsdPhysics
    problems, out = [], {}
    tt = stage.GetPrimAtPath(TURNTABLE)
    if not tt or not tt.HasAPI(UsdPhysics.RigidBodyAPI):
        problems.append(f"{TURNTABLE}: no rigid body")
    else:
        kin = UsdPhysics.RigidBodyAPI(tt).GetKinematicEnabledAttr().Get()
        out["turntable_kinematic"] = bool(kin)
        if kin:
            problems.append(f"{TURNTABLE}: kinematic (v0.6.6 makes it dynamic)")
        fp = UsdPhysics.FilteredPairsAPI(tt).GetFilteredPairsRel().GetTargets() if tt.HasAPI(UsdPhysics.FilteredPairsAPI) else []
        out["filtered_pairs"] = [str(t) for t in fp]
        for n in FILTERED:
            if not any(str(t).rstrip("/").split("/")[-1] == n or f"/{n}/" in str(t) + "/" for t in fp):
                problems.append(f"{TURNTABLE}: no filtered pair with {n}")
    j = stage.GetPrimAtPath(TURNTABLE_JOINT)
    if not j or not j.IsA(UsdPhysics.RevoluteJoint):
        problems.append(f"{TURNTABLE_JOINT}: no revolute joint")
    else:
        rj = UsdPhysics.RevoluteJoint(j)
        b0 = [str(t) for t in rj.GetBody0Rel().GetTargets()]
        b1 = [str(t) for t in rj.GetBody1Rel().GetTargets()]
        axis = rj.GetAxisAttr().Get()
        out["joint"] = dict(body0=b0, body1=b1, axis=str(axis))
        if b0 or b1 != [TURNTABLE] or str(axis) != "Z":
            problems.append(f"{TURNTABLE_JOINT}: body0 {b0} (want world), body1 {b1} (want {TURNTABLE}), axis {axis}")
        if not j.HasAPI(UsdPhysics.DriveAPI, "angular"):
            problems.append(f"{TURNTABLE_JOINT}: no angular drive")
        else:
            d = UsdPhysics.DriveAPI(j, "angular")
            stiff, damp = d.GetStiffnessAttr().Get(), d.GetDampingAttr().Get()
            out["drive"] = dict(stiffness=None if stiff is None else float(stiff),
                                damping=None if damp is None else float(damp),
                                max_force=None if d.GetMaxForceAttr().Get() is None else float(d.GetMaxForceAttr().Get()))
            if stiff is None or float(stiff) != 0.0:
                problems.append(f"{TURNTABLE_JOINT}: drive stiffness {stiff}, a pure velocity drive needs 0")
            if damp is None or not float(damp) > 0.0:
                problems.append(f"{TURNTABLE_JOINT}: drive damping {damp}, must be > 0")
            elif float(damp) != float(damping_expected):
                problems.append(f"{TURNTABLE_JOINT}: the campus authors damping {float(damp):g}, the run asks for "
                                f"{float(damping_expected):g} (D14): refused, the campus value is not overridden")
    hall = stage.GetPrimAtPath(HALL)
    poles = {}
    for n in POLE_NAMES:
        # The campus (Blender USD export) writes each pole as an Xform with a Mesh child of the same name
        # (v0.6.6: /World/CalibrationHall/CalUSPole_A/CalUSPole_A, checked with pxr 2026-12-17): a prim nested in a
        # prim of the same name is part of that pole. Two separate (not nested) prims of the name are still refused.
        named = [p for p in Usd.PrimRange(hall) if p.GetName() == n] if hall else []
        prims = [p for p in named if not any(a.GetName() == n for a in _ancestors(p))]
        if len(prims) != 1:
            problems.append(f"pole {n}: {len(prims)} separate prims named so under {HALL}")
            continue
        cols = [str(p.GetPath()) for p in Usd.PrimRange(prims[0]) if p.HasAPI(UsdPhysics.CollisionAPI)]
        if not cols:
            problems.append(f"pole {n}: no collider (CAL-P5)")
        poles[n] = dict(path=str(prims[0].GetPath()), colliders=cols)
    out["poles"] = poles
    if problems:
        raise RoomRefused("campus without the v0.6.6 calibration content: " + "; ".join(problems))
    return out


def load_rig(rig_path, compat_path) -> dict:
    """S's rig loader and validator, as the runtime session runs them (sim/session.py:121-144), before Kit. Radar is
    refused (user decision 2026-12-16). Returns dict(rig, pins, vehicle, profiles, issues, sha256)."""
    from mybots_runtime import pins as pins_mod
    from mybots_runtime.profiles import ProfileTable
    from mybots_runtime.rig.model import Rig
    from mybots_runtime.rig.validate import errors as rig_errors, simulation_blockers, validate as rig_validate
    from mybots_runtime.vehicle.release import VehicleRelease
    rig_path = Path(rig_path)
    from mybots_runtime.rig.model import RigRefused
    try:
        rig = Rig.load(rig_path)
    except RigRefused as e:                                   # radar, ultrasonic, an evidence-only rig (2026-12-22)
        raise RoomRefused(f"rig {rig_path}: {e}") from None
    try:
        P = pins_mod.Pins.for_rig(rig, compat_path)
    except pins_mod.VehicleNotInstalled as e:
        raise RoomRefused(f"rig {rig_path}: {e}") from None
    radar = [s.id for s in rig.sensors if s.enabled and "radar" in str(s.type).lower()]
    if radar:
        raise RoomRefused(f"rig {rig_path}: radar not available in this version ({', '.join(radar)})")
    veh = VehicleRelease.from_pin(P.vehicle)
    prof = ProfileTable.load(P.isaac_version)
    issues = rig_validate(rig, veh, prof, P.vehicle.tag)
    errs = rig_errors(issues)
    if errs:
        raise RoomRefused("rig invalid: " + "; ".join(f"{i.where}: {i.message}" for i in errs))
    blockers = simulation_blockers(rig, veh, prof, 30)
    if blockers:
        raise RoomRefused("rig cannot be simulated: " + "; ".join(blockers))
    return dict(rig=rig, pins=P, vehicle=veh, profiles=prof, issues=[f"{i.level} {i.code}: {i.message}" for i in issues],
                sha256=hashlib.sha256(rig_path.read_bytes()).hexdigest(), path=str(rig_path))


ULTRASONIC_OPTIONS = ("raycast", "acoustic")


def ultrasonic_option(text: str | None) -> tuple:
    """--ultrasonic: empty -> (). v0.2.0 (user decision 2026-12-22: the room records cameras and the lidar only):
    - "raycast" is refused: NVIDIA Physics Raycast was removed; the judged Raycast room runs are evidence and are not
      repeated;
    - "acoustic" is refused unless this process was started through the internal entry
      (tools/internal/acoustic_v030.py, v0.3.0 work, never delivered)."""
    if not text:
        return ()
    out = tuple(t.strip() for t in text.split(",") if t.strip())
    bad = [t for t in out if t not in ULTRASONIC_OPTIONS]
    if bad or len(set(out)) != len(out):
        raise RoomRefused(f"--ultrasonic {text!r}: allowed {ULTRASONIC_OPTIONS}, each once")
    from mybots_runtime.rig import sensor_types
    if "raycast" in out:
        raise RoomRefused(f"--ultrasonic {text!r}: {sensor_types.RAYCAST_REMOVED_MESSAGE}")
    if "acoustic" in out and not sensor_types.acoustic_internal():
        raise RoomRefused(f"--ultrasonic {text!r}: {sensor_types.ACOUSTIC_MESSAGE}")
    return out
