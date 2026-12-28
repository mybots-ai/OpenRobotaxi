"""Rig validation (built-in; Isaac's Python has no jsonschema). Rules: docs/DESIGN.md section 2.4.

``validate(rig, vehicle, profiles, pinned_vehicle_tag)`` returns a list of :class:`Issue`. Errors block Save and Drive;
warnings never block saving. Wherever a rig is displayed (Studio, CLI), its warnings are shown; in particular
``mount_documented_exception`` (a mount that is blind in simulation; still selectable). Sensor types that are not in
this version are errors (radar and NVIDIA RTX Acoustic: "Not available in v0.2.0. Planned for v0.3.0."; NVIDIA Physics
Raycast: removed; user decision 2026-12-22). Design mounts only (owner decision
2026-12-15): a sensor goes only on a mount of its own type, at the mount's design pose, and a rig has one lidar. ``simulation_blockers`` lists what refuses a simulation run.
"""
from __future__ import annotations


import re
from dataclasses import dataclass
from typing import List, Optional

from mybots_runtime import supported as _supported
from mybots_runtime.rig import sensor_types as _types
from mybots_runtime.rig.model import PROFILE_SOURCES, SCHEMA, SENSOR_TYPES, Rig
from mybots_runtime.rig.sensor_types import RADAR_MESSAGE  # noqa: F401  (radar refusal text, user decision 2026-12-22)
ID_RE = re.compile(r"^[a-z0-9_]+$")

# K-5 (user decision 2026-12-19): the f01 own-car text. Not a product message any more: RTX Acoustic is not selectable in
# v0.2.0 (user decision 2026-12-22), so the warning `acoustic_f01_unreliable` was removed with it. The text is kept
# here for v0.3.0 (f01 self-echo is on docs/V030_LIST.md) and in docs/v020_sensors/ULTRASONIC_V020_RECORD.md.
ACOUSTIC_F01_MOUNT = "f01_us_slot"
ACOUSTIC_F01_MESSAGE = ("With RTX Acoustic, the front-centre head f01 receives an echo from its own car body at ~0.21 m in "
                        "most scenes; its readings can be wrong by up to 3.3 m. f01 Acoustic readings are not reliable in "
                        "v0.2.0.")


@dataclass(frozen=True)
class Issue:
    level: str          # "error" | "warning"
    code: str
    where: str          # "rig" or "sensors[<i>]:<id>"
    message: str


def _err(out, code, where, msg):
    out.append(Issue("error", code, where, msg))


def _warn(out, code, where, msg):
    out.append(Issue("warning", code, where, msg))


def validate(rig: Rig, vehicle=None, profiles=None, pinned_vehicle_tag: Optional[str] = None) -> List[Issue]:
    out: List[Issue] = []
    if rig.schema != SCHEMA:
        _err(out, "schema", "rig", f"unsupported schema '{rig.schema}' (expected '{SCHEMA}')")
    if not rig.name:
        _err(out, "name", "rig", "rig has no name")
    if not rig.vehicle.get("tag"):
        _err(out, "vehicle_tag", "rig", "rig does not record the vehicle release (vehicle.tag)")
    elif pinned_vehicle_tag and rig.vehicle.get("tag") != pinned_vehicle_tag:
        _err(out, "vehicle_mismatch", "rig",
             f"rig was made for vehicle {rig.vehicle.get('tag')} but {pinned_vehicle_tag} is pinned; re-validate the rig "
             f"against {pinned_vehicle_tag} (mounts and poses) and update vehicle.tag")
    lidars = [s.id for s in rig.sensors if s.type == "lidar"]
    if len(lidars) > 1:
        _err(out, "lidar_count", "rig", f"{len(lidars)} lidars ({', '.join(lidars)}): a rig has one lidar, on the roof lidar mount")
    seen_ids, seen_mounts = set(), {}
    for i, s in enumerate(rig.sensors):
        w = f"sensors[{i}]:{s.id or '?'}"
        if not ID_RE.match(s.id or ""):
            _err(out, "sensor_id", w, "sensor id must be lowercase letters, digits and '_'")
        if s.id in seen_ids:
            _err(out, "duplicate_id", w, f"duplicate sensor id '{s.id}'")
        seen_ids.add(s.id)
        ref = _types.refusal(s.type)                      # PLANNED (radar, RTX Acoustic) or REMOVED (Physics Raycast)
        if ref:
            _err(out, ref[0], w, ref[1])                  # the one reason; no profile or mount check for a sensor that
            continue                                      # cannot be in a rig (its profile is not in the table either)
        elif s.type not in SENSOR_TYPES:
            _err(out, "type", w, f"unknown sensor type '{s.type}'")
            continue
        # ---- mount
        if s.mount in seen_mounts:
            _err(out, "mount_taken", w, f"mount '{s.mount}' already has sensor '{seen_mounts[s.mount]}' (one sensor per mount)")
        seen_mounts[s.mount] = s.id
        if vehicle is not None:
            m = _types.rig_mount(vehicle, s.mount)       # rig mounts (ultrasonic heads only inside an internal-tool process)
            if m is None:
                _err(out, "mount_unknown", w, f"mount '{s.mount}' does not exist on the pinned vehicle release")
            else:
                exc = getattr(vehicle, "mount_exceptions", {}).get(s.mount)
                if exc is not None:                       # selectable and saveable; only simulation is refused
                    _warn(out, "mount_documented_exception", w, documented_exception_message(s.mount, exc))
                cat = _types.mount_category(s.type)
                if m.category != cat:                     # design mounts only (owner 2026-12-15): no way around it
                    _err(out, "mount_category", w, f"a {s.type} goes only on a {cat} mount; '{s.mount}' is a {m.category} mount")
        # ---- profile
        src = s.profile.get("source")
        if src not in PROFILE_SOURCES:
            _err(out, "profile_source", w, f"profile.source must be one of {PROFILE_SOURCES}")
        elif src == "design_placeholder":
            _warn(out, "placeholder", w, "design placeholder: coverage only, no RTX sensor will be created at Drive")
        elif _supported.refusal(s.type, s.profile):            # V11-supported (before the table lookup: clear message)
            _err(out, "profile_not_supported", w, f"{_supported.refusal(s.type, s.profile)} (sensor {s.id}, mount {s.mount})")
        elif profiles is not None:
            p = profiles.get(src, s.type, s.profile.get("name", ""))
            if p is None:
                _err(out, "profile_unknown", w, f"no {s.type} profile '{s.profile.get('name')}' ({src}) for Isaac "
                                                f"{profiles.isaac_version}")
            else:
                if s.profile.get("isaac") and s.profile["isaac"] != profiles.isaac_version:
                    _err(out, "profile_isaac", w, f"profile is for Isaac {s.profile['isaac']}, running {profiles.isaac_version}")
                for k, v in s.params.items():
                    rule = p.overridable.get(k)
                    if rule is None:
                        _err(out, "param_not_overridable", w, f"parameter '{k}' cannot be overridden for {p.name}")
                        continue
                    lo, hi = rule.get("min"), rule.get("max")
                    if k == "rate_hz" and isinstance(hi, (int, float)):
                        # any-rate (2026-11-26): a camera may run up to its profile's own rate (the table's max of 60 Hz
                        # predates any-rate); never above the physics rate. Round-5 G2 bug: owl / rsd455 refused.
                        from mybots_runtime.sim.timing import PHYSICS_HZ
                        hi = min(max(hi, float(p.rate_hz or 0)), PHYSICS_HZ)
                    vals = v if isinstance(v, (list, tuple)) else [v]
                    los = lo if isinstance(lo, (list, tuple)) else [lo] * len(vals)
                    his = hi if isinstance(hi, (list, tuple)) else [hi] * len(vals)
                    if not all(isinstance(x, (int, float)) for x in vals) or len(los) != len(vals):
                        _err(out, "param_type", w, f"parameter '{k}' has the wrong shape/type")
                    elif any((a is not None and x < a) or (b is not None and x > b) for x, a, b in zip(vals, los, his)):
                        _err(out, "param_range", w, f"parameter '{k}'={v} outside [{lo}, {hi}]")
                if p.example:
                    _warn(out, "example_profile", w, f"'{p.name}' is an NVIDIA example configuration, not a product")
                if s.type == "camera" and src == "isaac_rtx":
                    from mybots_runtime.sensors.lens import SUBSTITUTE, lens_of
                    ln = lens_of(src, p.name, profiles.isaac_version)
                    if ln["simulated_as"] == SUBSTITUTE:       # never substitute silently (owner decision 2026-11-22)
                        _warn(out, "lens_model_not_applied", w,
                              f"'{p.name}': lens model '{ln['model']}' is not applied yet - simulated as a pinhole with "
                              f"the profile's {p.hfov_deg:.0f} deg horizontal FOV")
                if s.type == "camera" and not p.raw.get("validated_rgb", True):
                    _warn(out, "camera_unvalidated", w, f"'{p.name}' RGB output has not been validated on Isaac "
                                                        f"{profiles.isaac_version}")
    return out


def documented_exception_message(mount: str, exc: dict) -> str:
    return (f"mount '{mount}' is blind in simulation on this vehicle: "
            f"vehicle mount check {exc.get('status')}: {exc.get('reason')} Running a simulation with this rig is refused.")


CONTROL_HZ = 30          # the runtime's control rate: sensors are sampled every N control ticks


def sensor_rate_hz(s, profiles=None) -> float:
    """The rate the runtime simulates a sensor at: the rig's rate_hz, else the profile's, else 10 Hz."""
    p = None
    if profiles is not None:
        try:
            p = profiles.get(s.profile.get("source", ""), s.type, s.profile.get("name", ""))
        except Exception:                                   # noqa: BLE001
            p = None
    return float(s.params.get("rate_hz", (getattr(p, "rate_hz", None) if p else None) or 10))


def simulation_blockers(rig: Rig, vehicle, profiles=None, control_hz: int = CONTROL_HZ) -> List[str]:
    """Reasons a rig cannot be simulated even though it is valid to edit and save:
    - enabled sensors on mounts that are documented exceptions of the vehicle's mount check (blind in simulation);
    - (with `profiles`) a lidar whose rig rate_hz differs from its profile's fixed scan rate, or a rate outside
      0 < rate <= P (any other rate runs on the rig's render grid since 2026-11-26).
    Acceptance run 2026-11-23: the Studio saved a Hawk rig (profile 60 Hz) that the runtime then refused at start-up."""
    exc = getattr(vehicle, "mount_exceptions", {}) or {}
    out = [f"{s.id}: {documented_exception_message(s.mount, exc[s.mount])}"
           for s in rig.sensors if s.enabled and s.mount in exc]
    from mybots_runtime import supported
    for s in rig.sensors:                                   # V11-supported: only verified lidars exist (no override)
        r = supported.refusal(s.type, s.profile)
        if r:
            out.append(f"{s.id}: profile {r} (mount {s.mount})")
    if profiles is not None:
        for s in rig.sensors:
            if not s.enabled or not _types.has_rate_choices(s.type) or s.profile.get("source") == "design_placeholder":
                continue
            if any(b.startswith(f"{s.id}: profile ") for b in out):
                continue
            if s.type == "lidar" and s.profile.get("source") == "isaac_rtx":
                # A lidar's scan rate is fixed by its RTX profile; the rig's rate_hz would only change how often the
                # runtime samples it, so scans would no longer line up with ticks (2026-11-24).
                p = profiles.get(s.profile.get("source", ""), s.type, s.profile.get("name", ""))
                native = float(getattr(p, "rate_hz", None) or 0) if p else 0.0
                if native and "rate_hz" in s.params and abs(float(s.params["rate_hz"]) - native) > 1e-9:
                    out.append(f"{s.id}: a lidar's scan rate is fixed by its profile ({native:g} Hz); remove rate_hz "
                               f"({s.params['rate_hz']:g} Hz) from the rig")
                    continue
            rate = sensor_rate_hz(s, profiles)
            # any-rate timing (owner approval 2026-11-26): every rate up to the physics rate P is simulated on the
            # rig's render grid (mybots_runtime.sim.timing); the "rate must divide 30 Hz" rule is removed
            from mybots_runtime.sim.timing import PHYSICS_HZ
            if rate <= 0 or rate > PHYSICS_HZ + 1e-9:
                out.append(f"{s.id}: rate {rate:g} Hz is outside 0 < rate <= {PHYSICS_HZ} Hz (the physics rate)")
    return out


def mount_category_overrides(rig: Rig, vehicle) -> List[dict]:
    """Sensors placed on a mount of another category (written into run manifests). Always empty since the design-mount
    rules (2026-12-15); kept so the manifest field stays the same as in older recordings."""
    out = []
    for s in rig.sensors:
        m = _types.rig_mount(vehicle, s.mount) if vehicle is not None else None
        if m is not None and m.category != _types.mount_category(s.type):
            out.append(dict(sensor=s.id, mount=s.mount, mount_category=m.category, sensor_type=s.type,
                            reason=None))
    return out


def errors(issues: List[Issue]) -> List[Issue]:
    return [i for i in issues if i.level == "error"]
