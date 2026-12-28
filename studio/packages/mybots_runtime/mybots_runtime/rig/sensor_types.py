"""Sensor type registry: the one place that says which sensor types exist and what a rig may do with each. Pure Python.

v0.2.0 ships cameras and the roof lidar only (user decision 2026-12-22, verbatim: "v0.2.0 ships with cameras and the
roof lidar only. This changes the earlier plan to include ultrasonic."). Record of the earlier ultrasonic work:
docs/v020_sensors/ULTRASONIC_V020_RECORD.md.

Rig sensor types and mount categories are different things. A vehicle mount has a CATEGORY, read from its slot id
(camera, lidar, radar, ultrasonic). A rig sensor has a TYPE. Each type goes on mounts of exactly one category.

THE STATE (one per type, ``RIG_STATE`` below):
- ``ON``       usable: camera, lidar.
- ``PLANNED``  shown in the picker greyed out and NOT selectable, with the text ``PLANNED_TEXT`` (exactly "Not available
               in v0.2.0. Planned for v0.3.0."): radar and ultrasonic_acoustic (NVIDIA RTX Acoustic). Only these two have
               this state (user decision 2026-12-22: "Only these two get this exception. All other unverified sensors
               stay removed."). A rig file, an import, the command line and the runtime refuse them.
- ``REMOVED``  removed from the product: ultrasonic_raycast (NVIDIA Physics Raycast; user decision 2026-12-22: "remove
               it from the product completely ... It is a distance sensor, not an ultrasonic one. Old rigs that use it
               are refused with a clear message."). Not in the picker, not in the rig schema; a rig that names it is
               refused with ``RAYCAST_REMOVED_MESSAGE``.
- ``OFF``      (any other name) an unknown type (validate code "type").

THE INTERNAL SWITCH (exactly one, for ultrasonic_acoustic only): ``_ACOUSTIC_INTERNAL`` below. The Acoustic code stays
in the repository for v0.3.0 but is unreachable for users. The switch starts False in every process and can be set only
by ``enable_acoustic_internal``, which works only when called from the internal-tool entry
``tools/internal/acoustic_v030.py``:
- that file is not on the delivery list (data/delivery_include.txt; tools/check_delivery.py also fails every path
  containing "/internal/"), so it does not exist in a release build and the call raises ``SensorNotAvailable``;
- the caller is checked by file (the calling frame must be that file), so no other module, rig, project file, command
  line option or environment variable can set it: this module reads no environment variable and no file content;
- with the switch on, ultrasonic_acoustic is usable in that process only (rig load, validation, the Acoustic adapter,
  the format-4 writer). The Studio picker does not read the switch: the entry stays greyed out.
Radar has no switch. ultrasonic_raycast has no switch.

WHAT THE SWITCH DOES NOT GUARD AGAINST (review 2026-12-22, CONFIRMED by test): it closes every USER route (Studio,
rig file, import, command line, environment variable, project file). It is not a barrier against someone who writes
Python: the Acoustic modules are delivered with the package (packages/**), and code can set this module's variable
``_ACOUSTIC_INTERNAL`` itself, create a file ``tools/internal/acoustic_v030.py`` in a release, or compile
a call under that file's name. "Cannot be set in a release build" therefore means: by no user route. Leaving the
Acoustic modules out of the delivery would close this too; that is a question for the user (docs/v020_sensors/
RELEASE_STATUS.md).
"""
from __future__ import annotations

import sys
from dataclasses import dataclass, field
from pathlib import Path
from types import MappingProxyType
from typing import List, Optional, Tuple

OFF, ON, PLANNED, REMOVED = "off", "on", "planned", "removed"

# ----------------------------------------------------------------------------------------------------------------------
# THE STATE: one line per type. Change only with user approval (see the module docstring).
RIG_STATE = MappingProxyType({                # read-only: no code path can change a state at run time
    "camera": ON,
    "lidar": ON,
    "radar": PLANNED,                  # user decision 2026-12-22: greyed out, planned for v0.3.0
    "ultrasonic_acoustic": PLANNED,    # user decision 2026-12-22: greyed out, planned for v0.3.0 (code kept, internal)
    "ultrasonic_raycast": REMOVED,     # user decision 2026-12-22: removed from the product completely
})
# ----------------------------------------------------------------------------------------------------------------------

VERSION = "v0.2.0"
PLANNED_TEXT = "Not available in v0.2.0. Planned for v0.3.0."          # user decision 2026-12-22, exact text
RADAR_LABEL = "Radar"
ACOUSTIC_LABEL = "Ultrasonic (NVIDIA RTX Acoustic)"
RAYCAST_LABEL = "NVIDIA Physics Raycast"
RADAR_MESSAGE = f"{RADAR_LABEL}: {PLANNED_TEXT}"
ACOUSTIC_MESSAGE = f"{ACOUSTIC_LABEL}: {PLANNED_TEXT}"
RAYCAST_REMOVED_MESSAGE = (f"{RAYCAST_LABEL} (rig type ultrasonic_raycast) was removed in {VERSION}: it is a distance "
                           f"sensor, not an ultrasonic one. A rig that uses it cannot be opened in {VERSION}; remove the "
                           f"sensor from the rig file.")

# Mount categories, in the order the slot markers have always been tested (mount_type, release.category_of).
# vehicle_list: where VehicleRelease.load puts the slots: "mounts", or "ultrasonics" (loaded with their range spec).
MOUNT_CATEGORIES = (("lidar", "_lidar", "mounts"), ("camera", "_cam", "mounts"), ("radar", "_rad", "mounts"),
                    ("ultrasonic", "_us", "ultrasonics"))


class SensorNotAvailable(ValueError):
    """A sensor type that is not in this version was asked for (rig, import, command line or a direct runtime call)."""


@dataclass(frozen=True)
class SensorType:
    name: str
    mount_category: str         # the only mount category this type goes on
    rate_choices: bool          # the mount panel offers rate buttons and simulation_blockers checks the rate
    rtx_output: bool            # "Show RTX output" in the mount panel is enabled (when the type is ON)
    label: str = ""             # the name shown to the user
    refused_message: str = ""   # refusal text while the type is PLANNED or REMOVED
    profiles: Tuple[dict, ...] = field(default_factory=tuple)   # internal: entries of types with no profile table


# ---- the kept NVIDIA RTX Acoustic entry (internal, v0.3.0) -------------------------------------------------------------
# Not in the product's profile table unless the internal switch is on (profiles.ProfileTable). The profile carries no
# ranges or angles: those come from the vehicle mount or from the cited NVIDIA file, through the Acoustic adapter.
VALEO_USV_222 = ("/opt/IsaacSim/extscache/omni.sensors.nv.common-3.0.0+00c488ae.lx64.r.cp312/data/acoustic/wpm_acoustic/"
                 "Valeo_USV_222.json")
VALEO_USV_222_SHA256 = "54c24e23a21cef92b4b5e4fe69027ac09e626969e547158f1d7b02ebe1d54bb9"

ULTRASONIC_ACOUSTIC_PROFILE = dict(
    type="ultrasonic_acoustic", name="Valeo_USV_222", source="isaac_rtx", isaac="6.1.0",
    display_name="NVIDIA RTX Acoustic (wave model, raw echo)", vendor="NVIDIA",
    hint="NVIDIA's sound simulation with NVIDIA's Valeo_USV_222 settings. Records echo waveforms; the distance is our "
         "time-of-flight step on them, not an NVIDIA output.",
    nvidia="isaacsim.sensors.experimental.rtx Acoustic (OmniSensorGenericAcousticWpmAPI): "
           "/opt/IsaacSim/exts/isaacsim.sensors.experimental.rtx/isaacsim/sensors/experimental/rtx/impl/acoustic.py:34",
    config_file=VALEO_USV_222, config_sha256=VALEO_USV_222_SHA256,
)

TYPES = {
    "camera": SensorType("camera", "camera", rate_choices=True, rtx_output=True, label="Camera"),
    "lidar": SensorType("lidar", "lidar", rate_choices=True, rtx_output=True, label="Lidar"),
    "radar": SensorType("radar", "radar", rate_choices=False, rtx_output=False, label=RADAR_LABEL,
                        refused_message=RADAR_MESSAGE),
    "ultrasonic_acoustic": SensorType(
        "ultrasonic_acoustic", "ultrasonic", rate_choices=False, rtx_output=False, label=ACOUSTIC_LABEL,
        refused_message=ACOUSTIC_MESSAGE, profiles=(ULTRASONIC_ACOUSTIC_PROFILE,)),
    "ultrasonic_raycast": SensorType(
        "ultrasonic_raycast", "ultrasonic", rate_choices=False, rtx_output=False, label=RAYCAST_LABEL,
        refused_message=RAYCAST_REMOVED_MESSAGE),
}

# ---- THE INTERNAL SWITCH (see the module docstring) ---------------------------------------------------------------------
REPO = Path(__file__).resolve().parents[4]
INTERNAL_ENTRY = REPO / "tools" / "internal" / "acoustic_v030.py"       # not delivered: absent in a release build
_ACOUSTIC_INTERNAL = False


def acoustic_internal() -> bool:
    """True only in a process started through the internal-tool entry (tools/internal/acoustic_v030.py)."""
    return _ACOUSTIC_INTERNAL


def enable_acoustic_internal() -> None:
    """Make ultrasonic_acoustic usable in THIS process. Callable only from tools/internal/acoustic_v030.py; raises
    SensorNotAvailable for every other caller and in a release build (where that file does not exist)."""
    global _ACOUSTIC_INTERNAL
    caller = Path(sys._getframe(1).f_code.co_filename)
    try:
        ok = INTERNAL_ENTRY.is_file() and caller.resolve() == INTERNAL_ENTRY.resolve()
    except OSError:
        ok = False
    if not ok:
        raise SensorNotAvailable(f"{ACOUSTIC_MESSAGE} (the internal switch can be set only by "
                                 f"tools/internal/acoustic_v030.py, which is not part of a release)")
    _ACOUSTIC_INTERNAL = True


def disable_acoustic_internal() -> None:
    """Turn the internal switch off again (always allowed: off is the product state). Used by tests."""
    global _ACOUSTIC_INTERNAL
    _ACOUSTIC_INTERNAL = False


def require_acoustic_internal(what: str) -> None:
    """Guard of every Acoustic entry (adapter, streams, writer): refuses unless the internal switch is on."""
    if not _ACOUSTIC_INTERNAL:
        raise SensorNotAvailable(f"{what}: {ACOUSTIC_MESSAGE}")


# ---- queries --------------------------------------------------------------------------------------------------------
def state(type_: str) -> str:
    return RIG_STATE.get(type_, OFF)


def usable(type_: str) -> bool:
    """A rig may carry a sensor of this type: ON, or ultrasonic_acoustic inside an internal-tool process."""
    return state(type_) == ON or (type_ == "ultrasonic_acoustic" and _ACOUSTIC_INTERNAL)


def rig_types() -> Tuple[str, ...]:
    """Types the rig schema names (ON or PLANNED), in registry order: camera, lidar, radar, ultrasonic_acoustic. The
    removed ultrasonic_raycast is not a schema type; refusal() still names it so that an old rig gets a clear message."""
    return tuple(t for t in TYPES if state(t) in (ON, PLANNED))


def known_types() -> Tuple[str, ...]:
    """Every name the registry can give a message for (rig_types() plus the removed types)."""
    return tuple(TYPES)


def refusal(type_: str) -> Optional[Tuple[str, str]]:
    """(code, message) for a type a rig may not use in this version, else None. Codes: "<type>_unsupported" for a
    PLANNED type, "<type>_removed" for a REMOVED type."""
    if not isinstance(type_, str) or type_ not in TYPES or usable(type_):
        return None
    st = state(type_)
    if st == PLANNED:
        return f"{type_}_unsupported", TYPES[type_].refused_message
    if st == REMOVED:
        return f"{type_}_removed", TYPES[type_].refused_message
    return None


# Other spellings of the names of the PLANNED and REMOVED types (review 2026-12-22, 3.1 nit 5): not rig types (the
# schema and validation still call them unknown), but a rig file that writes one is told the v0.2.0 text, not only
# "unknown sensor type". Compared without case and outer spaces. "ultrasonic" is read as RTX Acoustic. Spellings of
# camera and lidar are NOT here: nothing changes for them.
_OTHER_SPELLINGS = MappingProxyType({
    "radar": "radar",
    "ultrasonic": "ultrasonic_acoustic", "acoustic": "ultrasonic_acoustic", "ultrasonic_acoustic": "ultrasonic_acoustic",
    "raycast": "ultrasonic_raycast", "ultrasonic_raycast": "ultrasonic_raycast",
})


def rig_dict_refusals(d: dict) -> List[str]:
    """Why a rig document cannot be opened because of its sensor types (empty: it can). One line per sensor, naming
    the sensor, its mount, the sensor type's label and the version. A type written in another spelling of a PLANNED
    or REMOVED type's name ("Radar", "ultrasonic", "raycast", "acoustic"; _OTHER_SPELLINGS) is refused with that
    type's text and the spelling found."""
    out = []
    for s in ((d or {}).get("sensors") or []):
        if not isinstance(s, dict):
            continue
        t = s.get("type", "")
        if not isinstance(t, str):                       # a damaged file: refused cleanly, never a TypeError
            from mybots_runtime.rig.model import TEXT_KIND, _shown   # bug 84: the value and its kind, as kind_refusals
            out.append(f"sensor '{s.get('id', '?')}' on mount '{s.get('mount', '?')}': type {_shown(t)} is not "
                       f"possible; it must be {TEXT_KIND}")
            continue
        ref = refusal(t)
        if ref:
            out.append(f"sensor '{s.get('id', '?')}' on mount '{s.get('mount', '?')}': {ref[1]}")
        elif t not in TYPES:
            meant = _OTHER_SPELLINGS.get(t.strip().lower())
            ref = refusal(meant) if meant else None
            if ref:
                out.append(f"sensor '{s.get('id', '?')}' on mount '{s.get('mount', '?')}': sensor type '{t}' is not a "
                           f"rig type (read as '{meant}'). {ref[1]}")
    return out


def has_rate_choices(type_: str) -> bool:
    t = TYPES.get(type_)
    return bool(t and t.rate_choices)


def shows_rtx_output(type_: str) -> bool:
    t = TYPES.get(type_)
    return bool(t and t.rtx_output and state(type_) == ON)


def mount_category(type_: str) -> Optional[str]:
    """The mount category a sensor type goes on (None for an unknown type)."""
    t = TYPES.get(type_)
    return t.mount_category if t else None


def types_for_mount(category: str) -> Tuple[str, ...]:
    """Usable rig types that go on mounts of `category` (v0.2.0: camera -> camera, lidar -> lidar, nothing else)."""
    return tuple(t for t in TYPES if usable(t) and TYPES[t].mount_category == category)


def picker_types(category: str) -> Tuple[str, ...]:
    """Types the Studio picker lets the user choose on a mount of `category`: state ON only. The internal switch is
    not read here: the picker never offers ultrasonic_acoustic or radar."""
    return tuple(t for t in TYPES if state(t) == ON and TYPES[t].mount_category == category)


def greyed_types() -> Tuple[str, ...]:
    """The picker's greyed-out, not selectable entries (state PLANNED): radar and ultrasonic_acoustic, nothing else."""
    return tuple(t for t in TYPES if state(t) == PLANNED)


def builtin_profiles() -> Tuple[dict, ...]:
    """Profile entries of usable types that have no generated profile table: none in the product; the kept RTX
    Acoustic entry only inside an internal-tool process."""
    return tuple(p for t in TYPES if usable(t) for p in TYPES[t].profiles)


def mount_type(slot_id: str) -> Optional[str]:
    """Mount category of a vehicle slot, from its slot id (the vehicle releases name them so)."""
    s = slot_id or ""
    return next((c for c, marker, _ in MOUNT_CATEGORIES if marker in s), None)


def vehicle_mount_category(slot_id: str) -> Optional[str]:
    """VehicleRelease.load's category for a frames.json slot loaded into `mounts` (ultrasonic heads are loaded
    separately into `ultrasonics`, with their range spec)."""
    c = mount_type(slot_id)
    return c if c is not None and dict((k, v) for k, _, v in MOUNT_CATEGORIES)[c] == "mounts" else None


def takes_rig_sensor(vehicle, slot_id: str) -> bool:
    """A mount that can carry a rig sensor in this version: a mount whose category has a usable type (camera and lidar
    mounts). Radar mounts and ultrasonic heads are shown for information only."""
    m = rig_mount(vehicle, slot_id)
    return m is not None and bool(types_for_mount(m.category))


def rig_mount(vehicle, slot_id: str):
    """The vehicle Mount a rig sensor on `slot_id` would sit on, or None (unknown slot, or an ultrasonic head while no
    ultrasonic type is usable: always in the product, usable only inside an internal-tool process)."""
    m = vehicle.mounts.get(slot_id)
    if m is not None:
        return m
    us = (getattr(vehicle, "ultrasonics", None) or {}).get(slot_id)
    if us is not None and types_for_mount("ultrasonic"):
        return us[0]
    return None
