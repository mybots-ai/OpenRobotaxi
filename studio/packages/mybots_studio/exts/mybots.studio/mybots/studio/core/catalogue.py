"""Sensor picker catalogue (owner decisions 2026-11-22, M5_SCREENS.md): every profile of the product's profile table
(since v0.1.1 only supported lidars: config/supported_lidars.json, GATES_V010 V11-supported; since v0.2.0 only supported
cameras: config/supported_cameras.json, user and lead decisions 2026-12-16), grouped vendor > sensor model > variants; NVIDIA example configurations in a separate "Examples" group; searchable.
The MyBots-defined generic (custom) camera is not offered (D4, user 2026-12-17: removed, not labelled;
core/removed_sensors).

v0.2.0 (user decision 2026-12-22: cameras and the roof lidar only): the picker also shows two greyed-out entries that
cannot be chosen, ultrasonic (NVIDIA RTX Acoustic) and radar, each with the text "Not available in v0.2.0. Planned for
v0.3.0." (``greyed_entries``). They are the only greyed entries; NVIDIA Physics Raycast is not listed at all."""
from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass, field
from typing import List, Optional

EXAMPLES_VENDOR = "NVIDIA (example)"


@dataclass
class Model:
    name: str
    variants: list = field(default_factory=list)          # Profile objects


@dataclass
class Group:
    title: str
    models: List[Model] = field(default_factory=list)
    examples: bool = False

    @property
    def count(self) -> int:
        return sum(len(m.variants) for m in self.models)


def model_of(p) -> str:
    return str(p.raw.get("config") or p.name)


def sensor_label(p, base: Optional[str] = None) -> str:
    """The name that identifies a sensor wherever a profile is named alone (user 2026-12-24, picture 41): a variant
    whose profile name does not name the sensor ("Profile06_9p0m_20p0Hz", SICK LRS4000 / microScan3 / MRS1000) gets
    its family from the profile table's `config`: "microScan3 - Profile06_9p0m_20p0Hz". Every other profile already
    names its sensor (LMS5xx..., OS1..., picoScan1xx..., hawk...) and is shown as before: `base` (the text the call
    site showed until now; default the profile name)."""
    name = str(p.name)
    fam = p.raw.get("config")
    if fam and p.raw.get("variant") and name.startswith("Profile"):
        return f"{fam} - {name}"
    return str(base or name)


def _match(p, q: str) -> bool:
    q = q.strip().lower()
    if not q:
        return True
    hay = " ".join(str(x) for x in (p.name, p.display_name, p.vendor, p.raw.get("config", ""))).lower()
    return all(tok in hay for tok in q.split())


@dataclass(frozen=True)
class GreyedEntry:
    """A picker row that is shown greyed out and can NOT be chosen (no profile, no action)."""
    type: str                   # rig type name (radar, ultrasonic_acoustic)
    label: str                  # "Radar", "Ultrasonic (NVIDIA RTX Acoustic)"
    text: str                   # exactly "Not available in v0.2.0. Planned for v0.3.0." (the runtime's; Developer mode)
    selectable: bool = False
    greyed: bool = True
    shown: str = "Coming in v0.3.0"   # B4 (user 2026-12-24): what the row says on screen


# B4 (user 2026-12-24): radar and ultrasonic say "Coming in v0.3.0" on screen; the runtime's PLANNED_TEXT ("Not
# available in v0.2.0. Planned for v0.3.0.", refusals, logs, CLI) stays as it is and Developer mode shows it.
COMING_TEXT = "Coming in v0.3.0"
GREYED_TITLE = "Coming in v0.3.0 (cannot be chosen yet)"


def coming_message(label: str, state=None) -> str:
    """"Radar: Coming in v0.3.0." on screen; the runtime's own message ("Radar: Not available in v0.2.0. Planned for
    v0.3.0.") in Developer mode."""
    if state is not None and getattr(state, "developer", False):
        from mybots_runtime.rig import sensor_types
        return f"{label}: {sensor_types.PLANNED_TEXT}"
    return f"{label}: {COMING_TEXT}."


def greyed_entries() -> List[GreyedEntry]:
    """The picker's greyed-out entries, the same on every mount: ultrasonic (NVIDIA RTX Acoustic) and radar (user
    decision 2026-12-22: "show both in the picker, greyed out, NOT selectable ... Only these two get this exception").
    Ultrasonic first, as in the decision."""
    from mybots_runtime.rig import sensor_types
    order = {"ultrasonic_acoustic": 0, "radar": 1}
    types = sorted(sensor_types.greyed_types(), key=lambda t: order.get(t, 9))
    return [GreyedEntry(t, sensor_types.TYPES[t].label, sensor_types.PLANNED_TEXT) for t in types]


def greyed_entries_for(mount_category: str) -> List[GreyedEntry]:
    """Screen fix 9 (2026-12-25): the "Sensor types" list of an information-only mount: only the greyed types that go
    on a mount of `mount_category` (a radar mount lists radar, an ultrasonic head the NVIDIA RTX Acoustic
    ultrasonic); the picker keeps both (greyed_entries)."""
    from mybots_runtime.rig import sensor_types
    return [e for e in greyed_entries() if sensor_types.mount_category(e.type) == mount_category]


def offered(profiles, mount_category: str) -> list:
    """Profiles the picker lets the user choose on a mount of `mount_category`: every profile of the usable types that
    go on it (mybots_runtime.rig.sensor_types; v0.2.0: cameras on camera mounts, lidars on the lidar mount, nothing on
    a radar mount or an ultrasonic head)."""
    from mybots_runtime.rig import sensor_types
    from .removed_sensors import is_removed
    types = sensor_types.picker_types(mount_category) if mount_category in [c for c, _, _ in sensor_types.MOUNT_CATEGORIES] \
        else (mount_category,)
    return [p for t in types for p in profiles.all(type_=t) if not is_removed(p.source)]   # D4


SUPPORTED_NOTE = "supported in this release (gate G2 verified); see docs/SUPPORTED_SENSORS.md"
# brand pass part B (S5): the note in the normal view; SUPPORTED_NOTE (with the document) in Developer mode. Last fixes
# 2026-12-25 (B row 13): without "(checked in the garage test)"; docs/SUPPORTED_SENSORS.md keeps that (gate G2)
SUPPORTED_NOTE_PLAIN = "Every sensor in this list is supported in this release."


def picker_note(mount_category: str, state=None) -> str:
    """The one-line note under the picker's search field. A mount with nothing to choose (radar mount, ultrasonic
    head) says so with the text of its greyed-out entry. With `state` outside Developer mode (what the screens draw,
    brand pass part B): the plain note, and "Coming in v0.3.0" for radar and ultrasonic (B4); without `state` (and in
    Developer mode) the texts as before."""
    from mybots_runtime.rig import sensor_types
    plain = state is not None and not getattr(state, "developer", False)
    if sensor_types.picker_types(mount_category):
        return SUPPORTED_NOTE_PLAIN if plain else SUPPORTED_NOTE
    mine = [e for e in greyed_entries() if sensor_types.mount_category(e.type) == mount_category]
    return ("; ".join(f"{e.label}: {e.shown + '.' if plain else e.text}" for e in mine)
            or "no sensor can be placed on this mount in this version")


def view_note(vehicle, vehicle_tag: str, mount: Optional[str], p, isaac_version: Optional[str] = None) -> Optional[str]:
    """The lidar view note of profile `p` when it is offered for, or sits on, `mount` of `vehicle` (user decision
    2026-12-22; core/view_notes.py, data/lidar_view_notes.json), or None. v0.2.0: the ten Ouster OS0 profiles on
    r01_lidar_slot of the OR68. Information only: nothing is allowed or refused by it. With `isaac_version`, a camera
    profile's note too (data/camera_notes.json, user decision 2026-12-25: v0.2.0, the Sensing 120 deg camera)."""
    from . import view_notes
    n = view_notes.note_for(getattr(vehicle, "name", ""), vehicle_tag, mount, getattr(p, "source", ""), getattr(p, "name", ""))
    if n:
        return n.text
    if isaac_version and getattr(p, "type", None) == "camera":
        return view_notes.camera_note_for(isaac_version, getattr(p, "source", ""), getattr(p, "name", ""))
    return None


def model_view_note(vehicle, vehicle_tag: str, mount: Optional[str], variants) -> Optional[str]:
    """The one note of a picker model whose variants ALL carry the same note: the picker then shows it once, under the
    model's name, instead of on every variant row. None when the variants differ or one has no note (then each row
    shows its own, `view_note`)."""
    notes = {view_note(vehicle, vehicle_tag, mount, p) for p in variants}
    return next(iter(notes)) if len(notes) == 1 and len(variants) > 1 else None


def build(profiles, sensor_type: str, query: str = "") -> List[Group]:
    """Groups for one mount category (= sensor type for camera and lidar): vendors (largest first), then Examples.
    (No "Generic" group since D4: the removed profiles are not offered.)"""
    vendors: "OrderedDict[str, OrderedDict[str, Model]]" = OrderedDict()
    examples = []
    for p in offered(profiles, sensor_type):
        if not _match(p, query):
            continue
        if p.vendor == EXAMPLES_VENDOR or p.example:
            examples.append(p)
        else:
            vendors.setdefault(p.vendor or "Other", OrderedDict()).setdefault(model_of(p), Model(model_of(p))).variants.append(p)
    out = [Group(v, list(ms.values()))
           for v, ms in sorted(vendors.items(), key=lambda kv: (-sum(len(m.variants) for m in kv[1].values()), kv[0]))]
    if examples:
        out.append(Group("Examples", [Model(p.name, [p]) for p in examples], examples=True))
    return out


def find(groups: List[Group], source: str, name: str):
    for g in groups:
        for m in g.models:
            for p in m.variants:
                if p.source == source and p.name == name:
                    return g, m, p
    return None


def specs_line(p, params: Optional[dict] = None, sim: Optional[dict] = None, state=None) -> str:
    """Specs of a profile. For a camera with `sim` (lens.camera_as_simulated): what the runtime renders - real resolution
    and FOV of the profile's lens, or of the pinhole it is simulated with. With `state` (the screens, brand pass part
    B: S16, S37) the lens model is said in plain words and a lidar line ends "(from the sensor profile)"; in Developer
    mode, and without `state`, the texts as before. Q11 (fix round 2026-12-26, the owner: "Yes."): the angles with the
    digits of the rows below them (core/sensor_panel: value_text, as Fact.text; a lidar's HFOV as its row,
    lidar_hfov_shown; an angle the runtime calculates to 2 decimals, as its row): they were whole degrees (":.0f",
    "HFOV 123 deg" above a row "122.84 deg"). No value changes, only how it is written."""
    from .sensor_panel import lidar_hfov_shown, value_text as num     # here, not on top: sensor_panel uses catalogue
    params = params or {}
    plain = state is not None and not getattr(state, "developer", False)
    if p.type == "camera" and sim is not None:
        rate = params.get("rate_hz", p.rate_hz)
        hf = round(float(sim["hfov_deg"]), 2) if sim["lens"] else sim["hfov_deg"]   # a lens: calculated (Q11)
        parts = [f"HFOV {num(hf)} deg", f"VFOV {num(round(float(sim['vfov_deg']), 2))} deg",
                 f"{sim['width']}x{sim['height']}", f"{rate:g} Hz" if rate else None]
        if plain:
            from .sensor_words import lens_words
            how = f"profile lens: {lens_words(sim['model'])}" if sim["lens"] else "pinhole"
        else:
            how = f"profile lens: {sim['model']}" if sim["lens"] else "pinhole"
        return "  ".join(x for x in parts if x) + f"  (as simulated, {how})"
    if p.type == "camera":
        hf = params.get("hfov_deg", p.hfov_deg)
        res = params.get("resolution") or (p.overridable.get("resolution", {}) or {}).get("default")
        rate = params.get("rate_hz", p.rate_hz)
        parts = [f"HFOV {num(hf)} deg" if hf else "HFOV ?", f"{res[0]}x{res[1]}" if res else None, f"{rate:g} Hz" if rate else None]
    else:
        hf = lidar_hfov_shown(p)                          # no 360 fallback: a missing angle is not confirmed (Q11:
        #                                                   the HFOV row's angle: 360 for a full ring, else the table's)
        vf = p.vfov_deg if p.vfov_deg is not None else (
            (p.raw.get("elevation_max_deg") or 0) - (p.raw.get("elevation_min_deg") or 0))
        parts = [f"HFOV {num(hf)} deg" if hf else "HFOV not confirmed", f"VFOV {num(vf)} deg", f"{p.near_m or 0:g}-{p.range_m or 0:g} m" if p.range_m else None,
                 f"{p.rate_hz:g} Hz" if p.rate_hz else None]
    return "  ".join(x for x in parts if x) + ("  (from the sensor profile)" if plain else "  (profile table)")


def mount_spec_line(vehicle, mount: str) -> str:
    """The head's own spec, loaded by VehicleRelease.load from the vehicle's sensors.json (min_range_m, max_range_m,
    rate_hz); shown for information (no ultrasonic sensor can be placed on a head in v0.2.0)."""
    us = getattr(vehicle, "ultrasonics", {}).get(mount)
    if not us:
        return "cone and range of the mount"
    spec = us[1]
    return f"{spec.min_m:.2f}-{spec.max_m:.2f} m, {spec.rate_hz:g} Hz (mount spec)"
