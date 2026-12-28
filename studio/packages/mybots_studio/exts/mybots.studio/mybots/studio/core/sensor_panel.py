"""Pure model of the redesigned Sensors settings panel and sensor picker (docs/ui/UI_REDESIGN_PROTOTYPE.md sections
3.3 and 3.4). No omni import: unit-tested offline (tests/unit/test_ui_sensor_panel.py).

Every number shown comes with its source. Camera and lidar values come only from the profile table the Studio
already loads (``data/sensor_profiles/isaac-<v>.json``, generated from NVIDIA's profile USDs), cited as file:line.
A missing value is shown as UNKNOWN, never replaced by a default (the old drawing paths keep their fallbacks,
``S/core/fov.py:32,40``; this module has none, a unit test checks it).

v0.2.0 (user decision 2026-12-22: cameras and the roof lidar only): no ultrasonic or radar sensor can be on a rig, so
this module has no span, zone or option text for them. A built-in ultrasonic head is shown for information with the
vehicle's own values (``head_facts``, labelled as OR68 vehicle data); the picker's two greyed-out entries come from
``core/catalogue.greyed_entries`` with the runtime's exact text.

The honesty texts of the classic inspector (``S/views.py`` ``Inspector._body``) are reproduced here word for word so
the redesigned panel shows the same statements.
"""
from __future__ import annotations

import functools
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Sequence, Tuple

from mybots_runtime.rig import sensor_types

UNKNOWN = "UNKNOWN"
# brand pass part B (S22): the honesty label without the file name (the file names stay in the Developer-mode sources)
VEHICLE_DATA = "OR68 vehicle data, not an NVIDIA value"
# brand pass part B (S19): the plain source of a number (the row tooltip); the file:line source in Developer mode
SRC_PROFILE = "NVIDIA sensor profile"
SRC_VEHICLE = "OR68 vehicle data"
SRC_HFOV = "calculated by us from NVIDIA's firing pattern (NVIDIA lidars have no horizontal-angle value)"
SRC_HFOV_NOT_CONFIRMED = "NOT CONFIRMED: source of this angle unknown"
REMOVED_PLAIN = ("The generic camera has been removed: it is not an NVIDIA profile and was not checked. Choose an NVIDIA "
                 "camera instead.")                    # S14 (the decision record, D4: Developer mode)


# ================================================================================================ sources
def _repo() -> Path:
    from mybots_runtime import profiles as P
    return P.REPO_ROOT


def _rel(p: Path) -> str:
    try:
        return Path(p).resolve().relative_to(_repo()).as_posix()
    except ValueError:
        return str(p)


def profile_table_path(isaac_version: str) -> Path:
    from mybots_runtime import profiles as P
    return P.DEFAULT_DIR / f"isaac-{isaac_version}.json"


@functools.lru_cache(maxsize=8)
def _lines(path: str) -> Tuple[str, ...]:
    try:
        return tuple(Path(path).read_text().splitlines())
    except OSError:
        return ()


def json_key_line(path, key: str, after: int = 0, before: Optional[int] = None) -> Optional[int]:
    """1-based line of the first `"key":` in a JSON file, searched in lines (after, before]."""
    lines = _lines(str(path))
    end = len(lines) if before is None else min(before, len(lines))
    needle = f'"{key}":'
    for i in range(after, end):
        if needle in lines[i]:
            return i + 1
    return None


def profile_field_line(isaac_version: str, type_: str, name: str, field_: str) -> Optional[int]:
    """The line of `field_` inside the entry (type_, name) of the profile table, or None."""
    path = profile_table_path(isaac_version)
    lines = _lines(str(path))
    want = f'"name": {json.dumps(name)},'
    for i, ln in enumerate(lines):
        if ln.strip() != want:
            continue
        start = i
        while start > 0 and lines[start].strip() != "{":
            start -= 1
        if f'"type": {json.dumps(type_)},' not in "\n".join(lines[start:i]):
            continue
        indent = len(lines[start]) - len(lines[start].lstrip())
        end = i
        while end < len(lines) and not (lines[end].strip() in ("}", "},") and len(lines[end]) - len(lines[end].lstrip()) == indent):
            end += 1
        return json_key_line(path, field_, start, end + 1)
    return None


@functools.lru_cache(maxsize=1024)
def profile_source(isaac_version: str, type_: str, name: str, field_: str) -> str:
    """"<file>:<line> (profile <name>, <field>)". Cached (click wall time, user decision 2026-12-19): the settings panel
    asks for about 20 of these per build and each scanned the profile table's lines (about 3-5 ms per build measured
    offline); the file is read once anyway (``_lines`` is cached), so the answer cannot change within a session."""
    ln = profile_field_line(isaac_version, type_, name, field_)
    rel = _rel(profile_table_path(isaac_version))
    return f"{rel}:{ln} (profile {name}, {field_})" if ln else f"{rel} (profile {name}, {field_}: not in the table)"


# ================================================================================================ facts
@dataclass(frozen=True)
class Fact:
    """One number shown in the settings panel: value (None = UNKNOWN), unit (always shown), where it comes from, and
    an honesty label (e.g. OR68 vehicle data, not an NVIDIA value)."""
    label: str
    value: Optional[float]
    unit: str
    source: str
    note: str = ""
    plain: str = ""              # the source in plain words (normal view); `source` (file:line) in Developer mode

    def tip_source(self, dev: bool = False) -> str:
        return self.source if dev or not self.plain else self.plain

    @property
    def known(self) -> bool:
        return self.value is not None

    @property
    def text(self) -> str:
        if self.value is None:
            return UNKNOWN
        return value_text(self.value)


def value_text(v) -> str:
    """A configured value as written in its file: no rounding to whole numbers or 2 decimals (an NVIDIA hfov_deg of
    359.92 must not read as a 360° rotary lidar; 0.0833 deg must not read as 0.08). Up to 6 decimals, trailing zeros
    dropped (6 significant digits below 1); whole numbers without a decimal point."""
    v = float(v)
    if abs(v - round(v)) < 1e-9:
        return f"{int(round(v))}"
    if abs(v) < 1.0:
        return f"{v:.6g}"
    return f"{v:.6f}".rstrip("0").rstrip(".")


def _num(x) -> Optional[float]:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def fov_facts(state, s) -> List[Fact]:
    """FOV, range and rate of the sensor `s` (camera or lidar) from its profile. Empty for other types."""
    if s is None or s.type not in ("camera", "lidar"):
        return []
    p = state.profile_of(s)
    if p is None:
        return [Fact("Profile", None, "", f"profile {s.profile.get('name', '?')} is not in the profile table",
                     plain="This sensor profile is not in the sensor profile list.")]
    v = state.profiles.isaac_version
    from .removed_sensors import REASON, is_removed
    if is_removed(p.source):                               # D4: removed, not labelled (a rig with it is not opened)
        return [Fact("Profile", None, "", f"{p.source}/{p.name}: {REASON}", plain=REMOVED_PLAIN)]
    src = lambda f: profile_source(v, p.type, p.name, f)    # noqa: E731
    nv = SRC_PROFILE
    hfov = lidar_hfov_fact(p, src) if p.type == "lidar" else Fact("HFOV", _num(p.hfov_deg), "deg", src("hfov_deg"), plain=nv)
    out = [hfov, Fact("VFOV", _num(p.vfov_deg), "deg", src("vfov_deg"), plain=nv)]
    if p.type == "camera":
        out = _camera_fov_facts(state, s, p, out, src)
        if not getattr(state, "developer", False):         # last fixes 2026-12-25 (B row 14, S20): the profile's VFOV
            out = [f for f in out if f.label not in (VFOV_TABLE_LABEL, HFOV_TABLE_LABEL)]   # (not rendered) in Developer mode only
    if p.type == "lidar":
        out += [Fact("Elevation min", _num(p.raw.get("elevation_min_deg")), "deg", src("elevation_min_deg"), plain=nv),
                Fact("Elevation max", _num(p.raw.get("elevation_max_deg")), "deg", src("elevation_max_deg"), plain=nv),
                Fact("Range", _num(p.range_m), "m", src("range_m"), plain=nv),
                Fact("Near", _num(p.near_m), "m", src("near_m"), plain=nv),
                _channels_fact(p, src)]
    else:
        out += [camera_near_fact(p, src, getattr(state, "developer", False))]
    out.append(Fact("Profile rate", _num(p.rate_hz), "Hz", src("rate_hz"), plain=nv))
    return out


POINTS_PER_SCAN = "Points per scan"
POINTS_PER_SCAN_SOURCE = ("NVIDIA numberOfEmitters (tools/build_profile_table.py:149); a flat solid-state lidar has ONE "
                          "emitter per azimuth step at one elevation, so this is the beams of one scan, not laser "
                          "channels (NVIDIA: numberOfChannels = \"Number of channels/detectors\", omni.sensors.nv.lidar "
                          "docs/lidar_extension.rst:206-208)")


def is_flat_solid_state(p) -> bool:
    """A solid-state lidar whose beams all lie at one elevation (profile table: scan_type SOLID_STATE and
    elevation_min_deg == elevation_max_deg; e.g. SICK LMS5xx, microScan3)."""
    raw = p.raw or {}
    lo, hi = _num(raw.get("elevation_min_deg")), _num(raw.get("elevation_max_deg"))
    return raw.get("scan_type") == "SOLID_STATE" and lo is not None and lo == hi


# Item 7a (user 2026-12-23: "Keep 'Channels' only for the true laser channel count"). NVIDIA's own words, installed
# file <Isaac 6.1>/extscache/omni.sensors.nv.lidar-3.0.0+00c488ae.lx64.r.cp312/docs/lidar_extension.rst:202-204:
# numberOfEmitters = "Number of emitters per emitter state (individual firing patterns)"; :194-197: for a solid-state
# lidar patternFiringRateHz is set "to the same value as scanRateBaseHz" (the pattern is applied once per scan).
EMITTERS_PER_PATTERN = "Emitters per pattern"
EMITTERS_PER_PATTERN_SOURCE = (
    "NVIDIA numberOfEmitters (tools/build_profile_table.py:149) = \"Number of emitters per emitter state (individual "
    "firing patterns)\" (omni.sensors.nv.lidar docs/lidar_extension.rst:202-204); a solid-state lidar applies its "
    "pattern once per scan (patternFiringRateHz = scanRateBaseHz, lidar_extension.rst:194-197), so this is the beams "
    "of one scan over all its rows, not a rotary lidar's vertical channel count")


def _channels_fact(p, src) -> "Fact":
    """User 2026-12-23: "Flat lidars: 'Channels 1140 / 2751' looks wrong ... show 'Points per scan'. Keep 'Channels'
    only for the true laser channel count." The table's "channels" is NVIDIA's numberOfEmitters; for a flat
    solid-state lidar that is the points of one scan (190 deg / 0.1667 deg = 1140, 275 deg / 0.1 deg + 1 = 2751).
    For a rotary lidar it is the beams fired at one azimuth tick, the vertical channel count ("Channels"). For a
    solid-state lidar with several rows (Example_Solid_State 50000, ZVISION MLXS 108000, SICK multiScan165S 11520)
    it is the emitters of its one firing pattern: shown as "Emitters per pattern", NVIDIA's wording (item 7a). The
    value and its cited table line stay."""
    v = _num((p.raw or {}).get("channels"))
    if is_flat_solid_state(p):
        return Fact(POINTS_PER_SCAN, v, "", f"{src('channels')}: {POINTS_PER_SCAN_SOURCE}",
                    plain=f"{SRC_PROFILE}: the beams of one scan, not laser channels")
    if (p.raw or {}).get("scan_type") == "SOLID_STATE":
        return Fact(EMITTERS_PER_PATTERN, v, "", f"{src('channels')}: {EMITTERS_PER_PATTERN_SOURCE}",
                    plain=f"{SRC_PROFILE}: the beams of one scan over all rows, not the vertical channel count")
    return Fact("Channels", v, "", src("channels"), plain=SRC_PROFILE)


# Item 7b (user principle 2026-12-23: "If a value is ours and not NVIDIA's, say so"). No NVIDIA lidar file has an HFOV
# attribute: the table's hfov_deg is worked out by us (tools/build_profile_table.py:142-145 through
# mybots_runtime/sensors/lidar_azimuth.horizontal_coverage): 360 for scanType ROTARY, else the arc that holds every
# beam of NVIDIA's emitterState:s001:azimuthDeg.
HFOV_DERIVED = "derived from NVIDIA's scanType / beam azimuths, not an NVIDIA value (NVIDIA lidars have no HFOV attribute)"
FULL_RING_DEG = 360.0

# Source of the horizontal angle shown for each lidar (user 2026-12-23: "give the source of each angle: the installed
# NVIDIA file, calculated from its firing pattern, the manufacturer's datasheet, or unknown. An unknown angle must be
# shown as 'not confirmed', not as a fact."). The full per-lidar table with each file and line:
# docs/v020_sensors/LIDAR_HFOV_SOURCES.md, written by tools/lidar_hfov_sources.py from NVIDIA's profile USDs
# (tests/unit/test_lidar_hfov_sources.py: that table and this code agree for every offered lidar).
HFOV_SRC_NVIDIA_FILE = "NVIDIA file"                    # an installed NVIDIA file states the angle (none found)
HFOV_SRC_FIRING = "calculated from NVIDIA's firing pattern"
HFOV_SRC_DATASHEET = "manufacturer's datasheet"         # only with a datasheet stored on this machine (none)
HFOV_SRC_NOT_CONFIRMED = "not confirmed"
HFOV_SOURCE_CLASSES = (HFOV_SRC_NVIDIA_FILE, HFOV_SRC_FIRING, HFOV_SRC_DATASHEET, HFOV_SRC_NOT_CONFIRMED)
HFOV_NOT_CONFIRMED_NOTE = "NOT CONFIRMED: source of this angle unknown"   # "NOT CONFIRMED": the warning chip
HFOV_SOURCES_DOC = "docs/v020_sensors/LIDAR_HFOV_SOURCES.md"
# NVIDIA's own words, installed files (Isaac Sim 6.1, extscache/omni.sensors.nv.lidar-3.0.0+00c488ae.lx64.r.cp312):
# docs/lidar_extension.rst:178-180 scanType "ROTARY (a rotating Lidar) and SOLID_STATE (a solid state Lidar ...)";
# :235-236 emitterState:s#:azimuthDeg "Azimuth of the emitter relative to the tick position of the emitter";
# :284-291 validStartAzimuthDeg / validEndAzimuthDeg (only rotary; defaults 0 / 360) "define the general rotary
# field of view".
HFOV_ROTARY_HOW = ("scanType ROTARY: a rotating lidar, one full turn (NVIDIA lidar_extension.rst:178-180); its rotary "
                   "field of view is validStartAzimuthDeg .. validEndAzimuthDeg, default 0 .. 360 (lidar_extension.rst:"
                   "284-291), and the offered rotary profiles author no other window")
HFOV_SPAN_HOW = ("the span of NVIDIA's emitterState:s001:azimuthDeg, first to last beam (lidar_extension.rst:235-236; "
                 "the smallest arc that holds every beam, lidar_azimuth.horizontal_coverage)")
HFOV_RING_HOW = ("the span of NVIDIA's emitterState:s001:azimuthDeg plus one beam step closes the circle (no gap wider "
                 "than 1.5 beam steps: lidar_azimuth.SEAM_STEPS, our rule), so it is shown as 360")


def lidar_hfov_source(p) -> Tuple[str, str]:
    """(source class, how) of the horizontal angle the Studio shows for lidar profile `p` (lidar_hfov_shown). No
    installed NVIDIA file states a lidar's horizontal angle and no datasheet is stored here, so a shown angle is
    either calculated from NVIDIA's firing pattern (scanType ROTARY: 360; SOLID_STATE: the span of the beam
    azimuths, + one step when that closes the circle) or not confirmed."""
    raw = getattr(p, "raw", None) or {}
    shown = lidar_hfov_shown(p)
    scan = raw.get("scan_type")
    if shown is None:
        return HFOV_SRC_NOT_CONFIRMED, "the profile table has no horizontal angle for this lidar"
    if scan == "ROTARY":
        if shown == FULL_RING_DEG:
            return HFOV_SRC_FIRING, HFOV_ROTARY_HOW
        return HFOV_SRC_NOT_CONFIRMED, f"a rotary lidar with {value_text(shown)} deg: no rule of ours gives that"
    if scan == "SOLID_STATE":
        if lidar_full_ring(p):
            return HFOV_SRC_FIRING, HFOV_RING_HOW
        lo, hi = _num(raw.get("azimuth_min_deg")), _num(raw.get("azimuth_max_deg"))
        if lo is not None and hi is not None and abs((hi - lo) - shown) < 0.011:   # table values: 2 decimals
            return HFOV_SRC_FIRING, HFOV_SPAN_HOW
        return HFOV_SRC_NOT_CONFIRMED, "the beam azimuths of this profile do not give the shown angle"
    return HFOV_SRC_NOT_CONFIRMED, f"scanType {scan!r} is not one NVIDIA documents (ROTARY / SOLID_STATE)"



def lidar_hfov_asset(p) -> str:
    """The NVIDIA profile USD of a lidar row (asset path, and its variant selection if any)."""
    raw = getattr(p, "raw", None) or {}
    var = raw.get("variant")
    if isinstance(var, dict):
        var = ", ".join(f"{k}={v}" for k, v in var.items())
    return f"{raw.get('asset', '?')}" + (f" (variant {var})" if var else "")


def lidar_full_ring(p) -> bool:
    """A SOLID_STATE lidar whose beams go all the way round: the table's hfov_deg is first-to-last beam (e.g. SICK
    LRS4000 Profile91 359.52, multiScan165S 359.88) and one more beam step reaches 360. The profile builder marks
    such a row with hfov_center_deg = None (lidar_azimuth.horizontal_coverage: no gap on the circle wider than 1.5
    beam steps); in the Isaac 6.1.0 table these are 22 rows (18 LRS4000, 4 multiScan), each with its largest gap
    equal to one beam step (tests/unit/test_ui_lidar_hfov_derived.py checks it against the snapshot of NVIDIA's
    azimuths). A narrower fan (LMS5xx 190, microScan3 275) and a rotary lidar are not full rings here."""
    raw = getattr(p, "raw", None) or {}
    hf = _num(raw.get("hfov_deg", getattr(p, "hfov_deg", None)))
    return (raw.get("scan_type") == "SOLID_STATE" and hf is not None and 0 < hf < FULL_RING_DEG
            and "hfov_center_deg" in raw and raw.get("hfov_center_deg") is None)


def lidar_hfov_shown(p) -> Optional[float]:
    """The horizontal FOV the Studio shows and draws for a lidar profile: 360 for a full-ring solid-state lidar,
    else the table's hfov_deg (unchanged; None when missing)."""
    return FULL_RING_DEG if lidar_full_ring(p) else _num(getattr(p, "hfov_deg", None))


def hfov_source_plain(p) -> str:
    """S8 / S17 (brand pass part B): the source of a lidar's horizontal angle in plain words; NOT CONFIRMED stays in
    capitals."""
    cls, _how = lidar_hfov_source(p)
    if cls == HFOV_SRC_NOT_CONFIRMED:
        return "Horizontal angle: NOT CONFIRMED (source unknown)"
    return f"Horizontal angle: {cls}"


PICKER_CAMERA_PLAIN = "Camera: the angles as simulated, the same as in Sensor settings."


def picker_hfov_source_line(p, dev: bool = False) -> str:
    """The picker row's hover line for a lidar: the source of its horizontal angle. The row shows the table's hfov_deg
    (picker_specs); the Sensors panel shows lidar_hfov_shown (360 for a full ring). The NVIDIA asset and the per-lidar
    file: Developer mode. A camera (fix round 2026-12-25, section 2): its row shows the angles as simulated
    (picker_specs), so the line says so; Developer mode adds the render size and the profile table's two values.
    "" for other types, and for a camera whose row shows the profile table's values (picker_camera_as_simulated None)."""
    if getattr(p, "type", None) == "camera":
        sim = picker_camera_as_simulated(p)
        if sim is None:
            return ""
        if not dev:
            return "\n" + PICKER_CAMERA_PLAIN
        hf = value_text(p.hfov_deg) if _num(p.hfov_deg) is not None else UNKNOWN
        vf = value_text(p.vfov_deg) if _num(p.vfov_deg) is not None else UNKNOWN
        return (f"\nCamera: as simulated at {sim['width']}x{sim['height']} (lens.camera_as_simulated); profile table "
                f"{hf} x {vf} deg")
    if getattr(p, "type", None) != "lidar":
        return ""
    if not dev:
        return "\n" + hfov_source_plain(p)
    cls, _how = lidar_hfov_source(p)
    return (f"\nHFOV source: {cls.upper() if cls == HFOV_SRC_NOT_CONFIRMED else cls} "
            f"(NVIDIA profile {lidar_hfov_asset(p)}; per-lidar file and line: {HFOV_SOURCES_DOC})")


def specs_hfov_tooltip(p, dev: bool = False) -> str:
    """Hover of the Specs line of the Sensors panel: for a lidar, the source of the HFOV it shows (how it is worked
    out, with NVIDIA's attribute names: Developer mode)."""
    if getattr(p, "type", None) != "lidar":
        return ""
    if not dev:
        return hfov_source_plain(p)
    cls, how = lidar_hfov_source(p)
    return f"HFOV source: {cls.upper() if cls == HFOV_SRC_NOT_CONFIRMED else cls}: {how}"


def lidar_hfov_fact(p, src) -> "Fact":
    """The lidar "HFOV" row with the source of its angle beside it (lidar_hfov_source; item 7b: not an NVIDIA value);
    the cited line is the table's hfov_deg, then the NVIDIA profile USD it was calculated from."""
    cls, how = lidar_hfov_source(p)
    if lidar_full_ring(p):
        how = f"the table's {value_text(p.hfov_deg)} deg is first to last beam of NVIDIA's azimuthDeg; one more " \
              "beam step closes the circle (no gap wider than 1.5 beam steps: lidar_azimuth.SEAM_STEPS, our rule), " \
              "so it is shown as 360"
    note = HFOV_NOT_CONFIRMED_NOTE if cls == HFOV_SRC_NOT_CONFIRMED else cls
    return Fact("HFOV", lidar_hfov_shown(p), "deg",
                f"{src('hfov_deg')}: {HFOV_DERIVED}. Source of the angle: {cls}: {how}. NVIDIA profile: "
                f"{lidar_hfov_asset(p)}; every lidar's file and line: {HFOV_SOURCES_DOC}", note=note,
                plain=SRC_HFOV_NOT_CONFIRMED if cls == HFOV_SRC_NOT_CONFIRMED else SRC_HFOV)


NEAR_OURS_NOTE = "our setting; NVIDIA camera file: {} m"        # brand pass part B (S21; was "NVIDIA asset {} m")
NEAR_OURS_NOTE_PLAIN = "our setting"            # last fixes 2026-12-25 (B row 15): the NVIDIA value in Developer mode


def camera_near_fact(p, src, dev: bool = True) -> "Fact":
    """User 2026-12-23: "'Near 0.01 m': show the value really used, 0.05 m, marked as our setting, not NVIDIA's." The
    renderer authors ``CLIP_NEAR_M`` on every camera (mybots_runtime/sim/camera_build.py, author_camera); the profile's
    near_m is the NVIDIA asset's clippingRange (tools/build_profile_table.py:117), shown next to it as NVIDIA's."""
    from mybots_runtime.sim import camera_build as CB
    path = Path(CB.__file__)
    ln = next((i + 1 for i, t in enumerate(_lines(str(path))) if t.startswith("CLIP_NEAR_M =")), None)
    ours = f"{_rel(path)}:{ln} CLIP_NEAR_M" if ln else f"{_rel(path)} CLIP_NEAR_M"
    nv = _num(p.near_m)
    note = NEAR_OURS_NOTE.format(value_text(nv) if nv is not None else UNKNOWN) if dev else NEAR_OURS_NOTE_PLAIN
    return Fact("Near", float(CB.CLIP_NEAR_M), "m",
                f"{ours} (our setting, the near clip the runtime renders with; no NVIDIA source); NVIDIA asset: "
                f"{src('near_m')}", note=note,
                plain=f"our setting (near clip for rendering); NVIDIA's camera file says "
                      f"{value_text(nv) if nv is not None else UNKNOWN} m")


# brand pass part B (S20; was "VFOV in table" / "USD aperture, not rendered")
VFOV_TABLE_LABEL = "VFOV in profile"
VFOV_TABLE_NOTE = "from the camera file, not what is rendered"
VFOV_TABLE_SOURCE = ("the NVIDIA USD verticalAperture (tools/build_profile_table.py:109), not what the runtime renders "
                     "at this resolution")
HFOV_TABLE_LABEL = "HFOV in profile"            # Part 2 view check 2026-12-25: lens cameras, Developer mode only
HFOV_TABLE_SOURCE = ("the NVIDIA USD horizontalAperture and focalLength (tools/build_profile_table.py:114), a pinhole "
                     "angle, not what the camera's lens renders")


def _camera_fov_facts(state, s, p, out: List[Fact], src) -> List[Fact]:
    """Fix round 2026-12-19 (defect 1): the specs box showed the profile table's VFOV (rsd455: 64.87 deg) under a header
    that says what is simulated (59 deg at 960x540), two different numbers for one camera. On the runtime's PINHOLE
    path the "VFOV" row is now the rendered vertical FOV - the same number the 3D zone and the header use
    (``core/zones.camera_values``, square pixels at the rig resolution) - and the table value stays visible as its own
    row "VFOV in table", labelled as the USD aperture. Lens path (Part 2 view check 2026-12-25): "HFOV" and "VFOV" are
    what the lens renders through the optical centre, as the 3D zone and the specs line (owl: 202.54 x 137.65 deg);
    the profile table's two values stay visible in Developer mode as "HFOV in profile" and "VFOV in profile"."""
    from .zones import camera_values
    vals, _why = camera_values(state, s)
    if not vals:
        return out
    if vals.get("rendered_by") == "lens":
        w, h = vals["resolution"]
        plain = f"calculated from the camera's lens at {w}x{h}"
        hr = Fact("HFOV", round(float(vals["hfov"]), 2), "deg", vals["sources"][0], note=f"rendered at {w}x{h}", plain=plain)
        vr = Fact("VFOV", round(float(vals["vfov"]), 2), "deg", vals["sources"][1], note=f"rendered at {w}x{h}", plain=plain)
        th = Fact(HFOV_TABLE_LABEL, _num(p.hfov_deg), "deg", f"{src('hfov_deg')}: {HFOV_TABLE_SOURCE}",
                  note=VFOV_TABLE_NOTE, plain=SRC_PROFILE)
        tv = Fact(VFOV_TABLE_LABEL, _num(p.vfov_deg), "deg", f"{src('vfov_deg')}: {VFOV_TABLE_SOURCE}",
                  note=VFOV_TABLE_NOTE, plain=SRC_PROFILE)
        return [hr, vr, th, tv] + out[2:]
    if vals.get("rendered_by") != "pinhole":
        return out
    w, h = vals["resolution"]
    rendered = Fact("VFOV", round(float(vals["vfov"]), 2), "deg", vals["sources"][1], note=f"rendered at {w}x{h}",
                    plain=f"calculated from the profile's horizontal field of view at {w}x{h} (square pixels)")
    table = Fact(VFOV_TABLE_LABEL, _num(p.vfov_deg), "deg", f"{src('vfov_deg')}: {VFOV_TABLE_SOURCE}",
                 note=VFOV_TABLE_NOTE, plain=SRC_PROFILE)
    return [out[0], rendered, table] + out[2:]


def dial_angles(state, s) -> Optional[dict]:
    """The sectors of the FOV dial, from configured values only: {"top": (a0, a1) or None, "side": (a0, a1) or None}
    in degrees (top view: forward = 90°; side view: forward = 0°, up positive). None for a missing value. A camera on
    the lens path: the angles of its left / right and top / bottom picture edges through the optical centre as its
    lens renders them (core/zones.camera_values 'edges'; owl +99.84 / -102.70 and +69.05 / -68.60 deg, not the
    profile's +-64.64 / +-52.84; Part 2 view check 2026-12-25); a pinhole camera: +-HFOV / 2 and +-VFOV / 2. A lidar's
    top sector is its ``hfov_deg`` wide about the centre the 3D zone uses (``core/zones.lidar_values``: the runtime's
    rule for the profile row, positive left, as the classic cone)."""
    facts = {f.label: f.value for f in fov_facts(state, s)}
    if not facts:
        return None
    if s.type == "camera":                                 # a lens camera: its own four edges (Part 2 view check)
        from .zones import camera_values
        vals = camera_values(state, s)[0] or {}
        e = vals.get("edges") if vals.get("rendered_by") == "lens" else None
        if e:
            return {"top": (90.0 - e["right"], 90.0 + e["left"]), "side": (-e["bottom"], e["top"])}
    hf = facts.get("HFOV")
    c = 0.0
    if s.type == "lidar":
        from .zones import lidar_values                    # one source for the 3D zone and the dial
        c = (lidar_values(state, s)[0] or {}).get("az_center", 0.0)
    top = (90.0 + c - hf / 2.0, 90.0 + c + hf / 2.0) if hf is not None else None
    if s.type == "lidar":
        lo, hi = facts.get("Elevation min"), facts.get("Elevation max")
        side = (lo, hi) if lo is not None and hi is not None else None
    else:
        vf = facts.get("VFOV")
        side = (-vf / 2.0, vf / 2.0) if vf is not None else None
    return {"top": top, "side": side}


def head_facts(state, mount: str) -> List[Fact]:
    """Range and rate of a built-in ultrasonic head, from the vehicle's own data (sensors.json through
    VehicleRelease.load), labelled as vehicle data. Shown for information only: no ultrasonic sensor can be placed on
    a head in v0.2.0 (user decision 2026-12-22), and no NVIDIA value is shown for one."""
    us = (getattr(state.vehicle, "ultrasonics", None) or {}).get(mount)
    if not us:
        return []
    spec = us[1]
    return [Fact("Min range", _num(spec.min_m), "m", "sensors.json min_range_m, loaded by VehicleRelease.load", VEHICLE_DATA,
                 plain=SRC_VEHICLE),
            Fact("Max range", _num(spec.max_m), "m", "sensors.json max_range_m, loaded by VehicleRelease.load", VEHICLE_DATA,
                 plain=SRC_VEHICLE),
            Fact("Rate", _num(spec.rate_hz), "Hz", "sensors.json rate_hz, loaded by VehicleRelease.load", VEHICLE_DATA,
                 plain=SRC_VEHICLE)]


# ================================================================================================ chips and texts
@dataclass(frozen=True)
class Chip:
    text: str
    kind: str                    # theme chip kind (chip_<kind>), or "sensor:<type>" for the sensor id chip
    tooltip: str = ""


def _lens(state, s):
    from mybots_runtime.sensors.lens import lens_of
    return lens_of(s.profile.get("source", ""), s.profile.get("name", ""), state.profiles.isaac_version)


def chips(state, mount: str) -> List[Chip]:
    """The badges of the classic inspector (S/views.py:358-374) plus REFUSED for a refused sensor type."""
    s = state.sensor_on(mount)
    out: List[Chip] = []
    if s:
        out.append(Chip(s.id, f"sensor:{s.type if sensor_types.state(s.type) == sensor_types.ON else 'radar'}",
                        f"Name of this sensor in the rig ({s.type})"))                 # S2
        ref = sensor_types.refusal(s.type)
        if ref:
            out.append(Chip("REFUSED", "refused", ref[1]))
        src = s.profile.get("source")
        kind = {"isaac_rtx": "RTX profile"}.get(src, "generic (custom)")
        out.append(Chip(kind, "ok" if src == "isaac_rtx" else "info",
                        "" if src == "isaac_rtx" else "Generic profile defined by us, not an NVIDIA profile"))   # S15
        prof = state.profile_of(s)
        if prof is not None and prof.example:
            out.append(Chip("example", "warning", "NVIDIA test configuration, not a product"))
        if s.type == "camera":
            from mybots_runtime.sensors.lens import SUBSTITUTE
            ln = _lens(state, s)
            if ln["simulated_as"] == SUBSTITUTE:
                out.append(Chip("simulated as pinhole", "warning", ln.get("model") or ""))
            elif ln["simulated_as"] == "profile":
                out.append(Chip("lens as in the profile", "ok"))                         # S3
    if state.is_blind(mount):
        from .sensor_words import blind_text, developer          # S4: the mount's name; the raw message in Developer mode
        out.append(Chip("BLIND IN SIMULATION", "blind", blind_text(state, mount, developer(state))))
    return out


def mount_line(state, mount: str) -> str:
    """S1 (brand pass part B): "Lidar mount, position (-0.10, 0.00, 2.06) m"; the mount id in Developer mode (the old
    line). The position is the vehicle release's, 2 decimals as before."""
    m = state.vehicle.selectable[mount]
    t = m.translation_m
    kind = "ultrasonic head" if state.is_info_only(mount) and m.category == "ultrasonic" else f"{m.category} mount"
    if getattr(state, "developer", False):
        return f"{mount} - {kind} - ({t[0]:.2f}, {t[1]:.2f}, {t[2]:.2f}) m"
    return f"{kind[:1].upper()}{kind[1:]}, position ({t[0]:.2f}, {t[1]:.2f}, {t[2]:.2f}) m"


def position_text(state) -> str:
    return (f"the design position and angle of this mount (vehicle {state.pinned_vehicle_tag}); it cannot be changed")


def info_only_lines(state, mount: str) -> Optional[List[Tuple[str, str]]]:
    """(text, kind) of a mount shown for information only (S/views.py ``Inspector._body``: the radar mounts and the
    ultrasonic heads, user decision 2026-12-22), else None. The texts are the classic ones, word for word, with the
    runtime's messages (sensor_types.RADAR_MESSAGE / ACOUSTIC_MESSAGE: "... Not available in v0.2.0. Planned for
    v0.3.0.")."""
    if not state.is_info_only(mount):
        return None
    m = state.vehicle.selectable[mount]
    from .catalogue import coming_message              # B4: "Coming in v0.3.0" (the runtime's text in Developer mode)
    if m.category == "radar":
        return [(f"{coming_message(sensor_types.RADAR_LABEL, state)} The mount is shown at its design position for "
                 f"information; no sensor can be placed here.", "muted")]
    spec = state.vehicle.ultrasonics[mount][1]
    coming = coming_message(sensor_types.ACOUSTIC_LABEL, state)
    if getattr(state, "developer", False):                                          # S22: the file in Developer mode
        where = f"Head spec from the vehicle's sensors.json. {coming} No sensor can be placed here."
    else:
        where = f"Values from the OR68 vehicle data. {coming} No sensor can be placed here."
    return [(f"Range {spec.min_m:.2f} to {spec.max_m:.2f} m, {spec.rate_hz:g} Hz.", "body"), (where, "muted")]


def lens_box(state, s) -> Optional[dict]:
    """Camera lens statement (S/views.py:412-426): {"kind": "substitute", "head", "text"} or {"kind": "validated",
    "text"} or None."""
    if s is None or s.type != "camera":
        return None
    from mybots_runtime.sensors.lens import SUBSTITUTE
    from mybots_runtime.sensors.lens import table as lens_table
    cur = state.profile_of(s)
    ln = _lens(state, s)
    if ln["simulated_as"] == SUBSTITUTE and cur is not None:
        return dict(kind="substitute", head="! Lens model not applied: simulated as a pinhole",
                    text=(f"{cur.name} has a '{ln['model']}' lens. Until the runtime supports it, images are rendered "
                          f"by a pinhole camera with the profile's {value_text(cur.hfov_deg)} deg horizontal FOV. "
                          f"The rig check and every recording record this."))            # S31
    val = (lens_table(state.profiles.isaac_version).get(s.profile.get("name", "")) or {}).get("lens_validation")
    if val:
        from .sensor_words import developer, lens_words                                     # S37 (decision 12)
        return dict(kind="validated",
                    text=(f"Lens: rendered with the profile's own lens ({lens_words(ln['model'], developer(state))}). "
                          f"AprilTag check at the calibration "
                          f"turntable: median {val['median_px']} px, max {val['max_px']} px over {val['observations']} tag "
                          f"observations ({val['date']})."))
    return None


def blind_lines(state, mount: str) -> Optional[List[Tuple[str, str]]]:
    if not state.is_blind(mount):
        return None
    return [(f"! This mount is blind in simulation on this vehicle ({state.pinned_vehicle_tag})", "head"),
            ("Vehicle release says: " + state.vehicle.mount_exceptions[mount]["reason"], "text"),
            ("You can configure and save it. Drive is refused for this rig.", "head")]


def blind_box_kind(state, mount: str) -> str:
    """Screen fix 4 (2026-12-25): the blind box is red ("error") on the normal screens while the mount's sensor refuses
    the run (its blind-mount issue is then shown as an error, plain_words.shown_level), else yellow as before."""
    from .plain_words import shown_level
    return "error" if any(i.code == "mount_documented_exception" and shown_level(i, state) == "error"
                          for i in state.issues_for(mount)) else "warning"


def issue_lines(state, mount: str) -> List[Tuple[str, str]]:
    """(text, kind) of every validation issue of the mount's sensor (S/views.py:431-432); the message as the Studio
    words it (``plain_words.issue_text``, item 7c)."""
    from .plain_words import issue_text, shown_level, uncounted_text
    out = [(f"{shown_level(i, state).upper()}  {issue_text(i, state)}",     # screen fix 4: a blocking blind mount = error
            "error" if shown_level(i, state) == "error" else "warning")
           for i in state.issues_for(mount)]
    s = state.sensor_on(mount)
    if s is not None and getattr(state, "developer", False):   # camera notes (2026-12-25): listed, never counted
        out += [(uncounted_text(i), "muted") for i in getattr(state, "uncounted_issues", [])
                if (i.where or "").endswith(f":{s.id}")]
    return out


def rtx_line(state, s) -> Optional[Tuple[str, str]]:
    """The RTX output state line (S/views.py:434-439): (text, kind)."""
    ro = state.rtx_output if (state.rtx_output and s and state.rtx_output.get("sensor_id") == s.id) else None
    if not ro:
        return None
    msg = {"starting": f"RTX output: starting {s.id} ...",
           "shown": f"RTX output shown: {s.id} - {ro.get('summary', '')} (on request; cleared when you change the sensor)",
           "failed": f"RTX output failed: {ro.get('error', '')}"}[ro["state"]]
    if ro["state"] == "failed":                         # S32-S34: the Live view tab's plain words (raw: Developer mode)
        from .run_words import live_tab_text
        msg = live_tab_text("failed", msg, state)
    return msg, ("error" if ro["state"] == "failed" else f"sensor:{s.type}")


def rtx_button(state, s) -> Tuple[str, bool, str]:
    """(text, enabled, tooltip) of the Show / Hide RTX output button."""
    ro = state.rtx_output if (state.rtx_output and s and state.rtx_output.get("sensor_id") == s.id) else None
    can = bool(s) and sensor_types.shows_rtx_output(s.type)
    if can and ro:                                      # section 3 (user 2026-12-25): what Hide really does
        tip = ("Remove this sensor's RTX output from the 3D view and the Live view tab. "   # (extension._clear_rtx)
               "A render that is still running is not shown.")
    elif can:
        tip = "Render this sensor once (shown in the Live view tab)"                       # S35
    elif s is not None and sensor_types.refusal(s.type):
        tip = f"Not available: {sensor_types.refusal(s.type)[1]}"
    else:
        tip = "Not available for this sensor type"
    return ("Hide RTX output" if ro else "Show RTX output"), can, tip


# ================================================================================================ rate
@dataclass
class RateModel:
    editable: bool
    current: Optional[float]
    choices: List[float] = field(default_factory=list)
    profile_rate: Optional[float] = None
    source: str = ""
    warning: str = ""
    fixed_reason: str = ""


def rate_warning(sensor_type: str, current_hz: float, profile_hz: float, state=None, sensor=None) -> str:
    """The warning when a sensor's rate is not one of the offered rates (both UIs; still a warning). P9 (brand pass part
    B): the old texts gave a removed reason ("must divide the 30 Hz control rate", "not supported in v0.1.0"; that rule
    was removed on 2026-11-26, R/rig/validate.py). Only the reason changed; the warning and its level stay. A lidar
    scans at its RTX profile's rate, and the runtime refuses to simulate a rig whose lidar rate differs from it
    (R/rig/validate.simulation_blockers), so the text says the run will not start and what to change (review of
    d67aa96, item 1; user 2026-12-24). Choosing its profile again clears the rig's rate (AppState.pick).
    Bug 66 (F2R-2; the bug 17 cause in a second place): "or choose a lidar profile with N Hz" only when the picker offers
    a profile of this lidar's vendor and model that scans at N Hz (sensor_words.offers_rate, as the Drive screen and
    Problems say it); not when none does, or when that is not known (no `state` and `sensor` given)."""
    if sensor_type == "lidar":
        from .sensor_words import offers_rate
        choose = f", or choose a lidar profile with {current_hz:g} Hz" if offers_rate(state, sensor, current_hz) else ""
        return (f"! This lidar is set to {current_hz:g} Hz in the rig, but its profile scans at {profile_hz:g} Hz: the "
                f"run will not start. Remove the rate from the rig (choose the lidar again in the sensor list){choose}.")
    return f"! {current_hz:g} Hz is not one of the rates offered for this camera. Choose a rate above."


def rate_model(state, mount: str) -> Optional[RateModel]:
    s = state.sensor_on(mount)
    if s is None:
        return None
    if sensor_types.has_rate_choices(s.type):
        prof, cur, ch = state.rate_choices(mount)
        editable = not (s.type == "lidar" and s.profile.get("source") == "isaac_rtx")
        warn = ""
        if not any(abs(cur - c) < 1e-9 for c in ch):        # the classic Inspector's text too (S/views.py)
            warn = rate_warning(s.type, cur, prof, state, s)     # bug 66: a rate only an offered profile has
        src = "rig (params.rate_hz)" if "rate_hz" in s.params else "profile rate (profile table)"
        return RateModel(editable=editable, current=float(cur), choices=[float(c) for c in ch], profile_rate=float(prof),
                         source=src, warning=warn,                 # source: raw; sensor_words.rate_source_text on screen
                         fixed_reason="" if editable else "fixed by the sensor profile (a lidar always scans at its "
                                                          "profile rate)")                           # S23
    return RateModel(editable=False, current=None, source="", fixed_reason="this sensor type has no rate")


def apply_rate(state, mount: str, value) -> Tuple[bool, str]:
    """Exact rate entry: AppState.set_rate decides (only values of rate_choices are accepted; no rule is widened). The
    refusal text is AppState's own ("<hz> Hz is not one of [...]"). The current rate again is not an edit: nothing is
    called, the rig stays saved (the field's end_edit also fires when focus leaves it)."""
    from .sensor_words import developer, rate_refusal
    dev = developer(state)
    hz = _num(value)
    if hz is None:                                       # S27 (the raw form: Developer mode)
        return False, (f"{value!r} is not a number of Hz" if dev else f"{value} is not a number. Type a rate in Hz.")
    rm = rate_model(state, mount)
    if rm is not None and rm.current is not None and abs(hz - rm.current) < 1e-9:
        return True, f"{hz:g} Hz (unchanged)"           # leaving the field / Enter / the chosen button: no edit, not dirty
    try:
        state.set_rate(mount, hz)
    except ValueError as e:                              # S26: AppState's refusal, in plain words with the choices
        raw = str(e).strip("'\"")
        return False, (rate_refusal(hz, rm.choices, raw, dev) if rm is not None and rm.choices else raw)
    except KeyError as e:
        return False, str(e).strip("'\"")
    return True, f"{hz:g} Hz"


# ================================================================================================ picker
def picker_camera_as_simulated(p, isaac_version: Optional[str] = None) -> Optional[dict]:
    """A camera profile as the runtime simulates it once chosen, without a rig resolution (a newly placed camera):
    lens.camera_as_simulated, the numbers of the Sensor settings panel and of the Rig table. None for another type,
    and for a pinhole camera whose profile has no horizontal FOV (UNKNOWN stays UNKNOWN: the runtime's 90 deg
    stand-in is not shown). The picker passes no version: the runtime's default, the Isaac Sim of the profile table."""
    if getattr(p, "type", None) != "camera" or not getattr(p, "name", None):
        return None                                      # not a camera profile: nothing to simulate
    from types import SimpleNamespace
    from .fov import as_simulated                          # lens.camera_as_simulated, remembered per camera
    placed = SimpleNamespace(type="camera", profile=dict(source=p.source, name=p.name), params={})
    sim = as_simulated(placed, p, isaac_version or "6.1.0")      # the runtime's default version (sensors/lens.py)
    if not sim["lens"] and _num(p.hfov_deg) is None:
        return None
    return sim


def picker_specs(p, isaac_version: Optional[str] = None) -> str:
    """The numbers of a picker row, with units; UNKNOWN for a missing FOV (no 360 / 90 fallback); a camera has no range
    in the table, so none is shown. A camera (fix round 2026-12-25, user section 2): the angles it is simulated with
    (picker_camera_as_simulated), as Sensor settings shows them (2 decimals). Before: the profile table's hfov_deg x
    vfov_deg (Hawk 90.13 x 64.13 deg, simulated 120.31 x 72.95 deg; rsd455 90.53 x 64.87, simulated 90.53 x 59.17)."""
    sim = picker_camera_as_simulated(p, isaac_version)
    if sim is not None:
        return f"{value_text(round(float(sim['hfov_deg']), 2))} x {value_text(round(float(sim['vfov_deg']), 2))} deg"
    hf = value_text(p.hfov_deg) if _num(p.hfov_deg) is not None else UNKNOWN
    vf = value_text(p.vfov_deg) if _num(p.vfov_deg) is not None else UNKNOWN
    rng = f", {value_text(p.range_m)} m" if _num(p.range_m) is not None else ""
    return f"{hf} x {vf} deg{rng}"


def lens_tag(state, p) -> Optional[Tuple[str, str]]:
    """(text, kind) of a camera variant's lens (S/views.py:503-509)."""
    if p.type != "camera":
        return None
    from mybots_runtime.sensors.lens import SUBSTITUTE, lens_of
    ln = lens_of(p.source, p.name, state.profiles.isaac_version)
    if ln["simulated_as"] == SUBSTITUTE:
        return "as pinhole (lens model not yet supported)", "warning"
    if ln["simulated_as"] == "profile":
        return "lens as in profile", "ok"                   # S7
    return None


def group_title(g) -> str:
    if g.examples:
        return f"{g.title}  (NVIDIA test configurations, not products)"
    return g.title


def picker_counts(state, typ: str) -> Tuple[str, str]:
    """The count line and the note line under the picker's search field (S/views.py ``Inspector._picker``). The count
    is "" on a mount with nothing to choose (a radar mount, an ultrasonic head), as the classic picker shows none
    there; the note then names the greyed-out entry of that mount (catalogue.picker_note)."""
    from . import catalogue
    offered = catalogue.offered(state.profiles, typ)
    n_models = len({catalogue.model_of(p) for p in offered})
    count = f"search {len(offered)} {typ} profiles, {n_models} models (Isaac {state.profiles.isaac_version})" if offered else ""
    return count, catalogue.picker_note(typ, state)          # S5 (plain; Developer mode: the old note)


def picker_order(groups) -> List[object]:
    """Every variant in the order the picker shows them (keyboard Up / Down)."""
    return [p for g in groups for m in g.models for p in m.variants]


def picker_step(order: Sequence, current, delta: int):
    """The variant `delta` rows from `current` (clamped); the first (Down) or last (Up) when nothing is highlighted."""
    if not order:
        return None
    keys = [(p.source, p.type, p.name) for p in order]
    k = (current.source, current.type, current.name) if current is not None else None
    if k not in keys:
        return order[0] if delta > 0 else order[-1]
    return order[max(0, min(len(order) - 1, keys.index(k) + int(delta)))]


def picker_button_text(state, mount: str) -> str:
    s = state.sensor_on(mount)
    cur = state.profile_of(s) if s else None
    typ = state.picker_type(mount)
    if cur is None:                                         # the classic texts (S/views.py Inspector._picker_button)
        return f"choose a {typ} ..." if sensor_types.picker_types(typ) else "sensors for this mount ..."
    from .catalogue import sensor_label
    return f"{sensor_label(cur)}  ({cur.vendor or 'generic'})"
