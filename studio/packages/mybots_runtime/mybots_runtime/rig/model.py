"""Rig document model (schema ``mybots.rig/1``): load, save, hash. Pure Python.

A rig is declarative: sensors refer to vehicle **mounts by slot id** (never scene prim paths) and to **profiles by name**.
Mount poses come from the pinned vehicle release; the runtime creates the real RTX sensors from the profiles.

Design mounts only (owner decision 2026-12-15): every sensor sits exactly at the design position and angle of a mount of its
own type, and a rig has at most one lidar (on the vehicle's lidar mount). A rig file with a sensor offset (``sim_offset``),
its own sensor angle (``orientation_rpy_deg`` other than 0, 0, 0), a sensor on a mount of another type
(``mount_category_override`` or a mismatching mount) or more than one lidar is refused when it is loaded (:class:`RigRefused`);
it is never changed. Recordings made with such rigs still play (their files are read as they are, not through this model).

Sensor types (v0.2.0, user decision 2026-12-22: cameras and the roof lidar only): a rig file with a radar or an NVIDIA
RTX Acoustic sensor ("Not available in v0.2.0. Planned for v0.3.0.") or with the removed NVIDIA Physics Raycast is
refused when it is loaded (:class:`RigRefused`), with a message naming the sensor, its mount and the version
(mybots_runtime.rig.sensor_types.rig_dict_refusals).

Impossible values (fix round 2026-12-25, D7): a rig file with a camera resolution or a rate no sensor can have (a
resolution of 0, a rate of 0, text in place of a number ...) is refused when it is loaded (:class:`RigRefused`,
:func:`value_refusals`), with a message naming the sensor, its mount, the key and the value; it is never changed. So is
a sensor entry whose ``enabled`` is not true / false or whose ``profile``, ``params`` or ``output`` is not an object
(:func:`entry_refusals`, review R-A3, 2026-12-26).

Values of the wrong kind (bug 35, owner message 12, 2026-12-26): a rig file in which a key of the rig format holds a
value of another kind (a sensor id that is a number, a sensor entry that is a text, "sensors" that is not a list, a
document that is not one object, ...) is refused first, before any other rule reads the keys (:func:`kind_refusals`),
by name: the sensor, its mount, the key and the value. It is never changed.

Numbers of any length (bug 36, owner message 8 point 2): a whole number longer than Python can read as one (more than
sys.get_int_max_str_digits() digits, 4300 by default) or a decimal too large for a float is read as a
:class:`LongNumber` and the file is refused, naming the place of the number, never in Python's words. A refusal never
shows a number cut off: one longer than SHOWN_DIGITS_MAX characters is described by its number of digits.

Values nested too deeply (found with bugs 35 and 36): a file whose values hold lists or objects more than NESTING_MAX
levels deep is refused by place (:func:`nesting_refusals`); one nested so deeply that Python cannot read it at all is
refused too. Such a file opened and then stopped every later step (the rig's hash, its copy for undo, Save:
RecursionError), or was not readable in Python's words.

Project files of an older version (bug 34): since the import of old projects left (audit item 5, 2026-12-26), a project
file of MyBots Studio v0.1 (``schema_version`` / ``slots`` / ``vehicle_source``, or ``sensors`` as an object keyed by
prim path; no ``schema``) is refused first, as such (:func:`old_project_refusal`); before, it opened as an empty rig.
"""
from __future__ import annotations

import copy
import hashlib
import json
import math
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional

from mybots_runtime.rig import sensor_types as _types   # the type registry: one switch per type

SCHEMA = "mybots.rig/1"
SENSOR_TYPES = _types.rig_types()                  # types mybots.rig/1 names (sensor_types.RIG_STATE ON or PLANNED)
# "isaac_physics" (the source of the NVIDIA Physics Raycast entry) left with that sensor (user decision 2026-12-22)
PROFILE_SOURCES = ("isaac_rtx", "custom", "design_placeholder")


class RigRefused(ValueError):
    """The rig file breaks the design-mount rules; the message names every reason."""


def mount_type(slot_id: str) -> Optional[str]:
    """Mount category of a slot, from its slot id (the vehicle releases name them so). A sensor type goes only on mounts
    of its own category (sensor_types.mount_category: camera -> camera, lidar -> lidar)."""
    return _types.mount_type(slot_id)


def _is_zero_angle(v) -> bool:
    return isinstance(v, (list, tuple)) and len(v) == 3 and all(isinstance(x, (int, float)) and x == 0 for x in v)


def design_refusals(d: dict) -> List[str]:
    """Why a rig document cannot be loaded under the design-mount rules (empty: it can)."""
    out = []
    sensors = [s for s in ((d or {}).get("sensors") or []) if isinstance(s, dict)]
    for s in sensors:
        sid, typ, mount = s.get("id", "?"), s.get("type", ""), s.get("mount", "")
        if s.get("sim_offset"):
            out.append(f"sensor '{sid}' has a sensor offset (sim_offset); sensors sit at the design position of their mount")
        if "orientation_rpy_deg" in s and not _is_zero_angle(s["orientation_rpy_deg"]):
            out.append(f"sensor '{sid}' has its own angle (orientation_rpy_deg {_shown(s['orientation_rpy_deg'])}); sensors use the design angle of their mount")
        override = " (with a category override, mount_category_override)" if s.get("mount_category_override") is not None else ""
        cat = _types.mount_category(typ)
        if typ in SENSOR_TYPES and mount_type(mount) not in (None, cat):          # name the mount: the reason the user can act on
            out.append(f"sensor '{sid}' is a {typ} on the {mount_type(mount)} mount '{mount}'{override}; a {typ} goes only on a {cat} mount")
        elif override:
            out.append(f"sensor '{sid}' has a category override (mount_category_override); every sensor goes on a mount of its own type")
    lidars = [s.get("id", "?") for s in sensors if s.get("type") == "lidar"]
    if len(lidars) > 1:
        out.append(f"{len(lidars)} lidars ({', '.join(lidars)}); a rig has one lidar, on the roof lidar mount")
    return out


# D7 (fix round 2026-12-25), the owner: "A rig file with a camera resolution of 0 or another impossible value: do not
# open it, say which camera and which value is wrong, keep the current rig open, and do not change the file."
RATE_CHOICES_HZ = (1, 2, 5, 6, 10, 12, 12.5, 15, 20, 25, 30, 40, 50, 60, 90, 100, 120)
"""The common camera rates of the Studio's rate field (mybots.studio core/state.py rate_choices offers these up to the
camera profile's own rate, and that rate). Every camera profile's own rate lies within RATE_CHOICES_HZ[0] ..
RATE_CHOICES_HZ[-1] Hz, so a camera rate outside it can never be chosen in the app."""
RESOLUTION_MAX_PX = (3840, 2160)
"""The largest camera resolution (width, height) a rig can set: every camera profile of the profile table
(data/sensor_profiles/isaac-6.1.0.json) allows at most [3840, 2160] (overridable resolution max)."""


def _number(v) -> bool:
    """A JSON number (not true / false), finite. A whole number is finite however long it is (math.isfinite raises
    OverflowError for one too large for a float, e.g. 310 digits: review R-A2, 2026-12-26), and is then refused by
    its range with the others, naming the sensor, mount, key and value."""
    return isinstance(v, (int, float)) and not isinstance(v, bool) and (isinstance(v, int) or math.isfinite(v))


def _whole(x) -> bool:
    """A whole number: an int (not true / false) or a float with nothing after the point (1280.0, as another tool may
    write it; validate.py and the runtime, sensors/lens.py int(), read it so: review R-A8, 2026-12-26)."""
    return (isinstance(x, int) and not isinstance(x, bool)) or (isinstance(x, float) and x.is_integer())


SHOWN_DIGITS_MAX = 20
"""The longest number a refusal shows as it is (bug 36: no number is shown cut off). A longer one is described by its
number of digits, e.g. "(a whole number of 310 digits)". A rig refusal is a wrapped text, and a number cannot be broken
between lines: 20 digits fit one line of the narrowest place it is shown (the right panel's page at 1420x686, UI scale
200 %, with the Studio's width estimates: ui/fit.py)."""


class LongNumber:
    """A number in a rig file that Python cannot read as one (bug 36): a whole number longer than the interpreter's
    limit (sys.get_int_max_str_digits(), 4300 digits by default; Python refuses to read it) or a decimal too large for
    a float (read as infinity). Rig.load reads it as this marker; the file is refused, naming where the number is."""
    __slots__ = ("text",)

    def __init__(self, text: str):
        self.text = str(text)

    @property
    def whole(self) -> bool:
        return not any(c in self.text for c in ".eE")

    def __repr__(self) -> str:
        if len(self.text) <= SHOWN_DIGITS_MAX:
            return self.text
        return f"(a {'whole ' if self.whole else ''}number of {sum(c.isdigit() for c in self.text)} digits)"


def _read_int(text: str):
    try:
        return int(text)
    except ValueError:                                  # longer than sys.get_int_max_str_digits()
        return LongNumber(text)


def _read_float(text: str):
    v = float(text)
    return v if math.isfinite(v) else LongNumber(text)  # a decimal number too large for a float


def _digits(v: int) -> int:
    try:
        return len(str(abs(v)))
    except ValueError:                                  # made in Python, longer than the interpreter's digit limit
        return int(math.log10(abs(v))) + 1


def _shown(v, depth: int = 0) -> str:
    """A value of a rig file as a refusal shows it: as JSON, with every number longer than SHOWN_DIGITS_MAX characters
    described by its number of digits (bug 36: never cut off; str() of a whole number over the interpreter's digit
    limit raises). Values nested deeper than 4 levels are shown as [...] / {...}."""
    if isinstance(v, LongNumber):
        return repr(v)
    if isinstance(v, int) and not isinstance(v, bool):
        n = _digits(v)
        return str(v) if n <= SHOWN_DIGITS_MAX else f"(a whole number of {n} digits)"
    if isinstance(v, (list, tuple)):
        return "[...]" if depth >= 4 and v else "[" + ", ".join(_shown(x, depth + 1) for x in v) + "]"
    if isinstance(v, dict):
        return "{...}" if depth >= 4 and v else \
            "{" + ", ".join(f"{json.dumps(str(k))}: {_shown(x, depth + 1)}" for k, x in v.items()) + "}"
    try:
        return json.dumps(v)
    except (TypeError, ValueError):
        return repr(v)


def _too_large(v) -> bool:
    """A number too large for a float (math.isfinite and float() raise or say inf): never one the runtime can use."""
    try:
        return not math.isfinite(float(v))
    except OverflowError:
        return True


NESTING_MAX = 32
"""The deepest a value of a rig file may be nested (lists and objects in lists and objects). The rig format needs 4
levels (sensors, a sensor, its params, a resolution); every rig file of the repository, the user rigs and the
recordings (1026 files, 2026-12-27) has at most 5. A deeper one stopped the Studio after the open."""
NESTED_TOO_DEEPLY = f"its values are nested too deeply to be read; a rig file holds values at most {NESTING_MAX} levels deep"


def _entries(d: dict):
    """(where, path, value, level) of every key of a document: in a sensor entry the sensor and the key (a params key
    by its own name), else the key from the top; a sensor entry that is not an object by its place in the list.
    `level`: how many lists and objects hold the value (the document itself is the first)."""
    out = []
    for k, v in d.items():
        if k == "sensors" and isinstance(v, (list, tuple)):
            for i, s in enumerate(v):
                if not isinstance(s, dict):
                    out.append(("", f"sensors[{i}]", s, 2))
                    continue
                where = _sensor_where(s, i) + ": "
                for kk, x in s.items():
                    if kk == "params" and isinstance(x, dict):
                        out += [(where, str(pk), px, 4) for pk, px in x.items()]
                    else:
                        out.append((where, str(kk), x, 3))
        else:
            out.append(("", str(k), v, 1))
    return out


def nesting_refusals(d: dict) -> List[str]:
    """Every key of the document whose value holds lists or objects more than NESTING_MAX levels deep (counted from
    the top of the file), by place, as long_number_refusals names places. Walked without recursion."""
    out = []
    for where, path, v, level in _entries(d):
        todo, deepest = [(v, level)], level
        while todo and deepest <= NESTING_MAX:
            x, n = todo.pop()
            if isinstance(x, (dict, list, tuple)):
                deepest = max(deepest, n + 1)
                todo += [(y, n + 1) for y in (x.values() if isinstance(x, dict) else x)]
        if deepest > NESTING_MAX:
            out.append(f"{where}{path} {_shown(v)} is nested more than {NESTING_MAX} levels deep; a rig file is not "
                       f"nested so deeply")
    return out


def long_number_refusals(d: dict) -> List[str]:
    """Bug 36: every LongNumber of the document, by place: in a sensor entry the sensor (id and mount, else its place
    in the list) and the key below the entry (a params key by its own name, as the other rules name it), else the key
    path from the top. Walked without recursion (a deeply nested file must not stop the check)."""
    out, lim = [], getattr(sys, "get_int_max_str_digits", lambda: 0)()
    todo = [(where, path, v) for where, path, v, _level in reversed(_entries(d))]
    while todo:
        where, path, v = todo.pop()
        if isinstance(v, LongNumber):
            why = (f"is too long to be read as a number (at most {lim} digits)" if v.whole and lim else
                   "is too large to be read as a number")
            out.append(f"{where}{path} {v!r} {why}")
        elif isinstance(v, dict):
            todo += [(where, f"{path}.{k}", x) for k, x in reversed(list(v.items()))]
        elif isinstance(v, (list, tuple)):
            todo += [(where, f"{path}[{i}]", x) for i, x in reversed(list(enumerate(v)))]
    return out


# Bug 35 (re-review of writer A, F2; owner message 12: "refuse the file with a clear message and keep the open rig"):
# the kind of every key of the rig format (schema/rig-1.schema.json). A sensor id that was a number crashed the rig
# validation after the open rig was replaced (validate.py: ID_RE.match); other keys of another kind were refused in
# Python's words ("'int' object is not iterable"), without the sensor or the key.
TEXT_KIND, OBJECT_KIND, LIST_KIND = 'text in quotes ("...")', "an object ({...})", "a list ([...])"
NUMBER_KIND = "a number or a list of numbers"
RIG_KEY_KINDS = (("schema", str), ("name", str), ("description", str), ("created_utc", str), ("modified_utc", str),
                 ("created_with", dict), ("vehicle", dict), ("sensors", list))
VEHICLE_TEXT_KEYS = ("repo", "tag", "commit")
SENSOR_TEXT_KEYS = ("id", "mount")                 # a type that is not text: sensor_types.rig_dict_refusals, in its
#                                                   own words (tests/unit/test_sensors_not_in_v020.py)
PROFILE_TEXT_KEYS = ("source", "name", "isaac")
PARAM_NUMBER_KEYS = ("hfov_deg", "vfov_deg", "range_m")   # read as one number with float() (Studio core/catalogue.py,
#   core/fov.py; runtime sensors/lens.py, coverage.py, sim/camera_build.py): a list in its place crashed the drawing of
#   the views and Coverage (TypeError), an hfov_deg of Infinity too (math domain error); NaN drew nothing
_KIND_WORDS = {str: TEXT_KIND, dict: OBJECT_KIND, list: LIST_KIND}


def _kind_of(v) -> str:
    """What a JSON value is, in words (the document's own kind, when it is not one object)."""
    if v is None:
        return "null"
    if isinstance(v, bool):
        return "true or false"
    if isinstance(v, (int, float, LongNumber)):
        return "a number"
    if isinstance(v, str):
        return "a text"
    if isinstance(v, (list, tuple)):
        return LIST_KIND
    return OBJECT_KIND if isinstance(v, dict) else type(v).__name__


def _sensor_where(s: dict, i: int) -> str:
    """A sensor entry as a refusal names it: by its id and mount when they are text, else by its place in the list."""
    sid, mount = s.get("id"), s.get("mount")
    who = f"sensor '{sid}'" if isinstance(sid, str) and sid else f"sensor number {i + 1}"
    return who + (f" on mount '{mount}'" if isinstance(mount, str) and mount else "")


def _a_number(x) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool)


OLD_PROJECT_KEYS = ("schema_version", "slots", "vehicle_source")
"""The top-level keys of a v0.1 project file (MyBots Studio, schema_version 2); the v1 form held only "sensors", as an
object keyed by prim path. A rig file names its format in "schema"."""
OLD_PROJECT_TEXT = f"it is a project file of an older version; OpenRobotaxi {_types.VERSION} opens only rig files"


def old_project_refusal(d) -> Optional[str]:
    """Bug 34: why a document is not opened because it is a project file of an older version (None: it is not one).
    Such a file has no "schema" and holds a key only v0.1 projects have (OLD_PROJECT_KEYS) or "sensors" as an object.
    Its slots opened as an empty rig with no word (they landed in the rig's unused top-level fields)."""
    if isinstance(d, dict) and "schema" not in d and (any(k in d for k in OLD_PROJECT_KEYS) or
                                                      isinstance(d.get("sensors"), dict)):
        return OLD_PROJECT_TEXT
    return None


def kind_refusals(d) -> List[str]:
    """Why a rig document has a key whose value is of a kind the rig format does not allow (empty: none). The document
    is one object; schema, name, description, created_utc and modified_utc are text; created_with and vehicle are
    objects (null: an empty one, as before); vehicle's repo, tag and commit are text; sensors is a list of objects;
    a sensor's id and mount are text (its type: sensor_types.rig_dict_refusals), and its profile's source, name and
    isaac; a value in its params is a number or a list of numbers (hfov_deg, vfov_deg and range_m: one number, not NaN
    or Infinity; a camera's resolution and every rate_hz: :func:`value_refusals`, which says more).
    A key that is missing is read as before. Each reason names the sensor (by id and mount, else by its place in the
    list), the key and the value. Checked first by Rig.from_dict: every later rule may read these keys as their kind."""
    if not isinstance(d, dict):
        return [f"the file holds {_kind_of(d)}, not a rig; a rig file holds one object ({{...}})"]
    out = nesting_refusals(d) or long_number_refusals(d)   # values nested too deeply; bug 36: a number Python cannot
    if out:                                             # read; before any rule reads them
        return out
    for k, kind in RIG_KEY_KINDS:
        v = d.get(k)
        if k in d and not (isinstance(v, kind) or (kind is list and isinstance(v, tuple)) or (kind is dict and v is None)):
            out.append(f"{k} {_shown(v)} is not possible; it must be {_KIND_WORDS[kind]}")
    vehicle = d.get("vehicle")
    for k in (VEHICLE_TEXT_KEYS if isinstance(vehicle, dict) else ()):
        if k in vehicle and not isinstance(vehicle[k], str):
            out.append(f"vehicle {k} {_shown(vehicle[k])} is not possible; it must be {TEXT_KIND}")
    sensors = d.get("sensors")
    for i, s in enumerate(sensors if isinstance(sensors, (list, tuple)) else ()):
        if not isinstance(s, dict):
            out.append(f"sensor number {i + 1} in the list: {_shown(s)} is not possible; it must be {OBJECT_KIND}")
            continue
        where = _sensor_where(s, i)
        for k in SENSOR_TEXT_KEYS:
            if k in s and not isinstance(s[k], str):
                out.append(f"{where}: {k} {_shown(s[k])} is not possible; it must be {TEXT_KIND}")
        profile = s.get("profile")
        for k in (PROFILE_TEXT_KEYS if isinstance(profile, dict) else ()):
            if k in profile and not isinstance(profile[k], str):
                out.append(f"{where}: profile {k} {_shown(profile[k])} is not possible; it must be {TEXT_KIND}")
        params = s.get("params")
        for k, v in (params.items() if isinstance(params, dict) else ()):
            if k == "rate_hz" or (k == "resolution" and s.get("type") == "camera"):
                continue                                    # value_refusals: the D7 words, with the allowed range
            if k in PARAM_NUMBER_KEYS and not _number(v):
                out.append(f"{where}: {k} {_shown(v)} is not possible; it must be a number")
            elif k in PARAM_NUMBER_KEYS and _too_large(v):    # bug 36: read with float() by the Studio and the runtime
                out.append(f"{where}: {k} {_shown(v)} is too large to be read as a number")
            elif not (_a_number(v) or (isinstance(v, (list, tuple)) and all(_a_number(x) for x in v))):
                out.append(f"{where}: {k} {_shown(v)} is not possible; it must be {NUMBER_KIND}")
    return out


def entry_refusals(d: dict) -> List[str]:
    """Why a sensor entry of a rig document has a key of a kind no sensor can have (empty: none): `enabled` must be
    true or false; `profile`, `params` and `output` must be objects ({...}). Missing (and, for the three objects,
    null) is read as before: enabled, an empty object. Each reason names the sensor, its mount, the key and the value.
    D7, another impossible value (review R-A3, 2026-12-26): "enabled": "false" opened as enabled (and the next Save
    wrote true), 0 / 1 / null as their truth; an object key of another kind opened as an empty object ([]) or was
    refused with Python's words, without the sensor or the key."""
    out = []
    for s in ((d or {}).get("sensors") or []):
        if not isinstance(s, dict):
            continue
        where = f"sensor '{s.get('id', '?')}' on mount '{s.get('mount', '?')}'"
        if "enabled" in s and not isinstance(s["enabled"], bool):
            out.append(f"{where}: enabled {_shown(s['enabled'])} is not possible; it must be true or false")
        for k in ("profile", "params", "output"):
            if s.get(k) is not None and not isinstance(s[k], dict):
                out.append(f"{where}: {k} {_shown(s[k])} is not possible; it must be an object ({{...}})")
    return out


def value_refusals(d: dict) -> List[str]:
    """Why a rig document has a sensor value no sensor can have (empty: none). A camera's resolution: two whole numbers
    (1280.0 is whole), a width of 1 to RESOLUTION_MAX_PX[0] and a height of 1 to RESOLUTION_MAX_PX[1] pixels (another
    sensor type's "resolution" is not in pixels: the validator's). A camera's rate_hz: a number from
    RATE_CHOICES_HZ[0] to RATE_CHOICES_HZ[-1] (the Studio's rate field); another sensor's (a lidar's is fixed by its
    profile, up to the physics rate): a number above 0 and at most the physics rate (sim/timing.PHYSICS_HZ, the
    validator's limit). Each reason names the sensor, its mount, the key and the value. Values that are possible but
    outside a profile's own range stay the validator's errors (rig/validate.py param_range): such a rig opens."""
    from mybots_runtime.sim.timing import PHYSICS_HZ
    out = []
    for s in ((d or {}).get("sensors") or []):
        if not isinstance(s, dict) or not isinstance(s.get("params"), dict):
            continue
        p, where = s["params"], f"sensor '{s.get('id', '?')}' on mount '{s.get('mount', '?')}'"
        if "resolution" in p and s.get("type") == "camera":   # R-A8: a camera's pixels (another type's: the validator)
            r = p["resolution"]
            if not (isinstance(r, (list, tuple)) and len(r) == 2 and all(_whole(x) for x in r)
                    and 1 <= r[0] <= RESOLUTION_MAX_PX[0] and 1 <= r[1] <= RESOLUTION_MAX_PX[1]):
                out.append(f"{where}: resolution {_shown(r)} is not possible; it must be two whole numbers, a width of "
                           f"1 to {RESOLUTION_MAX_PX[0]} and a height of 1 to {RESOLUTION_MAX_PX[1]} pixels")
        if "rate_hz" in p:
            v, cam = p["rate_hz"], s.get("type") == "camera"
            lo, hi = (RATE_CHOICES_HZ[0], RATE_CHOICES_HZ[-1]) if cam else (0, PHYSICS_HZ)
            if not (_number(v) and (lo <= v if cam else lo < v) and v <= hi):
                rng = f"a number from {lo:g} to {hi:g} Hz" if cam else f"a number above 0 and at most {hi:g} Hz (the physics rate)"
                out.append(f"{where}: rate_hz {_shown(v)} is not possible; it must be {rng}")
    return out


@dataclass
class Sensor:
    id: str
    mount: str
    type: str
    profile: dict                                   # {"source", "name", ["isaac"]}
    params: dict = field(default_factory=dict)
    enabled: bool = True
    output: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return dict(id=self.id, mount=self.mount, type=self.type, profile=dict(self.profile), params=dict(self.params),
                    enabled=bool(self.enabled), output=dict(self.output))

    @classmethod
    def from_dict(cls, d: dict) -> "Sensor":
        return cls(id=d.get("id", ""), mount=d.get("mount", ""), type=d.get("type", ""), profile=dict(d.get("profile") or {}),
                   params=dict(d.get("params") or {}), enabled=bool(d.get("enabled", True)), output=dict(d.get("output") or {}))


EVIDENCE_ONLY_LIST = "EVIDENCE_ONLY.json"


def evidence_only_reason(path) -> Optional[str]:
    """Why a rig FILE is kept as evidence and cannot be opened, else None. A folder of rigs may hold a list
    ``EVIDENCE_ONLY.json`` ({"files": {file name: {"reason": text, ...}}}); a file named there is refused by the
    loader and stays unchanged on disk (its sha256 is cited by the runs made with it). v0.2.0, user decision
    2026-12-22: the rig of the ultrasonic judged room runs (rigs/calibration/c4c.rig.json)."""
    p = Path(path)
    lst = p.parent / EVIDENCE_ONLY_LIST
    if not lst.is_file():
        return None
    try:
        files = json.loads(lst.read_text()).get("files", {})
    except (ValueError, AttributeError):
        return f"rig file {p.name}: the list {lst.name} next to it cannot be read, so the rig is not opened"
    e = files.get(p.name)
    if e is None:
        return None
    return f"rig file {p.name} is kept as evidence and cannot be opened: {e.get('reason', 'no reason given')}"


@dataclass
class Rig:
    name: str
    vehicle: dict                                   # {"repo", "tag", "commit"}
    sensors: List[Sensor] = field(default_factory=list)
    description: str = ""
    created_utc: str = ""
    modified_utc: str = ""
    created_with: dict = field(default_factory=dict)
    schema: str = SCHEMA
    extra: dict = field(default_factory=dict)       # unknown top-level keys preserved on round trip

    # ------------------------------------------------------------------ io
    def to_dict(self) -> dict:
        d = dict(schema=self.schema, name=self.name, description=self.description, created_utc=self.created_utc,
                 modified_utc=self.modified_utc, created_with=dict(self.created_with), vehicle=dict(self.vehicle),
                 sensors=[s.to_dict() for s in self.sensors])
        d.update(copy.deepcopy(self.extra))
        return d

    @classmethod
    def from_dict(cls, d: dict) -> "Rig":
        from mybots_runtime import supported
        old = old_project_refusal(d)                # bug 34: an older version's project file, said as such, first
        if old:
            raise RigRefused(old)
        why = kind_refusals(d)                      # bug 35: keys of the wrong kind, by name, before any rule reads them
        if why:
            raise RigRefused("; ".join(why))
        not_in_version = _types.rig_dict_refusals(d)   # radar, RTX Acoustic (planned), Physics Raycast (removed)
        if not_in_version:
            raise RigRefused("; ".join(not_in_version))
        why = entry_refusals(d)                     # R-A3: keys of the wrong kind, by name (before the profile is read)
        if why:
            raise RigRefused("; ".join(why))
        supported.check_rig_dict(d)                 # V11-supported: unsupported lidars are refused at load, no override
        why = design_refusals(d)                    # design mounts only (owner 2026-12-15): refused, never changed
        if why:
            raise RigRefused("; ".join(why))
        why = value_refusals(d)                     # D7 (fix round 2026-12-25): impossible values, refused, never changed
        if why:
            raise RigRefused("; ".join(why))
        known = {"schema", "name", "description", "created_utc", "modified_utc", "created_with", "vehicle", "sensors"}
        return cls(name=d.get("name", ""), vehicle=dict(d.get("vehicle") or {}),
                   sensors=[Sensor.from_dict(s) for s in d.get("sensors", [])], description=d.get("description", ""),
                   created_utc=d.get("created_utc", ""), modified_utc=d.get("modified_utc", ""),
                   created_with=dict(d.get("created_with") or {}), schema=d.get("schema", ""),
                   extra={k: v for k, v in d.items() if k not in known})

    def dumps(self) -> str:
        return json.dumps(self.to_dict(), indent=2, sort_keys=False) + "\n"

    def save(self, path) -> Path:
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(path.suffix + ".tmp")
        tmp.write_text(self.dumps())
        tmp.replace(path)                            # atomic on POSIX
        return path

    @classmethod
    def load(cls, path) -> "Rig":
        why = evidence_only_reason(path)
        if why:
            raise RigRefused(why)
        # bug 36: a whole number longer than Python reads, or a decimal too large for a float, is read as a
        # LongNumber and refused by name (Rig.from_dict), never with Python's words
        try:
            d = json.loads(Path(path).read_text(), parse_int=_read_int, parse_float=_read_float)
        except RecursionError:                          # nested so deeply that Python cannot read it
            raise RigRefused(NESTED_TOO_DEEPLY) from None
        return cls.from_dict(d)

    def sha256(self) -> str:
        """Content hash of the canonical form (key-sorted, compact), independent of formatting."""
        return hashlib.sha256(json.dumps(self.to_dict(), sort_keys=True, separators=(",", ":")).encode()).hexdigest()

    # ------------------------------------------------------------------ helpers
    def sensor(self, sensor_id: str) -> Optional[Sensor]:
        return next((s for s in self.sensors if s.id == sensor_id), None)

    def sensor_on(self, mount: str) -> Optional[Sensor]:
        return next((s for s in self.sensors if s.mount == mount), None)
