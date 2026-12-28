"""Plain words for the Sensors screen (tab 2: mount table, settings panel, sensor picker) and for the runtime's rig
validation messages wherever the app shows them (brand pass part B, PARTB_B2_TABLE_2026-12-24.md rows S1-S41 and
R11-R27; user decision D21: runtime messages are reworded inside the app only).

Nothing here changes a decision, a level, a code or a saved text: the runtime (``mybots_runtime``), its CLI and its log
lines keep their own messages. Each runtime message is matched by its message code and its exact form (the f-strings
of ``mybots_runtime/rig/validate.py``); a message whose form is not known is shown as it is. Developer mode
(``AppState.developer``) shows the runtime's own text as well. Pure python, no omni import."""
from __future__ import annotations

import re
from typing import Optional

from mybots_runtime.rig import sensor_types

from .rig_words import _sentence                       # Bug 71: the vehicle's reason as a sentence (as blocker_text)


def developer(state) -> bool:
    return bool(getattr(state, "developer", False))


# ------------------------------------------------------------------------------------------------ names
def mount_name(state, mount: Optional[str]) -> str:
    """The vehicle's own name of a mount ("Roof lidar"), else the mount id as written (an unknown mount has no name)."""
    if not mount:
        return ""
    veh = getattr(state, "vehicle", None) if state is not None else None
    for attr in ("selectable", "mounts"):
        m = (getattr(veh, attr, None) or {}).get(mount) if veh is not None else None
        if m is not None and getattr(m, "human_name", None):
            return str(m.human_name)
    return str(mount)


def profile_name(state, name: str) -> str:
    """The display name of the profile `name` ("Realsense D455"); the name as written when it is not in the table."""
    profiles = getattr(state, "profiles", None) if state is not None else None
    if profiles is not None:
        try:
            for p in profiles.all():
                if p.name == name and getattr(p, "display_name", None):
                    return str(p.display_name)
        except Exception:                                   # noqa: BLE001  (a test table without all())
            pass
    return str(name)


# S37 / decision 12: the lens models of the NVIDIA camera profiles (data/sensor_profiles camera_lenses-isaac-6.1.0.json,
# through mybots_runtime.sensors.lens), each said in plain words; an unknown model is shown as written
LENS_WORDS = {
    "pinhole": "pinhole lens",
    "opencvPinhole (zero distortion, centred)": "pinhole lens (no distortion)",
    "opencvPinhole with radial/tangential distortion (k1..k6, p1, p2)": "pinhole lens with distortion",
    "fisheyePolynomial + rational_polynomial physical distortion": "fisheye lens (polynomial model, with distortion)",
    "fisheyePolynomial + kannalaBrandt physical distortion": "fisheye lens (polynomial model, with distortion)",
    "opencvFisheye, k1..k4 = 0 (NVIDIA OmniLensDistortionOpenCvFisheyeAPI)": "OpenCV fisheye lens (no distortion)",
}


def lens_words(model, dev: bool = False) -> str:
    m = "" if model is None else str(model)
    plain = LENS_WORDS.get(m, m)
    return f"{plain} [{m}]" if dev and plain != m else plain


# ------------------------------------------------------------------------------------------------ the blind mount
def blind_text(state, mount: str, dev: bool = False) -> str:
    """S4 / R16: a mount that is blind in simulation on this vehicle (a documented mount exception of the vehicle
    release). The word "blind", the check status, the reason and the refusal all stay; only the mount id is named."""
    exc = (getattr(state.vehicle, "mount_exceptions", None) or {}).get(mount) or {}
    if not exc.get("reason"):                               # not a vehicle mount exception: the message as written
        return state.blind_message(mount)
    text = (f"{mount_name(state, mount)} is blind in simulation on this vehicle (vehicle mount check: "
            f"{exc.get('status')}). {_sentence(exc.get('reason'))} Drive is refused with this rig.")
    return f"{text} [{state.blind_message(mount)}]" if dev else text


# ------------------------------------------------------------------------------------------------ validation messages
def _setting(key: str) -> str:
    return {"rate_hz": "rate", "resolution": "resolution", "hfov_deg": "horizontal field of view"}.get(key, key)


def _fmt_apart(v: float, others) -> str:
    """`v` with :g (6 significant digits), or with more digits until the text differs from each of `others` it is not
    equal to: a value is never rounded onto a limit or a choice it is compared with (review 2 of 073462d: 60.0000001
    read "60 Hz" against a 60 Hz maximum; the rule of calibration_core._fmt_num, by comparison)."""
    others = [o for o in others if o != v]
    for p in range(6, 18):
        txt = f"{v:.{p}g}"
        if all(float(txt) != o for o in others):
            return txt
    return repr(v)


def _nums_apart(texts):
    """The number texts of one message, each shown apart from the others (a text that is not a number as written)."""
    vals = []
    for t in texts:
        try:
            vals.append(float(t))
        except (TypeError, ValueError):
            vals.append(None)
    nums = [x for x in vals if x is not None]
    return [str(t) if x is None else _fmt_apart(x, nums) for t, x in zip(texts, vals)]


_RES = re.compile(r"\[\s*(\d+),\s*(\d+)\s*\]")


def _range_text(key: str, value: str, lo: str, hi: str) -> str:
    if key == "rate_hz":
        v, a, b = _nums_apart([value, lo, hi])
        if lo == "None" and hi != "None":
            return f"Rate {v} Hz is above the maximum of {b} Hz."
        if hi == "None" and lo != "None":
            return f"Rate {v} Hz is below the minimum of {a} Hz."
        return f"Rate {v} Hz is outside the allowed range {a} to {b} Hz."
    res = lambda s: _RES.sub(r"\1x\2", s)    # noqa: E731  [1280, 720] -> 1280x720
    return f'The setting "{_setting(key)}" is {res(value)}, outside the allowed range {res(lo)} to {res(hi)}.'


# one limit of "outside [{lo}, {hi}]" (R/rig/validate.py): a list ("[64, 64]", a resolution) or a scalar ("60.0", None)
_LIMIT = r"\[[^\[\]]*\]|[^\[\],]+"


def _fixed_rate_text(state, name: str, shown: str, where=None) -> str:
    """Screen fix 3 (2026-12-25): a rate set in the rig for a profile that fixes it; what to do, with no raw field
    name. Screen fix 1 (2026-12-25, round 2): the two values, as the Drive line gives them (rig_words.blocker_text),
    when they are known: the rig's rate from the open rig's sensor entry named by the issue's `where`, the profile's
    rate from the profile table (the Sensors panel's "Profile rate"). A value that is not known is left out (none is
    made up); the words are the same as the Drive line's."""
    what = "scan rate" if _profile_type(state, name) == "lidar" else "rate"
    rig_hz, prof_hz = _fixed_rate_values(state, name, where)
    by = f"the profile {shown}" + (f" ({prof_hz:g} Hz)" if prof_hz is not None else "")
    if rig_hz is None:
        return f"The {what} is fixed by {by}; the rig sets its own rate. Remove the rate from the rig, or choose a " \
               f"profile with the rate you need."
    choose = f", or choose a {rig_hz:g} Hz profile" if offers_rate(state, _where_sensor(state, name, where), rig_hz) \
        else ""                                             # bug 17: only a rate an offered profile of it has
    return f"The {what} is fixed by {by}; the rig sets {rig_hz:g} Hz. Remove the rate from the rig{choose}."


def offers_rate(state, sensor, hz) -> bool:
    """Bug 17: whether the picker offers a profile of this sensor's lidar (or camera) that runs at `hz`: the same vendor
    and model as the sensor's profile (catalogue.model_of: the profile table's family, else the profile's name), among
    the profiles offered for its type (catalogue.offered). False when that is not known (no state or sensor, a profile
    not in the table, a rate that is not a finite number): no rate is suggested that no offered profile has."""
    import math
    try:
        if sensor is None or not isinstance(hz, (int, float)) or isinstance(hz, bool) or not math.isfinite(hz):
            return False
        p = state.profile_of(sensor)
        if p is None:
            return False
        from . import catalogue
        model = catalogue.model_of(p)
        return any(q.vendor == p.vendor and catalogue.model_of(q) == model and isinstance(q.rate_hz, (int, float))
                   and not isinstance(q.rate_hz, bool) and abs(float(q.rate_hz) - float(hz)) < 1e-9
                   for q in catalogue.offered(state.profiles, p.type))
    except Exception:                                       # noqa: BLE001  (a test state without a profile table)
        return False


def _where_sensor(state, name: str, where):
    """The open rig's sensor that an issue's `where` names ("sensors[<i>]:<id>") when its profile is `name`, or None."""
    m = re.fullmatch(r"sensors\[(?P<i>\d+)\]:(?P<id>.*)", str(where or ""))
    sensors = list(getattr(getattr(state, "rig", None), "sensors", None) or []) if m else []
    i = int(m.group("i")) if m else -1
    s = sensors[i] if 0 <= i < len(sensors) else None
    if s is None or str(getattr(s, "id", "")) != m.group("id") or (getattr(s, "profile", None) or {}).get("name") != name:
        return None
    return s


def _fixed_rate_values(state, name: str, where):
    """(rig rate, profile rate) in Hz of the sensor the issue names ("sensors[<i>]:<id>"), each None when not known:
    no state or where, no such sensor, its profile is not `name`, or the value is not a finite number."""
    import math
    s = _where_sensor(state, name, where)
    if s is None:
        return None, None

    def num(x):
        try:
            v = float(x)
        except (TypeError, ValueError):
            return None
        return v if math.isfinite(v) and not isinstance(x, bool) else None
    rig_hz = num((getattr(s, "params", None) or {}).get("rate_hz"))
    try:
        p = state.profile_of(s)
    except Exception:                                       # noqa: BLE001  (a test state without a profile table)
        p = None
    prof_hz = num(getattr(p, "rate_hz", None)) if p is not None and getattr(p, "name", None) == name else None
    return rig_hz, prof_hz


def _profile_type(state, name: str) -> Optional[str]:
    profiles = getattr(state, "profiles", None) if state is not None else None
    try:
        types = {p.type for p in profiles.all() if p.name == name} if profiles is not None else set()
    except Exception:                                       # noqa: BLE001  (a test table without all())
        types = set()
    return types.pop() if len(types) == 1 else None


def _rules(state, where=None):
    """(code, pattern, plain text) of the runtime's rig validation messages (R/rig/validate.py validate), in its order.
    The `where` prefix ("{sensor id}: ") is added by the screens, so no text starts with it."""
    mn = lambda m: mount_name(state, m.group("slot"))                     # noqa: E731
    pn = lambda m: profile_name(state, m.group("p"))                      # noqa: E731
    return (
        ("schema", r"unsupported schema '.*' \(expected '.*'\)", lambda m: "This rig file is in a format this version cannot read."),
        ("vehicle_tag", r"rig does not record the vehicle release \(vehicle\.tag\)",
         lambda m: "The rig file does not say which vehicle it was made for."),
        ("vehicle_mismatch", r"rig was made for vehicle (?P<a>\S+) but (?P<b>\S+) is pinned; re-validate the rig against "
                             r"(?P=b) \(mounts and poses\) and update vehicle\.tag",
         lambda m: f"This rig was made for vehicle {m.group('a')}, but vehicle {m.group('b')} is loaded. Check its mounts "
                   f"and sensor positions against {m.group('b')}."),
        ("mount_taken", r"mount '(?P<slot>[^']*)' already has sensor '(?P<id>[^']*)' \(one sensor per mount\)",
         lambda m: f"The {mn(m)} mount already has sensor '{m.group('id')}' (one sensor per mount)."),
        ("mount_unknown", r"mount '(?P<slot>[^']*)' does not exist on the pinned vehicle release",
         lambda m: f"Mount '{m.group('slot')}' does not exist on vehicle {getattr(state, 'pinned_vehicle_tag', '')}."
         if getattr(state, "pinned_vehicle_tag", None) else f"Mount '{m.group('slot')}' does not exist on this vehicle."),
        ("mount_documented_exception", r"mount '(?P<slot>[^']*)' is blind in simulation on this vehicle: vehicle mount "
                                       r"check (?P<st>.*?): (?P<reason>.*) Running a simulation with this rig is refused\.",
         lambda m: f"The {mn(m)} mount is blind in simulation on this vehicle. {_sentence(m.group('reason'))} Running a "
                   f"simulation with this rig is refused."),
        ("mount_category", r"a (?P<t>\S+) goes only on a (?P<cat>\S+) mount; '(?P<slot>[^']*)' is a (?P<mc>\S+) mount",
         lambda m: f"A {m.group('t')} goes only on a {m.group('cat')} mount; the {mn(m)} mount is a {m.group('mc')} mount."),
        ("profile_source", r"profile\.source must be one of .*",
         lambda m: "This sensor's profile source is not one this version knows."),
        ("placeholder", r"design placeholder: coverage only, no RTX sensor will be created at Drive",
         lambda m: "Placeholder sensor: shown for coverage only. It produces no data when you drive."),
        ("profile_not_supported", r"(?P<p>.+?) is not supported in this release; see \S+(?P<generic> \(source .*\))? "
                                  r"\(sensor (?P<id>[^,]+), mount (?P<slot>[^)]+)\)",
         lambda m: f"{pn(m)} is not supported in this version (sensor {m.group('id')}, {mn(m)})."
                   + (" The generic camera was removed; only verified NVIDIA camera profiles are available."
                      if m.group("generic") else "")),
        ("profile_unknown", r"no (?P<t>\S+) profile '(?P<p>[^']*)' \((?P<src>[^)]*)\) for Isaac (?P<v>\S+)",
         lambda m: f"No {m.group('t')} profile '{m.group('p')}' exists for Isaac Sim {m.group('v')}."),
        ("profile_isaac", r"profile is for Isaac (?P<a>\S+), running (?P<b>\S+)",
         lambda m: f"This profile was made for Isaac Sim {m.group('a')}; this version runs Isaac Sim {m.group('b')}."),
        ("param_not_overridable", r"parameter '(?P<k>[^']*)' cannot be overridden for (?P<p>.+)",
         lambda m: _fixed_rate_text(state, m.group("p"), pn(m), where) if m.group("k") == "rate_hz"
         else f'The setting "{_setting(m.group("k"))}" cannot be changed for {pn(m)}.'),
        ("param_type", r"parameter '(?P<k>[^']*)' has the wrong shape/type",
         lambda m: f'The setting "{_setting(m.group("k"))}" has a value of the wrong kind.'),
        ("param_range", r"parameter '(?P<k>[^']*)'=(?P<v>.+) outside \[(?P<lo>" + _LIMIT + r"), (?P<hi>" + _LIMIT + r")\]",
         lambda m: _range_text(m.group("k"), m.group("v"), m.group("lo"), m.group("hi"))),
        ("example_profile", r"'(?P<p>[^']*)' is an NVIDIA example configuration, not a product",
         lambda m: f"'{pn(m)}' is an NVIDIA example configuration, not a real product."),
        ("lens_model_not_applied", r"'(?P<p>[^']*)': lens model '(?P<model>.*)' is not applied yet - simulated as a "
                                   r"pinhole with the profile's (?P<h>\S+) deg horizontal FOV",
         lambda m: f"'{pn(m)}': its lens model ({lens_words(m.group('model'))}) is not simulated yet; it is simulated as "
                   f"a pinhole camera with the profile's {m.group('h')} degrees horizontal field of view."),
    )


def validation_text(code, message: str, state=None, where=None) -> Optional[str]:
    """The plain text of one runtime validation message, or None when its (code, form) is not one of the known ones
    (then the message is shown as it is). A refused sensor type ("<type>_unsupported": radar, NVIDIA RTX Acoustic)
    says "Coming in v0.3.0" (B4); the runtime's PLANNED_TEXT stays in Developer mode."""
    msg = "" if message is None else str(message)
    if code and str(code).endswith("_unsupported") and msg in (sensor_types.RADAR_MESSAGE, sensor_types.ACOUSTIC_MESSAGE):
        from .catalogue import COMING_TEXT
        return f"{msg[: -len(sensor_types.PLANNED_TEXT)].rstrip()} {COMING_TEXT}."
    for c, pat, make in _rules(state, where):
        if c == code:
            m = re.fullmatch(pat, msg)
            if m:
                return make(m)
    return None


# ------------------------------------------------------------------------------------------------ picker refusals
def pick_refusal(state, mount: str, exc: BaseException, dev: bool = False) -> str:
    """S9-S13 (and S14, B4): AppState.pick / assign refuse with their own exception texts (logged and kept as they
    are); the picker card shows them in plain words. Developer mode adds the raw text."""
    raw = str(exc.args[0]) if getattr(exc, "args", None) else str(exc)
    rx = [
        (r"profile (?P<src>[^/]+)/(?P<name>.+)",
         lambda m: f"This sensor profile is not available for Isaac Sim {state.profiles.isaac_version}."),
        (r"a (?P<t>\S+) goes only on a (?P<want>\S+) mount, not on the (?P<cat>\S+) mount '(?P<slot>[^']*)'",
         lambda m: f"A {m.group('t')} can only go on a {m.group('want')} mount; {mount_name(state, m.group('slot'))} is "
                   f"a {m.group('cat')} mount."),
        (r"a rig has one lidar, on the roof lidar mount", lambda m: "A rig has one lidar, on the roof lidar mount."),
        (r"(?P<src>[^/:]+)/(?P<name>[^:]+): the OpenRobotaxi-defined generic camera is removed .*",
         lambda m: "The generic camera has been removed: it is not an NVIDIA profile and was not checked. Choose an "
                   "NVIDIA camera instead."),
        (r"(?P<label>.+): " + re.escape(sensor_types.PLANNED_TEXT),
         lambda m: f"{m.group('label')}: Coming in v0.3.0."),
        (r"\S+: not offered", lambda m: "This sensor type cannot be chosen on this mount."),
        (r"click|keyboard", lambda m: "This choice could not be applied."),
    ]
    text = None
    if isinstance(exc, KeyError) and raw == mount:
        text = "No sensor can be placed on this mount."
    for pat, make in rx:
        if text is None:
            m = re.fullmatch(pat, raw)
            if m:
                text = make(m)
    if text is None:
        return raw
    return f"{text} [{raw}]" if dev else text


# ------------------------------------------------------------------------------------------------ rates
RATE_SOURCE_WORDS = {"rig (params.rate_hz)": "Set in this rig", "profile rate (profile table)": "From the sensor profile",
                     "runtime default (no rate in the rig or the profile)":
                         "Default rate (neither the rig nor the profile gives one)",
                     "OR68 vehicle data (sensors.json rate_hz), not an NVIDIA value": "OR68 vehicle data, not an NVIDIA value"}


def rate_source_text(source: str, dev: bool = False) -> str:
    """S24 / S38: where a rate comes from, in plain words; the raw source in Developer mode."""
    s = "" if source is None else str(source)
    m = re.fullmatch(r"profile (?P<p>.+) \(profile table\)", s)
    plain = RATE_SOURCE_WORDS.get(s) or (f"From the profile {m.group('p')}" if m else s)
    return f"{plain} [{s}]" if dev and plain != s else plain


def rate_refusal(hz, choices, raw: str, dev: bool = False) -> str:
    """S26: a rate that is not one of the offered ones (AppState.set_rate's ValueError "<hz> Hz is not one of [...]")."""
    shown = _nums_apart([hz] + list(choices))                   # never rounded onto a choice (review 2 of 073462d)
    text = f"{shown[0]} Hz is not available for this sensor. Choose one of: {', '.join(shown[1:])} Hz."
    return f"{text} [{raw}]" if dev else text


def params_text(params: Optional[dict], dev: bool = False) -> str:
    """S30: what the rig changes against the profile (cameras: rate and resolution; lidars nothing)."""
    p = dict(params or {})
    if dev:
        return f"params: {p or '{}'}"
    if not p:
        return "Nothing changed: the profile's values are used"
    parts = []
    for k, v in p.items():
        if k == "rate_hz":
            parts.append(f"rate {float(v):g} Hz")
        elif k == "resolution" and isinstance(v, (list, tuple)) and len(v) == 2:
            parts.append(f"resolution {v[0]}x{v[1]}")
        elif k == "hfov_deg":
            parts.append(f"horizontal field of view {float(v):g} deg")
        else:
            parts.append(f"{k} {v}")
    return "Changed in this rig: " + ", ".join(parts)
