"""The single Studio state store (DESIGN §5.2): rig document, selection, validation, step, display options.

Views subscribe and redraw from it; every UI action is a command here, so UI tests drive exactly what a click does
(and the stale-summary bug class of the old Studio, F18, cannot happen). Pure: no Kit imports.
"""
from __future__ import annotations

import copy
import json
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

from mybots_runtime.rig import sensor_types
from mybots_runtime.rig.model import Rig, Sensor
from mybots_runtime.rig.validate import (Issue, documented_exception_message, errors as rig_errors, simulation_blockers,
                                         validate as rig_validate)

STEPS = ("Vehicle", "Sensors", "Coverage", "Rig", "Drive", "Recordings", "Calibration")
BUILT_STEPS = ("Vehicle", "Sensors", "Coverage", "Rig", "Drive", "Recordings", "Calibration")   # M5 build order; Calibration: v0.2.0 row C
CAR_PLACES = (("garage_bay", "Garage bay"), ("garage_exit_lane", "Route start"),
              ("hall_turntable_facing_targets", "Calibration turntable"))
FOV_RANGE_DEFAULT = {"camera": 4.0, "lidar": 8.0}         # display length of the FOV shapes (m); owner default
GROUP_ORDER = (("Front", "f"), ("Roof", "r"), ("Side", "s"), ("Rear", "b"))


@dataclass
class Event:
    kind: str                                            # "selection" | "rig" | "step" | "display" | "rtx"
    detail: dict = field(default_factory=dict)


SIDE_VIEW_H_DEFAULT, SIDE_VIEW_H_MIN, SIDE_VIEW_H_MAX = 230, 90, 520      # Coverage side view (px)
EXAMPLE_RIGS = ("rigs", "examples")                      # the example rigs that come with the app (below the repo root)


def is_example_rig(path) -> bool:
    """D5 (owner rule 2026-12-25: "An example rig that comes with the app can never be replaced"): True for a rig file
    in the app's example folder (rigs/examples)."""
    from .paths import repo_root
    try:
        return Path(path).resolve().parent == repo_root().joinpath(*EXAMPLE_RIGS).resolve()
    except (OSError, RuntimeError, TypeError, ValueError):
        return False


def fields_not_used(path) -> List[Tuple[str, str]]:
    """Q8 (owner 2026-12-26): the fields of the rig file `path` that this version does not use: what the rig loader
    (Rig.from_dict) ignores, so the next Save (Rig.to_dict) does not write it, e.g. a field added by hand to a sensor
    entry. [(where, field)], `where` as the rig validation writes it ("rig" or "sensors[<i>]:<id>"), `field` the key
    (dotted below that entry). Read only: the file, the rig, its canonical form and sha256 are not changed. [] when
    the file cannot be read or is refused (that is said elsewhere, by name)."""
    try:
        raw = json.loads(Path(path).read_text())
        kept = Rig.from_dict(copy.deepcopy(raw)).to_dict()
    except Exception:                                    # noqa: BLE001  (not readable / refused: no such warning)
        return []
    out: List[Tuple[str, str]] = []

    def walk(a, b, where, prefix):
        if not (isinstance(a, dict) and isinstance(b, dict)):
            return
        for k, v in a.items():
            if k not in b:
                out.append((where, f"{prefix}{k}"))
            elif where == "rig" and not prefix and k == "sensors" and isinstance(v, list) and isinstance(b[k], list):
                for i, (sa, sb) in enumerate(zip(v, b[k])):
                    sid = sa.get("id") if isinstance(sa, dict) else None
                    walk(sa, sb, f"sensors[{i}]:{sid or '?'}", "")
            else:
                walk(v, b[k], where, f"{prefix}{k}.")
    walk(raw, kept, "rig", "")
    return out


# Bug 35 (owner message 12: "refuse the file with a clear message and keep the open rig"): an error while a rig file
# is read or checked (a refusal names its own reason) keeps the open rig and is shown as the reason the file was not
# opened ("Rig file <path> not opened: " + OPEN_ERROR); the error itself and its traceback go to the log.
OPEN_ERROR = "OpenRobotaxi could not check it because of an internal error; the details are in the log"
# Bug 68: an error while a vehicle chosen on the Vehicle screen is opened (its start rig, core/startup.start_rig) keeps
# the open rig and is said under the vehicles and in Problems ("Vehicle not changed"); the error and its traceback go
# to the log.
VEHICLE_ERROR = ("Vehicle not changed: OpenRobotaxi could not open the start rig of vehicle {tag} because of an internal "
                 "error; the details are in the log.")


START_EMPTY_DESCRIPTION = "Started empty: the start rig could not be opened. Not saved until you save it."


def start_state(vehicle, profiles, pin, pins_info: dict, working, example, log=None) -> "AppState":
    """The state the Studio starts with (bug 35, owner message 12: "If the start rig is damaged, the app must still
    start"). The usual start first: core/startup.start_rig (the working copy, else the shipped example, the refusal
    named). If that raises, or the rig it chose cannot be checked, the shipped example; if that cannot be opened either,
    an empty rig of the pinned vehicle `pin` (no sensors, not saved: a new file name next to the working copy). Every
    rig that was not opened is named with its reason in pins_info["rig_load_error"]; an error (not a refusal) goes to
    `log` with its traceback. No rig file is changed."""
    import traceback
    from .startup import open_rig, refused_message, start_rig
    working, example = Path(working), Path(example)
    errs: List[str] = []

    def failed(path, e) -> str:
        if log is not None:
            log(f"[mybots.studio] start rig {path} not opened: {e}\n{traceback.format_exc()}")
        return refused_message(path, OPEN_ERROR)

    def reason(path):
        """(rig, None) when `path` opens as the start rig, else (None, why), in core/startup's words."""
        if not path.exists():
            return None, refused_message(path, "it is not there and could not be copied from the example rig")
        try:
            rig, err = open_rig(path)
        except Exception as e:                           # noqa: BLE001  (not a refusal: an error)
            return None, failed(path, e)
        t = (rig.vehicle or {}).get("tag") if rig is not None else pin.tag
        if path != example and t != pin.tag:             # start_rig's own words (the example is not asked, as there)
            return None, refused_message(path, f"it was made for vehicle {t}; OpenRobotaxi starts with {pin.tag}")
        return rig, err

    def state(rig, path) -> "AppState":
        info = dict(pins_info)
        if errs:
            info["rig_load_error"] = ". ".join(e.rstrip(". ") for e in errs[:-1]) + (". " if errs[:-1] else "") + errs[-1]
        return AppState(vehicle, profiles, rig, path, pin.tag, info)

    try:
        rig, path, err = start_rig(working, example, pin.tag)        # the usual start and its fallback
        errs += [err] if err else []
    except Exception as e:                               # noqa: BLE001  (not a refusal: start_rig says those itself)
        if log is not None:
            log(f"[mybots.studio] start rig not chosen: {e}\n{traceback.format_exc()}")
        rig, why = reason(working)
        path = working
        if rig is None:
            errs.append(why)
            rig, why = reason(example)
            path = example
            errs += [why] if why else []
    tried = {path} if rig is not None else {working, example}
    while rig is not None:
        try:
            return state(rig, path)
        except Exception as e:                           # noqa: BLE001  (the chosen rig cannot be checked)
            errs.append(failed(path, e))
            rig = None
            if example not in tried:                     # the shipped example next
                tried.add(example)
                rig, why = reason(example)
                path = example
                errs += [why] if why else []
    name = f"{example.name.replace('.rig.json', '')}_no_sensors"   # as start_rig's empty rig (D4)
    empty = Rig(name=name, vehicle=dict(repo=pin.extra.get("repo", pin.name), tag=pin.tag, commit=pin.commit),
                description=START_EMPTY_DESCRIPTION)
    path, n = working.parent / f"{name}.rig.json", 2      # a new file name: never an existing file
    while path.exists():
        path, n = working.parent / f"{name}_{n}.rig.json", n + 1
    errs.append(f"OpenRobotaxi started with an empty rig ({path.name}, not saved).")
    return state(empty, path)


def example_not_saved(path) -> str:
    """Why AppState.save refuses an example rig (shown as "Not saved: ..." by core/rig_words.not_saved_text)."""
    return (f"rig {Path(path).name.replace('.rig.json', '')} is an example rig that comes with the app and is never "
            f"changed; use Save as to keep your changes under another name")


class AppState:
    def __init__(self, vehicle, profiles, rig: Rig, rig_path: Optional[Path], pinned_vehicle_tag: str, pins_info: dict):
        self.vehicle, self.profiles = vehicle, profiles
        self.rig, self.rig_path = rig, Path(rig_path) if rig_path else None
        self.pinned_vehicle_tag, self.pins_info = pinned_vehicle_tag, pins_info
        self.dirty = False
        self.step = "Vehicle"
        self.selected_mount: Optional[str] = None
        self.minimap = False
        self.rtx_output: Optional[dict] = None           # {"sensor_id", "state": "starting"|"shown"|"failed", ...}
        self.picker_open = False
        self.picker_query = ""
        self.developer = False                           # Developer mode: full Isaac interface
        self.fov_range = dict(FOV_RANGE_DEFAULT)
        self.car_place = "garage_exit_lane"
        self.coverage_scope = "all"                      # "all" | "selected"
        self.side_view = True
        self.side_view_collapsed = False                 # Coverage side view (drawn over the viewport): header only
        self.side_view_h = SIDE_VIEW_H_DEFAULT          # its height in px (resizable; the viewport is not resized)
        self.live_view: Optional[dict] = None            # Coverage live view: {"sensor_id", "state", ...}
        self.drive = dict(route="garage_exit_short", time_of_day="day", mode="run", record=True, driver="route")
        self.run: Optional[dict] = None                  # {"run_dir", "mode", "state": releasing|starting|running|finished|failed}
        self.calibration = dict(rehearsal=True, ultrasonic="")   # Calibration setup (core/calibration_core.py); ultrasonic: always "" in v0.2.0
        self.cal_run: Optional[dict] = None              # the calibration run as the monitor sees it (snapshot + table)
        self.gpu_mem = dict(start=None, now=None)
        self.rec = dict(selected=None, scrub_ns=None, show_manifest=False, show_trash=False, confirm=None, filter="", copied=None,
                        restore_error=None)
        self._subs: List[Callable[[Event], None]] = []
        self.fields_not_used = fields_not_used(self.rig_path) if self.rig_path else []   # Q8: until saved or closed
        self.issues = []
        self._revalidate()

    # ------------------------------------------------------------------ observers
    def subscribe(self, fn: Callable[[Event], None]):
        self._subs.append(fn)

    def set_vehicle(self, vehicle, tag: str, pins_info: dict):
        """The vehicle of the rig that is being opened (the caller sets the rig and emits the event)."""
        self.vehicle, self.pinned_vehicle_tag = vehicle, tag
        self.pins_info.update(pins_info)
        if self.selected_mount not in vehicle.selectable:
            self.selected_mount = None
        self.rtx_output = self.live_view = None

    def _emit(self, kind, **detail):
        ev = Event(kind, detail)
        for fn in list(self._subs):
            fn(ev)

    def _revalidate(self):
        self.issues = self.check_rig(self.rig, getattr(self, "rig_path", None), self.vehicle, self.pinned_vehicle_tag,
                                     getattr(self, "fields_not_used", []))

    def check_rig(self, rig, path, vehicle, tag, unused) -> list:
        """The issues of `rig` (from the file `path`, for `vehicle` / pinned `tag`, with `unused`: the fields of that file
        this version does not use), as _revalidate stores them. Bug 35 (owner message 12): extension.open_rig asks for
        them before it replaces the open rig, so an error here keeps the open rig."""
        from .rig_words import FIELD_NOT_USED, field_not_used_text
        # Q8 (owner 2026-12-26): a field of the opened file that this version does not use is a warning (it does not
        # block driving) until the rig is saved (save) or closed (another rig opened: extension.open_rig)
        example = bool(unused) and bool(path) and is_example_rig(path)   # R-A10: its Save is a Save as (owner, message 8)
        return rig_validate(rig, vehicle, self.profiles, tag) + [
            Issue("warning", FIELD_NOT_USED, where, field_not_used_text(name, where, example))
            for where, name in unused]

    # User 2026-12-25 (camera notes): the one place where the warning codes of plain_words.UNCOUNTED_CODES
    # (camera_unvalidated) leave the issues the screens draw and count. `issues` (and errors / warnings / issues_for,
    # which read it) are the counted ones; `uncounted_issues` keeps the others for Developer mode. The runtime's list
    # (rig_validate) is unchanged; nothing is saved from it.
    @property
    def issues(self):
        from .plain_words import counted
        return [i for i in self._all_issues if counted(i)]

    @issues.setter
    def issues(self, value):
        self._all_issues = list(value or [])

    @property
    def uncounted_issues(self):
        from .plain_words import counted
        return [i for i in self._all_issues if not counted(i)]

    # ------------------------------------------------------------------ derived
    @property
    def errors(self):
        return rig_errors(self.issues)

    @property
    def warnings(self):
        return [i for i in self.issues if i.level == "warning"]

    @property
    def simulation_blockers(self) -> List[str]:
        return simulation_blockers(self.rig, self.vehicle, self.profiles)

    def mount_groups(self, query: str = ""):
        q = query.strip().lower()
        out = []
        for title, prefix in GROUP_ORDER:
            ms = [(k, m) for k, m in sorted(self.vehicle.mounts.items()) if k.startswith(prefix)
                  and (not q or q in k.lower() or q in m.human_name.lower())]
            out.append((title, ms))
        us = [(k, m) for k, (m, _spec) in sorted(self.vehicle.ultrasonics.items()) if not q or q in k.lower() or q in m.human_name.lower()]
        title = "Ultrasonic, built in, information only"       # v0.2.0: no ultrasonic sensor can be placed (2026-12-22)
        return out + ([(title, us)] if us else [])

    def is_info_only(self, mount: str) -> bool:
        """A clickable mount that is shown for information only: nothing can be chosen on it (v0.2.0, user decision
        2026-12-22: the radar mounts and the ultrasonic heads; mybots_runtime.rig.sensor_types). Its picker shows only
        the two greyed-out entries."""
        if mount not in self.vehicle.selectable:
            return False
        if not sensor_types.takes_rig_sensor(self.vehicle, mount):
            return True
        cat = self.vehicle.selectable[mount].category
        return not sensor_types.picker_types(cat) and self.sensor_on(mount) is None

    def is_blind(self, mount: str) -> bool:
        return mount in self.vehicle.mount_exceptions

    def blind_message(self, mount: str) -> str:
        return documented_exception_message(mount, self.vehicle.mount_exceptions[mount])

    def sensor_on(self, mount: str) -> Optional[Sensor]:
        return self.rig.sensor_on(mount)

    def profile_of(self, s: Sensor):
        return self.profiles.get(s.profile.get("source", ""), s.type, s.profile.get("name", ""))

    def title(self, mount: Optional[str] = None) -> str:
        """Owner review 2026-11-22: the panel title shows mount and sensor, e.g.
        'Front centre radar mount · lidar: front_lidar'."""
        mount = mount or self.selected_mount
        if not mount:
            return "No mount selected"
        m = self.vehicle.selectable[mount]
        if self.is_info_only(mount):                      # C3 (user 2026-12-23): the "Not available ..." text is said
            if m.category == "radar":                     # once, in the panel's info line, not in the title as well
                return f"{m.human_name} mount"
            return f"{m.human_name} (built in)"
        s = self.sensor_on(mount)
        return f"{m.human_name} mount · " + (f"{s.type}: {s.id}" if s else "no sensor")

    def view_note(self, mount: Optional[str] = None, profile=None) -> Optional[str]:
        """The note (catalogue.view_note: a lidar's on a mount, user decision 2026-12-22; a camera profile's, user
        decision 2026-12-25) for `profile` as the picker offers it on `mount`, or, without `profile`, for the sensor that
        sits on `mount` (the Inspector). None = nothing to show. Information only: no command of this store reads it."""
        from . import catalogue
        mount = mount or self.selected_mount
        if profile is None:
            s = self.sensor_on(mount) if mount else None
            profile = self.profile_of(s) if s else None
        if profile is None:
            return None
        return catalogue.view_note(self.vehicle, self.pinned_vehicle_tag, mount, profile, self.profiles.isaac_version)

    def issues_for(self, mount: str):
        s = self.sensor_on(mount)
        if not s:
            return []
        return [i for i in self.issues if i.where.endswith(f":{s.id}")]

    def picker_type(self, mount: Optional[str] = None) -> str:
        mount = mount or self.selected_mount
        s = self.sensor_on(mount) if mount else None
        return self.vehicle.selectable[mount].category           # a sensor goes only on a mount of its own type

    # ------------------------------------------------------------------ commands
    def set_step(self, step: str):
        if step not in STEPS:
            raise ValueError(step)
        self.step = step
        self._emit("step", step=step)

    def select(self, mount: Optional[str]):
        if mount is not None and mount not in self.vehicle.selectable:
            raise KeyError(mount)
        self.selected_mount = mount
        self.picker_query = ""
        self._emit("selection", mount=mount)

    def set_developer(self, on: bool):
        self.developer = bool(on)
        self._emit("display", developer=self.developer)

    def set_fov_range(self, sensor_type: str, metres: float):
        if sensor_type not in self.fov_range:
            raise KeyError(sensor_type)
        self.fov_range[sensor_type] = max(0.5, min(200.0, float(metres)))
        self._emit("display", fov_range=dict(self.fov_range))

    def set_car_place(self, place: str):
        if place not in dict(CAR_PLACES):
            raise KeyError(place)
        self.car_place = place
        self._emit("place", place=place)

    def set_coverage(self, scope: Optional[str] = None, side_view: Optional[bool] = None):
        if scope is not None:
            if scope not in ("all", "selected"):
                raise ValueError(scope)
            self.coverage_scope = scope
        if side_view is not None:
            self.side_view = bool(side_view)
        self._emit("display", coverage=self.coverage_scope, side_view=self.side_view)

    def set_side_view(self, collapsed: Optional[bool] = None, height: Optional[float] = None):
        """Coverage side view layout: collapsed (header only) and/or height (clamped). It is an overlay over the fixed
        viewport, so neither changes the viewport's render target (DESIGN.md section 4.2)."""
        if collapsed is not None:
            self.side_view_collapsed = bool(collapsed)
        if height is not None:
            self.side_view_h = int(max(SIDE_VIEW_H_MIN, min(SIDE_VIEW_H_MAX, float(height))))
        self._emit("display", side_view_layout=True, collapsed=self.side_view_collapsed, height=self.side_view_h)

    def set_live_view(self, info: Optional[dict]):
        self.live_view = info
        self._emit("live", info=info)

    def coverage_sensors(self):
        """Sensors in the coverage scope (all, or the selected mount's sensor)."""
        if self.coverage_scope == "selected" and self.selected_mount:
            s = self.sensor_on(self.selected_mount)
            return [s] if s else []
        return [s for s in self.rig.sensors if s.enabled]

    def set_drive(self, **kw):
        """Drive setup: route, time_of_day (day|night), mode (run|preview), record (bool), driver (route|keyboard)."""
        allowed = dict(route=None, time_of_day=("day", "night"), mode=("run", "preview"), record=(True, False),
                       driver=("route", "keyboard"))
        for k, v in kw.items():
            if k not in allowed or (allowed[k] is not None and v not in allowed[k]):
                raise ValueError(f"{k}={v}")
            self.drive[k] = v
        if self.drive["mode"] == "run":
            self.drive["driver"] = "route"                  # keyboard driving is a Preview-drive feature (v0.1.0)
        self._emit("display", drive=dict(self.drive))

    def set_run(self, info: Optional[dict]):
        self.run = info
        self._emit("run", info=info)

    def set_calibration(self, **kw):
        """Calibration setup: rehearsal (bool; result.json "judged": false). `ultrasonic` accepts only "" (v0.2.0, user
        decision 2026-12-22: no ultrasonic heads in the room; any other value is refused with the reason)."""
        if kw.get("ultrasonic"):
            from .calibration_core import ultrasonic_refusal
            raise ValueError(ultrasonic_refusal(kw["ultrasonic"]))
        from .calibration_core import ULTRASONIC_CHOICES
        allowed = dict(rehearsal=(True, False), ultrasonic=ULTRASONIC_CHOICES)
        for k, v in kw.items():
            if k not in allowed or v not in allowed[k]:
                raise ValueError(f"{k}={v}")
            self.calibration[k] = v
        self._emit("calibration", **dict(self.calibration))

    def set_cal_run(self, info: Optional[dict], tick: bool = False):
        self.cal_run = info
        self._emit("cal_tick" if tick else "cal_run", info=info)

    def recheck_runs(self):
        """The "Check again" button of a Start refused for a run outside this Studio (core/active_runs): the process list
        was just read again; the setup screen is rebuilt from it (guard approved 2026-12-22)."""
        self._emit("start_check")

    def rename_rig(self, name: str):
        if not re.match(r"^[a-z0-9_]{1,64}$", name or ""):
            raise ValueError("rig name: lowercase letters, digits and '_'")
        self.rig.name = name
        self._changed(action="rename")

    # ---- Studio GPU memory (restart notice, core/run_mode.memory_notice)
    def set_gpu_mem(self, mib):
        if mib is None:
            return
        if self.gpu_mem["start"] is None:
            self.gpu_mem["start"] = mib
        self.gpu_mem["now"] = mib
        self._emit("gpu_mem", mib=mib)

    # ---- Recordings
    def select_recording(self, path: Optional[str]):
        self.rec.update(selected=path, scrub_ns=None, show_manifest=False, confirm=None, copied=None, restore_error=None)
        self._emit("rec", action="select", path=path)

    def set_rec(self, **kw):
        """Recordings view state: scrub_ns (time from the first frame), show_manifest, show_trash, confirm, filter."""
        for k in kw:
            if k not in ("scrub_ns", "show_manifest", "show_trash", "confirm", "filter", "copied", "restore_error"):
                raise KeyError(k)
        self.rec.update(kw)
        self._emit("rec", **{k: v for k, v in kw.items() if k != "scrub_ns"}, scrub=("scrub_ns" in kw))

    def set_minimap(self, on: bool):
        self.minimap = bool(on)
        self._emit("display", minimap=self.minimap)

    def set_picker(self, open_: bool, query: Optional[str] = None):
        self.picker_open = bool(open_)
        if query is not None:
            self.picker_query = query
        self._emit("display", picker=self.picker_open)

    def _refuse_if_nothing_to_choose(self, mount: str):
        """SensorNotAvailable with the greyed-out entry's text when `mount` is one on which nothing can be chosen in
        this version (a radar mount, an ultrasonic head)."""
        m = self.vehicle.selectable.get(mount)
        if m is None or sensor_types.picker_types(m.category):
            return
        for t in sensor_types.greyed_types():
            if sensor_types.mount_category(t) == m.category:
                raise sensor_types.SensorNotAvailable(sensor_types.refusal(t)[1])

    def pick(self, mount: str, entry, via: str = "click"):
        """The one way a picker row is activated, by mouse (`via` "click") or keyboard (`via` "keyboard": Enter or
        Space on the row). A greyed-out entry (catalogue.GreyedEntry: radar, NVIDIA RTX Acoustic) is never chosen:
        SensorNotAvailable with its text, the rig and the picker unchanged. Any other entry is a profile: assigned,
        and the picker closes."""
        if via not in ("click", "keyboard"):
            raise ValueError(via)
        if getattr(entry, "greyed", False) or not getattr(entry, "selectable", True):
            raise sensor_types.SensorNotAvailable(f"{entry.label}: {entry.text}")
        s = self.assign(mount, entry.source, entry.name, entry.type)
        self.set_picker(False)
        return s

    def _new_id(self, mount: str, type_: str) -> str:
        base = re.sub(r"[^a-z0-9_]", "_", f"{mount.split('_')[0]}_{type_}")
        sid, k = base, 2
        ids = {s.id for s in self.rig.sensors}
        while sid in ids:
            sid, k = f"{base}_{k}", k + 1
        return sid

    def assign(self, mount: str, source: str, name: str, type_: Optional[str] = None):
        """Choosing a profile in the picker assigns it (no separate Assign click; F22). Keeps id and output of a sensor
        already on the mount when the type stays the same. Only a profile of the mount's own type is accepted, and only
        one lidar per rig (owner decision 2026-12-15). A sensor type that is not in this version is refused first, with
        its text (radar, NVIDIA RTX Acoustic: "Not available in v0.2.0. Planned for v0.3.0."; NVIDIA Physics Raycast:
        removed; user decision 2026-12-22), whatever profile name is given. A sensor removed from the Studio (D4: the
        MyBots-defined generic camera, core/removed_sensors) is refused next."""
        ref = sensor_types.refusal(type_) if type_ else None
        if ref is not None:
            raise sensor_types.SensorNotAvailable(ref[1])
        from .removed_sensors import assign_refusal
        why = assign_refusal(source, name)
        if why:
            raise ValueError(why)
        prof = None
        for t in ([type_] if type_ else sensor_types.rig_types()):
            prof = self.profiles.get(source, t, name)
            if prof:
                break
        if prof is None:
            self._refuse_if_nothing_to_choose(mount)             # a radar mount or an ultrasonic head: say why
            raise KeyError(f"profile {source}/{name}")
        old = self.sensor_on(mount)
        rm = sensor_types.rig_mount(self.vehicle, mount)          # rig mounts (not the ultrasonic heads in v0.2.0)
        if rm is None:
            self._refuse_if_nothing_to_choose(mount)
            raise KeyError(mount)
        cat = rm.category
        params = {}
        if prof.type == "camera" and source == "custom":
            params = dict(hfov_deg=90, resolution=[960, 540], rate_hz=10)
        want = sensor_types.mount_category(prof.type)
        if want != cat:
            raise ValueError(f"a {prof.type} goes only on a {want} mount, not on the {cat} mount '{mount}'")
        if prof.type not in sensor_types.picker_types(cat):      # only types the picker lets the user choose
            raise sensor_types.SensorNotAvailable(f"{prof.type}: " + (sensor_types.refusal(prof.type) or ("", "not offered"))[1])
        if prof.type == "lidar" and any(x.type == "lidar" and x.mount != mount for x in self.rig.sensors):
            raise ValueError("a rig has one lidar, on the roof lidar mount")
        if old and old.type == prof.type:
            s = copy.deepcopy(old)
            s.profile = dict(source=source, name=name, **({"isaac": self.profiles.isaac_version} if source == "isaac_rtx" else {}))
            s.params = params if (source == "custom" and old.profile.get("source") != "custom") else (old.params if source == "custom" else {})
        else:
            s = Sensor(id=old.id if old and old.type == prof.type else self._new_id(mount, prof.type), mount=mount, type=prof.type,
                       profile=dict(source=source, name=name, **({"isaac": self.profiles.isaac_version} if source == "isaac_rtx" else {})),
                       params=params, output={})
        self.rig.sensors = [x for x in self.rig.sensors if x.mount != mount] + [s]
        self._changed(mount=mount, sensor=s.id, action="assign")
        return s

    def rate_choices(self, mount: str):
        """Rates offered for the sensor on `mount` (any-rate timing, 2026-11-26): a lidar's rate is fixed by its RTX
        profile; a camera may run at its profile rate or a common lower rate. Returns (profile_rate_hz, current_rate_hz,
        [choices])."""
        from mybots_runtime.rig.validate import sensor_rate_hz
        s = self.sensor_on(mount)
        if not s:
            raise KeyError(mount)
        p = self.profile_of(s)
        prof_rate = float(getattr(p, "rate_hz", None) or s.params.get("rate_hz") or 10)
        if s.type == "lidar" and s.profile.get("source") == "isaac_rtx":
            return prof_rate, sensor_rate_hz(s, self.profiles), [prof_rate]
        from mybots_runtime.rig.model import RATE_CHOICES_HZ as common   # D7: the loader refuses a camera rate
        ch = sorted({prof_rate} | {float(c) for c in common if c <= prof_rate + 1e-9})   # outside these (one list)
        return prof_rate, sensor_rate_hz(s, self.profiles), ch

    def timing(self):
        """The rig's render grid, physics rate P and the estimated RTF from the measured benchmark
        (data/timing_benchmark.json; None if not measured)."""
        from mybots_runtime.sim import timing as T
        rt = T.choose(T.rig_sensors(self.rig, self.profiles))
        return dict(grid_hz=rt.grid_hz, physics_hz=rt.physics_hz, render_policy=rt.render_policy,
                    gate_cameras=rt.gate_cameras, est_rtf=T.estimate_rtf(rt, T.load_benchmark()),
                    off_grid={k: v.max_offset_ns for k, v in rt.sensors.items() if not v.on_grid})

    def set_rate(self, mount: str, hz: float):
        """The sensor's simulated rate (rig params.rate_hz); must be one of rate_choices (acceptance 2026-11-23: a 60 Hz
        camera profile could not be run at all from the Studio)."""
        s = self.sensor_on(mount)
        if not s:
            raise KeyError(mount)
        _p, _c, ch = self.rate_choices(mount)
        if not any(abs(float(hz) - c) < 1e-9 for c in ch):
            raise ValueError(f"{hz} Hz is not one of {ch}")
        s.params = dict(s.params, rate_hz=int(hz) if float(hz).is_integer() else float(hz))
        self._changed(mount=mount, sensor=s.id, action="rate")

    def remove(self, mount: str):
        s = self.sensor_on(mount)
        if not s:
            return
        self.rig.sensors = [x for x in self.rig.sensors if x.mount != mount]
        if self.rtx_output and self.rtx_output.get("sensor_id") == s.id:
            self.set_rtx_output(None)
        self._changed(mount=mount, sensor=s.id, action="remove")

    def set_rtx_output(self, info: Optional[dict]):
        self.rtx_output = info
        self._emit("rtx", info=info)

    def save(self, path: Optional[Path] = None) -> Path:
        path = Path(path or self.rig_path)
        if is_example_rig(path):                         # D5: Save, Save and start, the questions' Save: never written
            raise ValueError(example_not_saved(path))
        if self.errors:
            raise ValueError("rig has errors: " + "; ".join(f"{i.where}: {i.message}" for i in self.errors))
        self.rig.save(path)
        self.rig_path, self.dirty = path, False
        if self.fields_not_used:                         # Q8: the saved file has none of them (Rig.to_dict)
            self.fields_not_used = []
            self._revalidate()
        self._emit("rig", action="save", path=str(path))
        return path

    def restore_rig_dict(self, d: dict, label: str = ""):
        """Undo / redo (core/ui_state.UndoStack): put back a rig snapshot taken by Rig.to_dict. It is loaded through
        Rig.from_dict (the same refusals as opening a file), revalidated and announced like any edit. No rule changes."""
        self.rig = Rig.from_dict(copy.deepcopy(d))        # the extension clears RTX output / live view on "restore"
        self._changed(action="restore", label=label)

    def _changed(self, **detail):
        self.dirty = True
        self._revalidate()
        self._emit("rig", **detail)
