"""Vehicle screen in plain words (brand pass part B, PARTB_B2_TABLE_2026-12-24.md rows V2-V17; display only).

The texts are made where they were (extension.py, core/startup.py, scene_setup.py, the watchdog notice) and are kept
there unchanged (logs, the Problems list's code). Both UIs pass them through the functions below: the normal view
gets the plain wording, Developer mode (``dev``) the text as it was made. A form not listed here is shown as it is;
nothing is hidden: every refusal and every error stays an error.
"""
from __future__ import annotations

import errno
import re
from pathlib import Path


def developer(state) -> bool:
    return bool(getattr(state, "developer", False))


def release_text(pi: dict, dev: bool = False) -> str:
    """V2, V3: the Vehicle release row (the tone is the caller's: a release candidate stays a warning)."""
    cand = bool(pi.get("vehicle_candidate"))
    if dev:
        return (f"{pi['vehicle_tag']}  ({pi['vehicle_commit'][:7]})  "
                + ("release candidate, read-only" if cand else "pinned, read-only"))
    return f"{pi['vehicle_tag']}" + (", release candidate (read-only)" if cand else " (read-only)")


def estimates_text(n: int, dev: bool = False) -> str:
    """V4 (still a warning)."""
    return f"{n} vehicle quantities are ESTIMATES" if dev else f"{n} vehicle physics values are estimates"


def blind_mounts_text(n: int) -> str:
    """Screen fix 4 (2026-12-25): the Blind mounts row, singular or plural; no "older" (it is shown for the current
    vehicle too). Still a warning row."""
    n = int(n)
    return "1 mount is blind in simulation on this vehicle" if n == 1 else f"{n} mounts are blind in simulation on this vehicle"


def blind_mounts_kind(state) -> str:
    """Screen fix 3 (2026-12-25, round 2): the Blind mounts row is red ("err") while a blind mount's sensor refuses the
    run (its blind-mount issue is then shown and counted as an error, sensor_panel.blind_box_kind), else yellow
    ("warn") as before. Display only; Developer mode keeps the runtime's level (yellow)."""
    from .sensor_panel import blind_box_kind
    try:
        return "err" if any(blind_box_kind(state, m) == "error" for m in state.vehicle.mount_exceptions) else "warn"
    except Exception:                                       # noqa: BLE001  (a test state without issues_for)
        return "warn"


# V5-V12: a refused rig file, vehicle or vehicle scene
_RIG_FILE = re.compile(r"Rig file (?P<path>\S+?) not opened: ")
_RAW_ERROR = re.compile(r"(Expecting |Unterminated |Extra data|Invalid control character|Invalid \\escape)[^.;]*"
                        r"line \d+ column \d+ \(char \d+\)")
# an OSError as str() writes it: "[Errno 13] Permission denied: '/x/old.rig.json'" (the quoted path may hold '.' and
# ';', so the match runs to its closing quote; review 2 of 073462d: it stopped at the first '.' of the path)
_OS_ERROR = re.compile(r"\[Errno (?P<no>\d+)\] [^:;']*(?:: '[^']*'(?: -> '[^']*')?)?")
_ERRNO_WORDS = {errno.ENOENT: "the file was not found", errno.EACCES: "permission to read the file was denied",
                errno.EPERM: "permission to read the file was denied"}
_STARTS_WITH = re.compile(r"; OpenRobotaxi starts with (?P<t>v[\w.\-]+)")
_EMPTY = re.compile(r"\. OpenRobotaxi started with an empty rig \([^()]*, not saved\)\.$")
_NOT_INSTALLED = re.compile(r"^Rig not opened: '(?P<n>[^']*)' was made for vehicle (?P<t>\S+), which is not installed\. "
                            r"\(.*\)$")
_NO_TAG = re.compile(r"^Rig not opened: '(?P<n>[^']*)' does not say which vehicle it was made for\. \(.*\)$")
_PINS = re.compile(r"^Rig '(?P<n>[^']*)' needs vehicle (?P<t>\S+): (?!the vehicle cannot change during a run\.$).+$")
_SCENE = re.compile(r"^The picture of vehicle (?P<t>\S+) could not be loaded: .*\. Restart OpenRobotaxi\.$", re.S)


def _file_name(path: str) -> str:
    return Path(path).name.replace(".rig.json", "")


def rig_error_text(err, dev: bool = False) -> str:
    """A refused rig file or vehicle (pins_info "rig_load_error") as the normal view says it; the full text (path,
    raw error, the pins problems) in Developer mode."""
    text = "" if err is None else str(err)
    if dev or not text:
        return text
    m = _NOT_INSTALLED.match(text)
    if m:
        return f"Rig '{m['n']}' not opened: it was made for vehicle {m['t']}, which is not installed."            # V8
    m = _NO_TAG.match(text)
    if m:
        return f"Rig '{m['n']}' not opened: the rig file does not say which vehicle it was made for."              # V9
    m = _PINS.match(text)
    if m:
        return f"Rig '{m['n']}' needs vehicle {m['t']}, but that vehicle's installed files do not match its release."  # V11
    m = _SCENE.match(text)
    if m:
        return f"The 3D scene of vehicle {m['t']} could not be loaded. Restart OpenRobotaxi."                       # V12
    out = _RIG_FILE.sub(lambda mm: f"Rig {_file_name(mm['path'])} could not be opened: ", text)                  # V5
    out = _RAW_ERROR.sub("the file is not a readable rig file", out)
    out = _OS_ERROR.sub(lambda mm: _ERRNO_WORDS.get(int(mm["no"]), "the file is not a readable rig file"), out)
    out = _STARTS_WITH.sub(lambda mm: f"; OpenRobotaxi starts with vehicle {mm['t']}", out)                    # V6
    out = _EMPTY.sub(". OpenRobotaxi started with an empty rig (not saved yet).", out)                          # V7
    return out


RIG_NOT_OPENED_HEAD = "! Rig not opened"


def watchdog_lines(wn: dict, dev: bool = False):
    """V13: (head, text) of the notice of a session the watchdog stopped."""
    if dev:
        return ("! The last OpenRobotaxi session was stopped by the watchdog",
                f"{wn.get('last_progress')} - no progress for {wn.get('stalled_s')} s ({wn.get('utc')}). "
                f"Details and the Kit log: {wn.get('saved_to')}")
    return ("! The last session was stopped because the app stopped responding",
            f"Last step: {wn.get('last_progress')}; no progress for {wn.get('stalled_s')} s ({wn.get('utc')}). "
            "The details and the log were kept.")


_MPU = re.compile(r"^metersPerUnit (?P<x>\S+)")
_UP = re.compile(r"^upAxis (?P<y>\S+)")


def stage_lines(fixes, dev: bool = False):
    """V14: (head, text) of the wrong-stage-metrics box."""
    if dev:
        return ("! The pinned garage entry has wrong stage metrics",
                "; ".join(fixes) + ". RTX lidar output will be wrong - check the campus pin.")
    parts = [_UP.sub(lambda m: f"up axis {m['y']}", _MPU.sub(lambda m: f"Scale {m['x']} m per unit", str(f)))
             for f in fixes]
    return ("! The garage scene has the wrong scale or up axis",
            "; ".join(parts) + ". Lidar output will be wrong. Check that the installed campus version is the right one.")


HELP_LINE = "A rig is the set of sensors on the vehicle. Drive uses it."                                         # V15
HELP_LINE_DEV = "Rigs live in workspace/rigs/. A rig = the sensors on the vehicle; Drive and the CLI use it."
# V17 (NOT_AVAILABLE_TIP / placeholder_tip, the tooltip of the disabled New rig and Import buttons) is removed with the
# buttons (audit item 7; review R-A11, 2026-12-26)


def help_line(dev: bool = False) -> str:
    return HELP_LINE_DEV if dev else HELP_LINE


FOLDER_WORDS = {"workspace/rigs": "Your rig", "rigs/examples": "Example rig"}                                      # V16


def rig_folder_text(where: str, dev: bool = False) -> str:
    return where if dev else FOLDER_WORDS.get(where, "Rig in another folder")
