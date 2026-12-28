"""Rig screen in plain words (brand pass part B, PARTB_B2_TABLE_2026-12-24.md rows R1-R10, R28-R30; display only).

The validation messages R11-R27 are worded by message code in core/sensor_words.py (plain_words.issue_text). The
texts below are drawn by both UIs; Developer mode (``dev``) gets the texts as they were. Save refusals stay errors,
blind-mount and rate blockers stay in the red simulation box.
"""
from __future__ import annotations

import errno
import re
from typing import Optional


def developer(state) -> bool:
    return bool(getattr(state, "developer", False))


def cli_line(rel: str, route: str, dev: bool = False) -> Optional[str]:
    """R1: Developer mode only."""
    if not dev:
        return None
    return f"CLI:  python3 -m mybots_runtime.cli_run --rig {rel} --route {route} --run-dir workspace/runs/<name>"


def save_as_label(dev: bool = False) -> str:
    """R4 (decision 9: the folder in Developer mode)."""
    return "Save as  workspace/rigs/" if dev else "Save as"


def _rig_name(file_name: str) -> str:
    return str(file_name).replace(".rig.json", "")


def rig_display_name(state) -> str:
    """Screen fix 1 (2026-12-25): the one rig name of the live screens, the same as the top bar, the status bar and the
    Rigs list: the file name without .rig.json (core/ui_shell.py rig_status); the name field inside the file only when
    the rig has no file yet. Display only: the saved rig file is never changed."""
    from pathlib import Path
    path = getattr(state, "rig_path", None)
    return _rig_name(Path(path).name) if path else str(state.rig.name)


def inner_name_note(state) -> Optional[str]:
    """Screen fix 1: shown once on the Rig screen when the name field inside the rig file differs from the file name."""
    inner = str(getattr(state.rig, "name", "") or "")
    if not getattr(state, "rig_path", None) or not inner or inner == rig_display_name(state):
        return None
    return f"(name inside the file: {inner})"


# Q8 (owner 2026-12-26): a field of the rig file that this version does not use (core/state.fields_not_used)
FIELD_NOT_USED = "field_not_used"


def field_not_used_text(name: str, where: str = "rig", example: bool = False) -> str:
    """Q8, the owner's rule (2026-12-26): "The warning names the field and says that this version does not use it and
    that the next Save removes it. It stays in the Problems list until the rig is saved or closed, and does not block
    driving." `where`: as the rig validation writes it ("rig" or "sensors[<i>]:<id>"). `example`: an example rig is
    never written; its Save is a Save as (owner, message 8), whose new file leaves the field out (review R-A10)."""
    m = re.match(r"sensors\[\d+\]:(?P<id>.*)$", where or "")
    of = f" of sensor {m.group('id')}" if m else ""
    then = "Save as leaves it out of the new file" if example else "the next Save removes it"
    return f"Field '{name}'{of} in the rig file: this version does not use it, and {then}."


# Last fixes 2026-12-25 (C, app dialogs): ask before unsaved rig changes are dropped, and before Save as replaces a file
# (fix round 2026-12-26, the owner's D3 / bug 5: "Don't save", was "Discard")
UNSAVED_BUTTONS = ("Save", "Don't save", "Cancel")
REPLACE_BUTTONS = ("Replace", "Cancel")
# Review R-A6 (2026-12-26): the questions' Save is dimmed while the rig has errors; this line under the buttons says why
# (as Drive's "Cannot start: the rig has errors. Fix them on the Rig screen.", core/run_words.drive_can_line)
SAVE_BLOCKED_TEXT = "Cannot save: the rig has errors. Fix them on the Rig screen."


EXAMPLE_MARK = " (example)"


def rig_list_names(paths, repo) -> dict:
    """D12 (fix round 2026-12-25), the owner: "For rigs with the same name, never hide a rig the user saved; the list
    must show clearly which one is the example and which is the user's own." The Rigs list's first line of each file
    (resolved path -> text): the file name without .rig.json; an example rig (rigs/examples) that has a rig of the
    same name in the user's folder (workspace/rigs) says " (example)" after it. Every file stays listed; the second
    line says "Your rig" / "Example rig" as before."""
    from pathlib import Path
    repo = Path(repo)
    mine = {Path(p).name for p in paths if Path(p).parent == repo / "workspace" / "rigs"}
    return {Path(p).resolve(): _rig_name(Path(p).name)
            + (EXAMPLE_MARK if Path(p).parent == repo / "rigs" / "examples" and Path(p).name in mine else "")
            for p in paths}


def unsaved_open_lines(current: str, target: str, dev: bool = False, target_path=None, again=None) -> list:
    """C1: the question when another rig (or the same file again) would replace the open rig with unsaved changes;
    (text, "head" | "text" | "dim") lines for the warn box. `again`: the asked file is the open file (D12: told by
    the file, not by the name, which an example and a rig of the user's can share); None: by the names."""
    again = target == current if again is None else again
    save, discard, cancel = UNSAVED_BUTTONS
    lines = [(f"Rig {current} has unsaved changes.", "head"),
             ((f"Opening rig {current} again loads the saved file." if again else f"Open rig {target}?")
              + f" {save}: save the changes, then open it. {discard}: open it without saving. {cancel}: keep working "
              f"on rig {current}.", "text")]
    if dev and target_path is not None:
        lines.append((str(target_path), "dim"))
    return lines


def unsaved_close_lines(current: str, dev: bool = False, path=None) -> list:
    """D3 (fix round 2026-12-25): the question when the app closes with unsaved rig changes (the buttons'
    UNSAVED_BUTTONS)."""
    save, discard, cancel = UNSAVED_BUTTONS
    lines = [(f"Rig {current} has unsaved changes.", "head"),
             (f"OpenRobotaxi is closing. {save}: save the changes, then close. {discard}: close without saving. "
              f"{cancel}: keep working on rig {current}.", "text")]
    if dev and path is not None:
        lines.append((str(path), "dim"))
    return lines


def replace_lines(name: str, dev: bool = False, path=None) -> list:
    """C2: the question when Save as would write over an existing rig file."""
    lines = [(f"A rig named {name} already exists.", "head"),
             ("Replace: write this rig over it (the old file is lost). Cancel: choose another name.", "text")]
    if dev and path is not None:
        lines.append((str(path), "dim"))
    return lines


# Fix round 2026-12-25 (D4): a Drive or Calibration start asks before the rig file is written
START_BUTTONS = ("Save and start", "Cancel")


def save_first_lines(current: str, what: str, dev: bool = False, path=None, example: bool = False) -> list:
    """D4: the question when a run needs the unsaved rig saved first (`what`: "drive" or "calibration run").
    `example`: an example rig is never written; "Save and start" saves it with Save as first (owner, message 8)."""
    go, cancel = START_BUTTONS
    save = "save the changes under a new name (Save as)" if example else "save the changes to it"
    lines = [(f"Rig {current} has unsaved changes.", "head"),
             (f"The {what} uses the saved rig file. {go}: {save}, then start. {cancel}: nothing is "
              f"saved or started.", "text")]
    if dev and path is not None:
        lines.append((str(path), "dim"))
    return lines


def saved_text(file_name: str, as_new: bool = False, dev: bool = False) -> str:
    """R6."""
    if dev:
        return f"Saved as {file_name}" if as_new else f"Saved {file_name}"
    return f"Saved as rig {_rig_name(file_name)}" if as_new else f"Saved rig {_rig_name(file_name)}"


def not_saved_text(e, dev: bool = False) -> str:
    """R5: still an error; the exception text in Developer mode."""
    if dev:
        return f"Not saved: {e}"
    if str(e).startswith("rig has errors:"):
        return "Not saved: the rig has errors (see Validation above)."
    if isinstance(e, OSError):
        why = _os_reason(e)
        return f"Not saved: the file could not be written - {why}." if why else "Not saved: the file could not be written."
    return f"Not saved: {e}"


# review 2 of 073462d (R5): the reason of a failed save, in plain words for the common errno values; any other the
# OS's own text (strerror, or the exception text when there is no errno) as written
_SAVE_ERRNO_WORDS = {errno.EACCES: "permission denied", errno.EPERM: "permission denied",
                     errno.ENOSPC: "no space left on the disk", getattr(errno, "EDQUOT", -1): "the disk quota is used up",
                     errno.EROFS: "the disk is read-only", errno.ENOENT: "the folder does not exist",
                     errno.ENOTDIR: "the folder does not exist"}


def _os_reason(e: OSError) -> str:
    if e.errno in _SAVE_ERRNO_WORDS:
        return _SAVE_ERRNO_WORDS[e.errno]
    return str(e.strerror if e.errno is not None and e.strerror else e).strip()


def header_line(rel: str, dirty: bool, tag, n: int, dev: bool = False) -> str:
    """R7: the rig file path in Developer mode."""
    if dev:
        return f"{rel}   -   {'UNSAVED changes' if dirty else 'saved'}   -   vehicle {tag}   -   {n} sensors"
    return f"{'UNSAVED changes' if dirty else 'saved'}   -   vehicle {tag}   -   {n} sensors"


def camera_params(hf, w, h, rate) -> str:
    """R8: the camera parameters with the degree unit."""
    return f"HFOV {hf:.0f} deg, {w}x{h}, {rate:g} Hz"


def profile_text(label: str, vendor: Optional[str]) -> str:
    """R10: no "generic" for a profile without a vendor (the generic camera is a removed product)."""
    return f"{label} ({vendor})" if vendor else label


_BLIND = re.compile(r"^(?P<id>[^:]+): mount '(?P<m>[^']+)' is blind in simulation on this vehicle: vehicle mount check "
                    r"(?P<st>[^:]*): (?P<reason>.*) Running a simulation with this rig is refused\.$", re.S)
_LIDAR_RATE = re.compile(r"^(?P<id>[^:]+): a lidar's scan rate is fixed by its profile \((?P<n>[^)]+) Hz\); remove rate_hz "
                         r"\((?P<v>[^)]+) Hz\) from the rig$")
_RATE = re.compile(r"^(?P<id>[^:]+): rate (?P<r>\S+) Hz is outside 0 < rate <= (?P<p>\S+) Hz \(the physics rate\)$")


def _sensor_profile(state, sensor_id) -> Optional[str]:
    """The profile name of the rig's sensor `sensor_id` as the rig file names it, or None (no state, no such sensor)."""
    for s in (getattr(getattr(state, "rig", None), "sensors", None) or []):
        if getattr(s, "id", None) == sensor_id:
            name = (getattr(s, "profile", None) or {}).get("name")
            if not name:
                return None
            from .sensor_words import profile_name          # the same name as the Sensors screen's message
            return profile_name(state, str(name))
    return None


_RECORDED_RIG_REFUSALS: dict = {}


def recorded_rig_refusal(path) -> Optional[str]:
    """Bug 23: why the rig copy of a recording (its rig.json) cannot be opened in this version: the rig loader's own
    reason (Rig.load refuses by name: the sensor types, the supported sensors, the keys and values of the rig format,
    ...), or None (it opens, or there is no rig copy: Re-run says that itself). Never Python's words or a path: a
    damaged or unreadable copy and an error of OpenRobotaxi itself have their own plain reason. Read once per version
    of the file (path, size, time)."""
    import json
    from pathlib import Path
    p = Path(path)
    try:
        st = p.stat()
    except OSError:
        return None
    key = (str(p), st.st_size, st.st_mtime_ns)
    if key not in _RECORDED_RIG_REFUSALS:
        from mybots_runtime.rig.model import Rig, RigRefused
        from mybots_runtime.supported import UnsupportedProfile
        try:
            Rig.load(p)
            why = None
        except (RigRefused, UnsupportedProfile) as e:       # the refusal's own reason, by name
            why = str(e)
        except (json.JSONDecodeError, UnicodeDecodeError):  # a damaged file; bug 83: one that is not valid UTF-8 text
            why = "its rig copy is not a readable rig file."
        except OSError:                                     # e.g. no permission to read it
            why = "its rig copy could not be read."
        except (ValueError, TypeError, AttributeError, KeyError, RecursionError):   # the rest of startup.UNREADABLE
            why = "OpenRobotaxi could not check its rig copy because of an internal error."
        if len(_RECORDED_RIG_REFUSALS) >= 64:
            _RECORDED_RIG_REFUSALS.clear()
        _RECORDED_RIG_REFUSALS[key] = why
    return _RECORDED_RIG_REFUSALS[key]


def rerun_not_available_note(why: str) -> str:
    """Bug 23: the note above "Re-run with same inputs" for a recording whose rig copy cannot be opened for a reason the
    notes of core/recordings_core.old_rig_notes do not give (their words for a sensor type not in this version)."""
    w = str(why).strip()
    return (f"Recorded with a rig that cannot be opened in this version: {w}{'' if w.endswith('.') else '.'} "
            f"Re-run is not available for this recording.")


def _offers_rate(state, sensor_id, hz) -> bool:
    """Bug 17: whether an offered profile of the lidar of the rig's sensor `sensor_id` runs at `hz` (the message's text,
    e.g. "20"); False when not known (no state, no such sensor, not a number): sensor_words.offers_rate."""
    from .sensor_words import offers_rate
    for s in (getattr(getattr(state, "rig", None), "sensors", None) or []):
        if getattr(s, "id", None) == sensor_id:
            try:
                return offers_rate(state, s, float(hz))
            except (TypeError, ValueError):
                return False
    return False


def _sentence(text) -> str:
    """Bug 71: a reason of the vehicle's data as a sentence after a period: its first word capitalized when it is a
    plain lowercase word ("the body ..." -> "The body ..."; never an id such as f03_cam_slot), and a period at its end
    when it has no end mark. Every other character as written."""
    t = str(text).strip()
    if re.match(r"[a-z]+\b", t):
        t = t[0].upper() + t[1:]
    return t if not t or t[-1] in ".!?" else t + "."


def blocker_text(b, state=None, dev: bool = False) -> str:
    """R16, R28, R29: a simulation blocker of the runtime (validate.simulation_blockers) in the simulation box."""
    text = str(b)
    if dev:
        return text
    m = _BLIND.match(text)
    if m:
        mt = (getattr(getattr(state, "vehicle", None), "selectable", None) or {}).get(m["m"])
        name = getattr(mt, "human_name", None) or m["m"]
        return (f"{m['id']}: The {name} mount is blind in simulation on this vehicle. {_sentence(m['reason'])} Running "
                f"a simulation with this rig is refused.")
    m = _LIDAR_RATE.match(text)
    if m:                                    # screen fix 3: both values from the message; the profile's name from the rig
        prof = _sensor_profile(state, m["id"])
        by = f"the profile {prof}" if prof else "its profile"
        choose = f", or choose a {m['v']} Hz profile" if _offers_rate(state, m["id"], m["v"]) else ""   # bug 17
        return (f"{m['id']}: The scan rate is fixed by {by} ({m['n']} Hz); the rig sets {m['v']} Hz. Remove the rate "
                f"from the rig{choose}.")
    m = _RATE.match(text)
    if m:
        return f"{m['id']}: rate {m['r']} Hz must be above 0 Hz and at most {m['p']} Hz (the physics rate)."
    return text
