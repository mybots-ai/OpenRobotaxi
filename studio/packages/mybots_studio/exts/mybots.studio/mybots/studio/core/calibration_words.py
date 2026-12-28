"""Calibration screen in plain words (brand pass part B, PARTB_B2_TABLE_2026-12-24.md rows CAL1-CAL43; display only).

core/calibration_core.py mirrors the room runner (its runner.py and contract.py) and its texts are tested
word for word, so they stay as they are. The screens (both UIs) pass each text through the functions below: the normal
view gets the plain wording, Developer mode (``dev``) gets the core's text unchanged. A text of a form not listed here
is shown as it is. Nothing is computed or judged here: states, kinds (tones), numbers and limits are the core's; a
number is shown with calibration_core._fmt_num (a value is never rounded onto its limit).

Check and part names (CAL35, CAL36, user decision 22: "not sure"): the plain name from frozen_limits_rev8.json's rows;
where the table is not sure of the name the old id stays next to it, e.g. "Wrong lens model is detected (C23)".
"""
from __future__ import annotations

import re
from typing import Optional

from . import calibration_core as K


def developer(state) -> bool:
    return bool(getattr(state, "developer", False))


def _mount_name(state, mount: str) -> str:
    m = (getattr(getattr(state, "vehicle", None), "selectable", None) or {}).get(mount)
    return getattr(m, "human_name", None) or mount


def _profile_name(state, name: str) -> str:
    try:
        from .sensor_words import profile_name
        return profile_name(state, name)
    except Exception:                                   # noqa: BLE001  (a name is shown as written)
        return name


# ------------------------------------------------------------------------------------------------ setup (CAL1-CAL11)
def room_line(state, dev: bool = False) -> str:
    """CAL1."""
    campus, veh = state.pins_info["campus_tag"], state.pinned_vehicle_tag
    if dev:
        return f"Room: campus {campus} calibration hall (pinned); vehicle {veh}"
    return f"Room: calibration hall of campus {campus}; vehicle {veh}"


REASON_WORDS = {
    "other": ("the room checks only one lidar, the Ouster OS1 128x1024 on the roof lidar mount. There is no room check "
              "for this lidar model."),                                                                       # CAL3
    "mount": ("the room's lidar check works only for the OS1 on the Roof lidar mount (its target areas are computed "
              "from that mount). There is no room check for this mount."),                                    # CAL4
    # last fixes 2026-12-25 (B row 20): why the garage test checks it is in docs/TRY_IT_YOURSELF.md section 8
    "c6": "the calibration room cannot check this lidar. This lidar is not part of v0.2.0.",                # CAL5
}
ROOM_RULE_WORDS = "lidar position check (the room's reference lidar)"                                          # CAL2
DISABLED_AVAILABLE = ("not recorded and not checked in the room, because it is disabled in this rig (if enabled, it "
                      "would get the lidar position check)")                                                  # CAL6
DISABLED_WORDS = "Not recorded and not checked, because it is disabled in this rig."                          # CAL6


def lidar_line(line: dict, state, dev: bool = False) -> str:
    """CAL2-CAL6: one line of calibration_core.lidar_room_lines in plain words (the mount by its name, no rule ids)."""
    if dev:
        return line["text"]
    name, mount, on = line.get("profile") or "", line.get("mount") or "", line.get("enabled", True)
    r = K.room_lidar_rule(name, mount)
    head = (f"{line['id']} ({_profile_name(state, name) if name else 'no profile'} on "
            f"{('the ' + _mount_name(state, mount) + ' mount') if mount else 'no mount'})" + ("" if on else " (disabled)"))
    if r["available"] and on:
        return f"{head}: room calibration: {ROOM_RULE_WORDS}"
    if r["available"]:
        return f"{head}: {DISABLED_AVAILABLE}"
    key = next((k for k, v in K.NO_ROOM_RULE_REASON.items() if v == r["reason"]), None)
    reason = REASON_WORDS.get(key, r["reason"])
    return f"{head}: {K.ROOM_LIDAR_UNAVAILABLE}: {reason}" + ("" if on else f" {DISABLED_WORDS}")


BASIS_CORE = ("ESTIMATE: CALIBRATION_ROOM_PLAN.md sections 9 and 13 (camera 3.1 MB per 1280x720 PNG, lidar points per "
              "scan from its profile, 80 % returns, 24 B per point with rings and columns, else 16 B, 61 s recorded; no "
              "ultrasonic heads in v0.2.0); minutes NOT CONFIRMED")      # review fix C3 (2026-12-25): not "as Drive"
# last fixes 2026-12-25 (B row 3, CAL7): shorter plain words, still an estimate; the full basis (and that the time is
# not confirmed) in Developer mode and in docs/TRY_IT_YOURSELF.md section 8
BASIS_WORDS = ("Based on earlier runs: camera about 3.1 MB per picture, lidar from the points per scan of its "
               "profile, 61 s recorded.")                                 # CAL7; review fix C3: not "as in Drive"


def basis_text(basis: str, dev: bool = False) -> str:
    return BASIS_WORDS if (basis == BASIS_CORE and not dev) else basis


def expected_line(e: dict) -> str:
    """B row 3 (CAL7): the size and time estimate of a calibration run on the normal screen, the numbers as computed
    (the plan's "expected"); Developer mode keeps the old line ("Expected: ... (ESTIMATE)", drawn by the screens)."""
    return f"Estimate: about {e['total_gb']:.1f} GB written and about {e['minutes']} min."


def turntable_line(dev: bool = False) -> Optional[str]:
    """CAL8. Last fixes 2026-12-25 (B row 2): a fixed room setting the user cannot change; Developer mode only (the
    fact is in docs/TRY_IT_YOURSELF.md section 8). None = not shown."""
    if not dev:
        return None
    return f"Turntable: {K.SET_DPS:g} deg/s, deck damping {K.DECK_DAMPING:g} ({K.DECK_DAMPING_SOURCE})"


RUNNER_MISSING = (f"the calibration runner is not in this installation ({K.RUNNER_REL}; it is not in "
                  f"data/delivery_include.txt)")
RUNNER_MISSING_WORDS = "calibration is not available in this installation: the calibration program is not included."
_DISK = re.compile(r"^not enough disk: (?P<free>\S+) GB free - (?P<exp>\S+) GB expected is below the (?P<floor>\S+) GB floor$")


def refusal(msg, dev: bool = False) -> str:
    """CAL9, CAL10 (a refusal of the Start button; the text after "Refused: "). CAL11 (the judged-run refusal) keeps the
    user's own text (decision 3). Other refusals: as run_words.refusal_text gives them."""
    from .run_words import refusal_text
    text = refusal_text(msg, dev)
    if dev:
        return text
    if text == RUNNER_MISSING:
        return RUNNER_MISSING_WORDS
    m = _DISK.match(text)
    if m:
        return (f"not enough free disk space: {m['free']} GB free; this run writes about {m['exp']} GB, and at least "
                f"{m['floor']} GB must stay free.")
    return text


# ------------------------------------------------------------------------------------------------ progress (CAL12-CAL25)
PHASE_WORDS = dict(preflight="checking the setup", load="loading the room", settle="waiting for the car to settle",
                   turn="turning", brake="braking", finalise="finishing the recording", estimate="computing the results",
                   done="done")                                                                              # CAL15
FINAL_WORDS = dict(finished="finished", stopped="stopped by you",
                   timeout=f"time limit reached ({K.MAX_WALL_S / 60:g} min): ended", error="ended with an error")  # CAL19
_RUNNING = re.compile(r"^(?P<phase>[a-z]+)(?P<deck> - deck -?[\d.]+ deg)?$")
_STOPPING = re.compile(r"^(?P<head>stopping \(\d+ s since Stop\))(?P<seen> - stop seen by the runner)?$")


def status_text(r: Optional[dict], dev: bool = False) -> str:
    """The text after "Status: " (CAL12-CAL19)."""
    r = r or {}
    raw = str(r.get("status_line", r.get("state")))
    if dev:
        return raw
    s = r.get("state")
    if s == "refused":
        return "not started"                                                                                  # CAL13
    if s == "releasing":
        return "preparing the run (freeing the GPU)"                                                          # CAL12
    if s == "exited" and raw.startswith("the runner could not start:"):
        from .run_words import start_cause                                                                    # bug 18
        cause = start_cause(raw[len("the runner could not start:"):], "Isaac Sim's python")
        return f"the calibration could not start: {cause}." if cause else \
            "the calibration could not start because of an internal error."                                  # CAL14
    if s == "exited" and raw.startswith("runner stopped making progress and was ended by its watchdog"):
        return ("the calibration program stopped making progress and was ended automatically; it wrote no "
                "result.")                                                                                # Q18
    if s == "exited" and raw.startswith("runner exited without result.json"):
        return _no_result_text(raw)                                                                           # CAL18
    if s == "terminated" and raw == "runner did not stop; terminated":
        return (f"the calibration program did not stop within {K.STOP_FALLBACK_S:g} s of Stop; OpenRobotaxi "
                f"ended it.")                                                                                 # CAL17
    if s == "running":
        m = _RUNNING.match(raw)
        if m and (m["phase"] in PHASE_WORDS or m["phase"] == "running"):
            return PHASE_WORDS.get(m["phase"], "running") + (m["deck"] or "")
    if s == "stopping":
        m = _STOPPING.match(raw)
        if m:
            return m["head"] + (" - the calibration program has seen the stop" if m["seen"] else "")       # CAL16
    if s in FINAL_WORDS and raw == s:
        return FINAL_WORDS[s]
    return raw


# CAL18 (review 2 of 073462d): the meaning of the runner's exit code (calibration_core.EXIT_CODES) in plain words;
# where the reason is only in the run's log, the normal view says so (the run folder is in Developer mode, CAL24)
EXIT_WORDS = {0: "it exited normally",
              1: "an error in the calibration program",
              2: "it reported a status other than finished or stopped",
              3: "time limit reached",
              4: "not enough free disk space"}
_EXIT_SELF_EXPLAINED = (3, 4)
LOG_POINTER = "Details are in the run's log file (Developer mode shows where)."
_EXIT_CODE = re.compile(r"\(exit code (?P<c>-?\d+)\b")


def _no_result_text(raw: str) -> str:
    m = _EXIT_CODE.search(raw)
    code = int(m["c"]) if m else None
    if code is None:
        return f"the calibration program ended without a result. {LOG_POINTER}"
    why = EXIT_WORDS.get(code, f"exit code {code}")
    text = f"the calibration program ended without a result ({why})."
    return text if code in _EXIT_SELF_EXPLAINED else f"{text} {LOG_POINTER}"


_NO_PROGRESS = re.compile(r"^runner not responding \(progress\.json unchanged for (?P<s>\d+) s\)$")
_SCHEMA = re.compile(r"^unknown (?P<what>progress|result) schema .*: shown as read$")


def note_text(note, dev: bool = False) -> str:
    """A note of the run (CAL20, CAL21) or a refusal note (a refused start: CAL9, CAL10)."""
    text = "" if note is None else str(note)
    if dev:
        return text
    m = _NO_PROGRESS.match(text)
    if m:
        return f"The calibration program has not reported progress for {m['s']} s."
    m = _SCHEMA.match(text)
    if m:
        return ("Progress information is in an unexpected format; shown as read." if m["what"] == "progress" else
                "The result is in an unexpected format; shown as read.")
    return refusal(text, dev)


# Q10 (owner, message 3: "Yes, use the existing warning colour. A real failure stays red."): the abnormal statuses
# that are not failures: a run that did not stop within K.STOP_FALLBACK_S of Stop and was ended (CAL17), a runner that
# has not reported progress (CAL20) and a progress or result in an unexpected format (CAL21). Developer mode: the same.
def status_is_warning(r: Optional[dict]) -> bool:
    """Q10: the status of a run that did not stop within the time after Stop (CAL17) is a warning."""
    r = r or {}
    return r.get("state") == "terminated" and str(r.get("status_line", r.get("state"))) == "runner did not stop; terminated"


def note_is_warning(note) -> bool:
    """Q10: the notes "no progress" (CAL20) and "unexpected format" (CAL21) are warnings."""
    text = "" if note is None else str(note)
    return bool(_NO_PROGRESS.match(text) or _SCHEMA.match(text))


def wall_line(wall_s, dev: bool = False) -> str:
    """CAL22."""
    return f"{'Wall time' if dev else 'Elapsed time'}: {wall_s:.0f} s"


def stop_text(text: str, dev: bool = False) -> str:
    """CAL23."""
    return "Stop (available once the calibration has started)" if (text == "Stop (once the runner has started)" and
                                                                  not dev) else text


MESSAGE_WORDS = {"stopped before load": "Stopped before the room was loaded",
                 "stopped during load": "Stopped while the room was loading",
                 "stopped during settle": "Stopped while the car was settling",
                 "stopped by the user": "Stopped by you"}                                                     # CAL25


def message_text(msg, dev: bool = False) -> str:
    """CAL25: a progress message of the runner; unknown texts as they are."""
    text = "" if msg is None else str(msg)
    if dev:
        return text
    if text.startswith("preflight: "):
        return f"The setup check failed: {text[len('preflight: '):]}"
    return MESSAGE_WORDS.get(text, text)


# ------------------------------------------------------------------------------------------------ result (CAL26-CAL43)
REASON_TEXT = {"did not settle": "the car did not settle on the turntable",                                   # CAL28
               "wrong model fails C21 or C22": "the wrong lens model must fail the picture-error or position check",
               "C4: reflectance not judged in v0.2.0": "Reflectance is not judged in v0.2.0"}                 # CAL39, CAL41
# last fixes 2026-12-25 (B row 12, CAL39): reasons that only explain how a check is designed (here: why the wrong-lens
# check passed) are shown in Developer mode only; docs/TRY_IT_YOURSELF.md section 8 explains them. A reason that
# explains a failure or a step that was not computed (e.g. "wrong model passes C21 and C22") stays.
DESIGN_REASONS = {"wrong model fails C21 or C22": None}      # the raw reason (Developer mode); none on the normal screen


def reason_text(reason, dev: bool = False) -> str:
    text = "" if reason is None else str(reason)
    if dev:
        return text
    if text in DESIGN_REASONS:
        return ""
    if text.startswith("preflight: "):
        return f"the setup check failed: {text[len('preflight: '):]}"
    return REASON_TEXT.get(text, text)


_TIMEOUT = re.compile(r"^Timeout: hard wall-time limit (?P<s>\d+) s$")
_CRASH = re.compile(r"^(?P<st>.+) - NVIDIA crash, not judged$")


def title_text(title: str, dev: bool = False) -> str:
    """CAL26, CAL27, CAL29: the title of a result."""
    if dev:
        return title
    if title == "no result.json":
        return "No result: the calibration ended without writing its result"
    m = _TIMEOUT.match(title)
    if m:
        return f"Time limit reached ({int(m['s']) / 60:g} min): the run was ended"
    m = _CRASH.match(title)
    if m:
        return f"{m['st']} - the simulator crashed (NVIDIA crash); not judged"
    if title.startswith("Error: "):
        return f"Ended with an error: {reason_text(title[len('Error: '):])}"
    return title


_REHEARSAL = re.compile(r"^Rehearsal \((?P<purpose>.*)\): (?P<note>.*)$")


def result_line(text: str, kind: str, dev: bool = False) -> Optional[str]:
    """CAL21, CAL29-CAL34: a line under the result title, or None when the line is Developer mode only (the Kit log
    lines of a crash, the rules file path and hash)."""
    from .plain_words import plain
    text = plain(text)
    if dev:
        return text
    if text.startswith("Kit log ") or text.startswith("Rules file: ") or text.startswith("Rules: "):
        return None                                                     # CAL29, CAL34; CAL33 (last fixes 2026-12-25, row 8)
    if text == "NVIDIA crash in this session: not judged":
        return "The simulator crashed in this session, so the run is not judged."
    if text == K.ANGLE_BASIS_RESULT:
        return ("Angle = the whole deck turn from the first to the last sample, braking included; not the angle at which "
                "the stop was seen.")                                                                          # CAL30
    if text == K.ANGLE_BASIS_PROGRESS:
        return "Angle = the last deck angle reported during the run (the result has no measured turn angle)."  # CAL31
    m = _REHEARSAL.match(text)
    if m and kind == "rehearsal":
        note = m["note"]
        return ("Rehearsal: not judged (no PASS or FAIL)" if note in ("rehearsal, not judged", "not judged") else
                f"Rehearsal: {note}")                                                                         # CAL32
    if text.startswith("Reason: "):
        return f"Reason: {reason_text(text[len('Reason: '):])}"
    m = _SCHEMA.match(text)
    if m:
        return note_text(text)
    return text


# CAL35 (decision 22, "not sure": the id stays next to the name)
CHECK_WORDS = {"CAL-T1": "Turntable settles before the turn", "CAL-T2": "Full turn of the turntable",
               "CAL-T3": "Turntable speed", "CAL-F1": "Frames during the turn", "CAL-C": "Camera position",
               "CAL-L": "Lidar position"}
# CAL36, CAL41 (C23, C24 and the P3 label: "not sure"; the id stays next to the name)
PART_WORDS = {"C21": "Picture error (median)", "C22": "Position and angle error", "C23": "Wrong lens model is detected (C23)",
              "P4": "Targets seen", "C24": "Distance to the room's surfaces (C24)", "C25": "Position error per axis",
              "C26": "Angle error per axis", "P2": "Target material check", "P3": "Reflectance (lidar intensity) (P3)"}


def check_text(check: str, dev: bool = False) -> str:
    """CAL35: "CAL-F1:front_cam" -> "Frames during the turn: front_cam (CAL-F1)"; an unknown check as it is."""
    if dev:
        return check
    cid, _, sensor = str(check).partition(":")
    words = CHECK_WORDS.get(cid)
    if words is None:
        return check
    return f"{words}{': ' + sensor if sensor else ''} ({cid})"


def part_text(part: str, dev: bool = False) -> str:
    return part if dev else PART_WORDS.get(part, part)


STATE_WORDS = {"rehearsal, not judged": "rehearsal (not judged)", "NOT JUDGED": "not judged", "REPORTED": "reported only",
               "NOT USED": "not used", "NOT USED at design pose": "not used (sensor at its design position)",
               "NVIDIA crash, not judged": "simulator crashed: not judged"}                                  # CAL40


def state_text(state, dev: bool = False) -> str:
    """CAL40; the tone stays the core's (calibration_core.state_kind of the raw state)."""
    text = str(state)
    return text if dev else STATE_WORDS.get(text, text)


# CAL37: the measured values a check writes, in words with their units (known keys first)
MEASURED_WORDS = {
    "median_px": "median {} px", "max_rot_deg": "largest angle error {} deg", "max_trans_m": "largest position error {} m",
    "frames": "{} frames", "largest_gap_deg": "largest gap {} deg", "turn_angle_deg": "turn angle {} deg",
    "targets_seen": "{} targets seen", "minimum": "at least {} needed", "value_m": "{} m", "value_deg": "{} deg",
    "mean_dps": "mean speed {} deg/s", "mean_err_pct": "mean speed error {} %", "worst_err_pct": "worst window error {} %",
    "windows": "{} windows", "settled_from_s": "settled from {} s", "t_enable_s": "turntable started at {} s",
    "brake_s": "braking {} s", "chassis_drift_deg": "car drift {} deg", "samples": "{} samples",
    "set_dps": "set speed {} deg/s", "ramp_s": "speed-up {} s", "count_min": "at least {} frames needed",
    "duplicates": "{} duplicate frames", "gap_limit_deg": "largest gap allowed {} deg", "rate_hz": "rate {} Hz",
    "share_limit": "share limit {}", "returns_without_object": "{} returns without an object",
    "turn_s": "turn {} s", "min_scans": "at least {} scans", "planes_expected": "{} planes expected",
}
_BOOL_WORDS = {"fit_possible": ("fit possible", "fit not possible"), "incomplete": ("incomplete", "complete"),
               "would_exclude": ("would be excluded", "not excluded")}


def _scalar(x) -> bool:
    return isinstance(x, (int, float, str, bool)) or x is None


# review 2 of 073462d (CAL37): a value of a known key that is None ("not measured": CAL-T3 fails when CAL-T2's ramp_s
# is None, runner.py _judge_turntable) and the numbers of a nested group are shown on the normal screen, as the core's
# fmt_measured_row shows them; only text values, lists and deeper values stay in Developer mode
MEASURED_WORDS.update({"max_dps": "highest speed {} deg/s", "min_dps": "lowest speed {} deg/s",
                       "distinct_values": "{} distinct values", "samples_not_written": "{} samples not written",
                       "limit_share": "share limit {}", "share_run": "share of the run {}",
                       "run_scans": "{} scans in the run", "turn_scans": "{} scans in the turn"})
_BOOL_WORDS["over_limit"] = ("over the limit", "within the limit")
_NOT_MEASURED_NAMES = {"minimum": "minimum needed", "count_min": "minimum frame count",
                       "min_scans": "minimum scan count", "value_m": "value", "value_deg": "value",
                       "settled_from_s": "settle time", "t_enable_s": "turntable start time",
                       "brake_s": "braking time", "turn_s": "turn time", "ramp_s": "speed-up time",
                       "fit_possible": "fit possibility", "incomplete": "completeness",
                       "would_exclude": "exclusion"}
GROUP_WORDS = {"speed": "measured speed", "physx_deck_speed": "deck speed from the physics engine",
               "collapsed_scans": "collapsed scans", "min_points": "minimum points per target"}


def _not_measured(k: str) -> str:
    name = _NOT_MEASURED_NAMES.get(k)
    if name is None:
        name = re.sub(r"\s+", " ", re.sub(r"\{\}(?:\s*(?:deg/s|deg|px|m|s|%|Hz)\b)?", "", MEASURED_WORDS[k])).strip()
    return f"{name} not measured"


def _measured_parts(d: dict, nested: bool = False, limits=()):
    """(parts, folded): the parts of one measured dict; the numbers of a nested dict one level deep, inside its group
    name (an unknown group by its key). `limits`: the row's limit numbers (bug 16: never shown rounded onto one)."""
    shown, other, more = [], [], 0
    for k, x in d.items():
        num = isinstance(x, (int, float)) and not isinstance(x, bool)
        if k in MEASURED_WORDS and num:
            shown.append(MEASURED_WORDS[k].format(K._fmt_num(x, limits)))
        elif k in _BOOL_WORDS and isinstance(x, bool):
            shown.append(_BOOL_WORDS[k][0 if x else 1])
        elif x is None and (k in MEASURED_WORDS or k in _BOOL_WORDS):
            shown.append(_not_measured(k))
        elif num:
            other.append(f"{k}={K._fmt_num(x, limits)}")
        elif isinstance(x, dict) and not nested:
            inner, n = _measured_parts(x, nested=True, limits=limits)
            more += n
            if inner:
                shown.append(f"{GROUP_WORDS.get(k, k)} ({', '.join(inner)})")
        else:
            more += 1
    return shown + other, more


def measured_text(row: dict, dev: bool = False) -> str:
    """CAL37: the Measured value of a result row. Developer mode: the core's text. Normal view: the known values in
    words, numbers exactly as the core formats them; a known value that is None as "<value> not measured"; the numbers
    of a nested group (e.g. speed) in words inside the group's name, an unknown one as key=value; text values (e.g.
    basis, deck_yaw_source), None of an unknown key (e.g. note), lists and deeper values are in Developer mode ("+N
    more values in Developer mode")."""
    raw = row.get("measured_raw", None)
    if dev or not isinstance(raw, dict):
        return row.get("measured", "")
    parts, more = _measured_parts(raw, limits=row.get("limit_values") or ())
    txt = ", ".join(parts)
    return txt + (f" (+{more} more value{'s' if more != 1 else ''} in Developer mode)" if more else "")


_ROW_ID = re.compile(r"^(?:C\d+|CAL-[A-Z]\d*): ")
LIMIT_WORDS = {"limit_px": "at most {} px", "limit_deg": "at most {} deg", "limit_m": "at most {} m"}


def limit_line(row: dict, dev: bool = False) -> str:
    """CAL38: the limit without row ids, "(from the run)" or raw keys; the source of a limit in Developer mode."""
    text = row.get("limit", "")
    if dev:
        return text
    raw = row.get("limit_raw")
    if isinstance(raw, dict) and raw:
        parts, more = [], 0
        for k, x in raw.items():
            if k in LIMIT_WORDS and isinstance(x, (int, float)) and not isinstance(x, bool):
                parts.append(LIMIT_WORDS[k].format(K._fmt_num(x)))
            elif isinstance(x, (int, float)) and not isinstance(x, bool):
                parts.append(f"{k}={K._fmt_num(x)}")
            else:
                more += 1
        return ", ".join(parts) + (f" (+{more} more value{'s' if more != 1 else ''} in Developer mode)" if more else "")
    out = []
    for part in text.split("; ") if text else []:
        p = _ROW_ID.sub("", part)
        if p not in out:
            out.append(p)
    return "; ".join(out)


# CAL42, CAL43: the material check (P2) table
P2_HEADING = "Lidar returns per target (material check)"
P2_LABELS = {"Dominant matId": "Most common material ID"}
_LAMBERT = re.compile(r"^CalLambert_(?P<p>\d+)pct$")
OK_WORDS = {"True": "yes", "False": "no"}                                    # None stays "None" until P10 (decision 18)


def p2_heading(dev: bool = False) -> str:
    from .plain_words import plain
    return plain("CAL-P2 per target (lidar matId screening)") if dev else P2_HEADING


def p2_column(name: str, dev: bool = False) -> str:
    return name if dev else P2_LABELS.get(name, name)


def p2_lidar(check: str, dev: bool = False) -> str:
    if dev:
        return check
    cid, _, sensor = str(check).partition(":")
    return sensor if cid == "CAL-L" and sensor else check


def p2_target(name, dev: bool = False) -> str:
    text = str(name)
    if dev:
        return text
    m = _LAMBERT.match(text)
    return f"Lambert panel {m['p']} %" if m else text


def p2_ok(text: str, dev: bool = False) -> str:
    return text if dev else OK_WORDS.get(text, text)


def p2_state_line(check: str, state: str, dev: bool = False) -> str:
    if dev:
        return f"P2 state ({check}): {state}"
    return f"Material check ({p2_lidar(check)}): {state_text(state)}"


def run_folder_line(run_dir, files: str = "", dev: bool = False) -> Optional[str]:
    """CAL24 (decision 9): the run folder line is in Developer mode only."""
    if not dev:
        return None
    return f"Run folder: {run_dir}" + (f" ({files})" if files else "")
