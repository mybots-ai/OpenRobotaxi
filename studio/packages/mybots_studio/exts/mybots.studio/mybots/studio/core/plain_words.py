"""Plain words on screen for internal project names (C4, user 2026-12-23: "Replace internal words on screen ('gate G2
verified', 'C8, all 12 items', 'job C4b', 'CAL-L', 'rules DRAFT') with plain words. Change only on-screen text, not
rule files or saved data.").

The texts these come from stay as they are: core/calibration_core.py mirrors the calibration runner's contract module word
for word (tests/unit/test_calibration_core.py::test_studio_reason_table_is_the_runners), and result.json files carry
the rules revision as recorded. Only what a label draws goes through ``plain``. Pure python."""
from __future__ import annotations

import re

# (pattern, replacement), applied in order; each matches the exact internal wording of a Studio or runner text
_RULES = (
    (re.compile(r"CAL-L pose check \(C24-C26\): the room's reference lidar \(job C4b\)"),
     "lidar position check: the room's reference lidar"),
    (re.compile(r" \(rules CAL-L: one reference lidar, "), " (one reference lidar, "),
    (re.compile(r"the room's lidar rule \(CAL-L, job C4b\)"), "the room's lidar check"),
    (re.compile(r" \(gate G2 verified\)"), " (checked in the garage test)"),
    (re.compile(r" \(C8, all 12 items\)"), " (all 12 room acceptance checks pass)"),
    (re.compile(r"CALIBRATION_PASS_RULES_DRAFT revision (\d+)"), r"calibration rules, version \1"),
    (re.compile(r"^CAL-P2 per target \(lidar matId screening\)$"), "Lidar returns per target (matId screening)"),
    (re.compile(r"\bjob C4b\b"), "the reference lidar check"),
    (re.compile(r"\brules CAL-L\b"), "the room's lidar rules"),
    (re.compile(r"\bCAL-L\b"), "lidar check"),
)


def plain(text) -> str:
    """`text` with the internal names above in plain words; anything else unchanged."""
    s = "" if text is None else str(text)
    for pat, rep in _RULES:
        s = pat.sub(rep, s)
    return s


def na(value) -> str:
    """A value of an unfinished recording that is not written yet (B6, user 2026-12-23: it showed "None", "sim ? s" and
    "campus None"); both UIs draw it the same way."""
    return "not available yet" if value is None or value == "" else str(value)


def count_text(n, word: str) -> str:
    """"1 warning", "0 warnings", "2 errors": a count with its word in the singular or the plural (user 2026-12-24:
    the status bar showed "1 warnings"). Both UIs build every "N errors" / "N warnings" text with it."""
    n = int(n)
    return f"{n} {word}" if n == 1 else f"{n} {word}s"


def no_streams_text(status: str, startup_minutes=None) -> str:
    """What the player says when a run has no sensor streams to show (B2, user 2026-12-23: "Preview drive: no sensor
    data was produced" was shown for real sensor drives)."""
    if status == "PREVIEW":
        return "Preview drive: no sensor data was produced (chase-camera snapshots only)."
    # run_status (core/recordings_core.py): no summary.json + watchdog.json = ABORTED, + error.txt = ERROR, neither =
    # INCOMPLETE (still being written, or the process died before writing a summary: both look the same on disk)
    if status == "INCOMPLETE":
        return ("No sensor data and no result yet: the run is still being recorded, or it stopped without finishing "
                "(for example, the program was closed or crashed).")       # brand pass B2 (REC19-REC23)
    if status == "ERROR":
        return "The run ended with an error and no sensor data was saved. The error details are in Developer mode."
    if status == "ABORTED" and startup_minutes:            # B-1: the start-up limit (run_words.startup_limit_minutes)
        return (f"The run was ended automatically because the simulation did not finish starting within "
                f"{startup_minutes} minutes. No sensor data was saved.")
    if status == "ABORTED":
        return ("The run was ended automatically because the simulation stopped making progress (it hung). No sensor "
                "data was saved.")
    if status == "STOPPED":
        return "The run was stopped early, before any sensor data was saved."
    return "The run finished, but it has no sensor data (recording was off, or the data was deleted)."


def no_summary_text(status: str) -> str:
    """The details line of a run with no summary.json (review 2026-12-24: "not available yet" was shown for dead runs
    too, and a killed run stays INCOMPLETE on disk)."""
    if status in ("ERROR", "ABORTED"):                     # brand pass B2 (REC30)
        return "Simulated time, speed and checks: not available (the run ended without a result)."
    return "Simulated time, speed and checks: not available (still being recorded, or the run ended without a result)."


# Exact (code, message) pairs with their own wording on screen (none since 2026-12-25; tests patch it).
# History: item 7c (2026-12-23) and D1 (2026-12-24) gave the rsd455 camera_unvalidated warning its own text here. The
# user (2026-12-25, through the lead) replaced that: the warning code camera_unvalidated is shown on no normal screen
# and counted nowhere (UNCOUNTED_CODES below). The runtime (mybots_runtime/rig/validate.py), its CLI, logs and saved
# files keep the warning as they are.
_ISSUE_TEXTS = {}

# Validation codes the app neither shows in the normal view nor counts (user 2026-12-25): camera_unvalidated is the old
# "RGB output has not been validated" flag of the profile table (validated_rgb false: 17 of the 26 camera rows; no
# other text). AppState.issues leaves them out (one place); Developer mode lists them, marked as not counted.
UNCOUNTED_CODES = ("camera_unvalidated",)
NOT_COUNTED_MARK = "(not counted, Developer mode only)"


def counted(issue) -> bool:
    """False for a validation issue the app does not show or count (UNCOUNTED_CODES). Only a warning is ever left out:
    an issue of level "error" (or any level other than "warning") is always shown and counted (review 2 of 073462d)."""
    return not (getattr(issue, "code", None) in UNCOUNTED_CODES and getattr(issue, "level", None) == "warning")


BLOCKING_WARNING_CODES = ("mount_documented_exception",)


def shown_level(issue, state=None) -> str:
    """Screen fix 4 (2026-12-25): the level a validation issue is shown and counted with on the normal screens. The
    runtime's validate() gives a sensor on a blind mount the level "warning" (the rig can still be saved), computed
    live, not read from a file; while that sensor also refuses the run (validate.simulation_blockers lists it) the
    normal screens show it as an error, so a refused Drive is never shown as a mere warning. Display only: the issue,
    its level in the runtime, Save (AppState.errors) and every file are unchanged; Developer mode shows the runtime's
    level as before."""
    lv = getattr(issue, "level", None)
    if state is None or lv != "warning" or getattr(issue, "code", None) not in BLOCKING_WARNING_CODES:
        return lv
    if bool(getattr(state, "developer", False)):
        return lv
    sid = str(getattr(issue, "where", "") or "").split(":")[-1]
    try:
        blockers = list(state.simulation_blockers or [])
    except Exception:                                       # noqa: BLE001  (a test state without a profile table)
        return lv
    return "error" if sid and any(str(b).startswith(f"{sid}: mount ") for b in blockers) else lv


def shown_counts(state) -> tuple:
    """(errors, warnings) of the rig validation with shown_level (the Sensors dot and its tooltip)."""
    levels = [shown_level(i, state) for i in getattr(state, "issues", [])]
    return levels.count("error"), levels.count("warning")


def uncounted_text(issue) -> str:
    """How Developer mode lists an uncounted issue: the runtime's code and text as they are, marked as not counted."""
    return f"[{getattr(issue, 'code', '')}] {getattr(issue, 'message', '')} {NOT_COUNTED_MARK}"


def issue_text(issue, state=None) -> str:
    """The message of a rig validation issue as the Studio shows it: the exact (code, message) pairs in
    ``_ISSUE_TEXTS``, then (brand pass part B, R11-R27, user decision D21) the runtime's known message forms in plain
    words by message code (``core/sensor_words.validation_text``); any other message as the runtime wrote it. Level,
    code and where are never changed. With `state` in Developer mode the runtime's own code and text follow in
    brackets. `state` also gives the mount and profile names (without it the ids are shown)."""
    msg = "" if getattr(issue, "message", None) is None else str(issue.message)
    code = getattr(issue, "code", None)
    text = _ISSUE_TEXTS.get((code, msg))
    if text is None:
        from .sensor_words import validation_text
        text = validation_text(code, msg, state, getattr(issue, "where", None))
    if text is None:
        return msg
    if state is not None and getattr(state, "developer", False):
        return f"{text} [{code}: {msg}]"
    return text


def lidar_params_text(p) -> str:
    """The Rig table's parameters cell of a lidar (both UIs): "360x30 deg, 200 m, 10 Hz". A field of view or range the
    profile does not give reads "unknown", never a number (P15, brand pass part B: it printed 360 / 0 deg and 0 m). In
    the shipped profile table every lidar has all three (checked 2026-12-24: 101 lidars, none missing)."""
    def num(x):
        return isinstance(x, (int, float)) and not isinstance(x, bool)
    hf = f"{p.hfov_deg:.0f}" if num(p.hfov_deg) else "unknown"
    vf = f"{p.vfov_deg:.0f}" if num(p.vfov_deg) else "unknown"
    fov = f"{hf}x{vf} deg" if num(p.hfov_deg) and num(p.vfov_deg) else f"FOV {hf} x {vf} deg"
    rng = f"{p.range_m:.0f} m" if num(p.range_m) else "range unknown"
    return f"{fov}, {rng}, {p.rate_hz or 10:g} Hz"
