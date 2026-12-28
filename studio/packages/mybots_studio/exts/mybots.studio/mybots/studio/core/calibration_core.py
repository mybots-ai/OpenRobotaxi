"""Calibration screens (pure, no Kit): start checks, the runner command, the run monitor's state sequence, the STOP
file, the 60 s terminate fallback, and the result table. docs/v020_sensors/SENSOR_ADAPTERS.md section 3, row C.

The Studio never simulates and never judges. It starts Agent C's runner (tools/v020/calibration/runner.py) as a child
process, the way Drive starts cli_run (drive_view.py `_start_run`), and talks to it only through files in the run
folder: it writes `stop`, and reads `progress.json` and `result.json`.

File contract READ here: the one the runner actually writes, tools/v020/calibration/contract.py (schema
"mybots.calibration_run.v0", C's phase and status names). SENSOR_ADAPTERS.md 3.2 / 3.4 proposed other names
(`mybots.calibration.progress/1`, `mybots.calibration/1`); C did not change either (HANDOVER_C_TO_S.md section 7, "File
contract not reconciled"). The result table also accepts the 3.4 list form of `checks`, so either can be shown.

Approved Studio values (S_PASS_RULES_DRAFT.md, P1-P5 APPROVED 2026-12-16, user round 2 item 9):
  P2  progress.json unchanged for 30 s of wall time while the process lives -> "runner not responding"; no action.
  P3  60 s of wall time after the stop file with the process still alive -> the Studio terminates it (the drive's
      value, drive_view.py `_monitor`: `time.time() - t_stop > 60`).
Every other number below names its source; ESTIMATE / NOT CONFIRMED where it is one.
"""
from __future__ import annotations

import json
import math
import re
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from .run_mode import busy_refusal

# ---------------------------------------------------------------------------------------------- the runner's contract
RUNNER_SCHEMA = "mybots.calibration_run.v0"            # tools/v020/calibration/contract.py:31
RUNNER_PHASES = ("preflight", "load", "settle", "turn", "brake", "finalise", "estimate", "done")   # contract.py:33
RUNNER_STATUSES = ("finished", "stopped", "timeout", "error")                                       # contract.py:34
SPEC_SCHEMA = "mybots.calibration/1"                   # SENSOR_ADAPTERS.md 3.4 (proposed, not written by the runner)

# ---------------------------------------------------------------------------------------------- approved Studio values
NO_PROGRESS_S = 30.0                                   # P2 (APPROVED 2026-12-16)
STOP_FALLBACK_S = 60.0                                 # P3 (APPROVED 2026-12-16; drive_view.py `_monitor`)
KILL_AFTER_TERM_S = 10.0                               # SIGTERM -> SIGKILL spacing of the gate tools' limit.py:29-34
FLOOR_GB = 10.0                                        # user decision 2026-12-16 item 6; guards.py:16 (decimal GB)

# ---------------------------------------------------------------------------------------------- runner command
RUNNER_REL = "tools/v020/calibration/runner.py"
LIMITS_REL = "tools/v020/calibration/frozen_limits_rev8.json"  # rules revision 8 FROZEN (user round 2 item 1)
ISAAC_PYTHON_DEFAULT = "/opt/IsaacSim/python.sh"       # cli_run.py:46 (ISAAC_PYTHON overrides)
# The runner's own hard wall-time limit (--max-wall-s; the runner writes result.json "timeout" and exits 3,
# guards.HardTimeLimit): MAX_WALL_S, below MINUTES. It was 2400 s, the C8 run 1 command (CALIBRATION_ROOM_PLAN.md
# section 13), which judged runs (their own commands) keep. The plan's outer gate limit (the gate tool
# limit.py 2700 s with LIMIT_MIN_FREE_GB=10) is NOT used: no product module may name the gate tools (user T5 condition,
# tests/unit/test_harness_never_in_product.py). The runner's start-up disk guard (guards.require_disk) still applies.
MAX_WALL_MIN_S = 2400
# The deck drive damping: the run must pass the value the campus authors; the runner refuses any other and never
# overrides it (room_inputs.py:140-142). Campus v0.6.6 usd/layers/physics.usda:1819
# `float drive:angular:physics:damping = 100000` (read 2026-12-17); D14 approved with a condition (APPROVAL_BATCH_1_
# ANSWERS.md:60); the plan's C8 command passes --damping 1e5.
DECK_DAMPING = 1e5
DECK_DAMPING_SOURCE = "campus v0.6.6 usd/layers/physics.usda:1819 (Turntable_Joint drive damping 100000)"
SET_DPS = 6.0                                          # CAL-T3 set speed, rules C11 (frozen_limits_rev8.json T3_set_dps)
# v0.2.0 (user decision 2026-12-22: cameras and the roof lidar only): the room records no ultrasonic head. The only
# value is "" (the runner is started without --ultrasonic); "raycast" was removed with NVIDIA Physics Raycast and
# "acoustic" is not available in v0.2.0 (ultrasonic_refusal).
ULTRASONIC_CHOICES = ("",)

# ---------------------------------------------------------------------------------------------- expected disk / time
# ESTIMATES from measured bases (CALIBRATION_ROOM_PLAN.md section 9 and section 13); NOT CONFIRMED for other rigs.
CAMERA_BYTES_PER_FRAME_1280x720 = 3.1e6                # plan section 9: 127 PNGs = 391 MB at 1280 x 720
RECORDED_SIM_S = 61.0                                  # plan section 13 table: "Turn + brake (61 s simulated)"
FIXED_BYTES = 0.05e9                                   # plan section 13: "poses / logs 0.05 GB"
LIDAR_POINTS_FALLBACK = 40000                          # drive_core.LIDAR_POINTS_FALLBACK
MINUTES = dict(full_turn=29, stop_run=16)              # plan section 13 estimate table (NOT CONFIRMED)
# Q18 (owner's answer, message 3): "Both limits are only there to end a frozen run ... a run that is still making
# progress is never ended because it takes long ... If you cannot tell a slow run from a frozen one, set its limit to
# three times the app's own time estimate, but at least 40 minutes for a calibration run". During the recording (from
# the end of the room start-up to the end of finalise) the runtime Session's watchdog ends a runner that stops making
# progress (60 s a step; its native backstop needs no GIL; watchdog_ended below), so there the app's runs have no wall
# limit (review B-4: LIMIT_OUTSIDE_RECORDING, the runner's --limit-outside-recording stops the clock). Before it
# (setup check, Isaac start, room start-up: the stage-load beat comes whether or not loading moves on) and after it
# (the estimate reports no progress for minutes, thinning, Isaac's close) a slow run cannot be told from a frozen one:
# 3 x the app's estimate, at least 40 minutes (29 min: 87 min = 5220 s), for those steps together.
MAX_WALL_S = max(MAX_WALL_MIN_S, 3 * 60 * MINUTES["full_turn"])
LIMIT_OUTSIDE_RECORDING = "--limit-outside-recording"


def lidar_bytes_per_scan(channels: Optional[int], profile_name: str) -> float:
    """The calibration room's own lidar estimate (review fix C3, 2026-12-25: it no longer says "as Drive"; it feeds
    the room's disk refusal, so it is not changed with Drive's display estimate): a profile with rings ("channels" <=
    256) and a column count in its name ("<n>res") writes one point per ring and column, 24 bytes per point, 80 %
    returns; any other profile counts its "channels" (or LIDAR_POINTS_FALLBACK) as points per scan, at most 400 000,
    16 bytes per point, 80 % returns."""
    pts = int(channels or LIDAR_POINTS_FALLBACK)
    columns = re.search(r"(\d+)res$", profile_name or "")
    if pts <= 256 and columns:
        return 24 * pts * int(columns.group(1)) * 0.8
    return 16 * min(pts, 400000) * 0.8


def sensor_infos(rig, profiles) -> List[dict]:
    """The enabled rig sensors as expected_run() needs them; rate and resolution read as drive_core.expected_disk does
    (fix round 2026-12-25, section 2: a camera's resolution is the size the runtime renders, drive_core.camera_frame_size;
    the five lens cameras were counted at the rig's or the profile's 1280x720)."""
    from .drive_core import camera_frame_size
    out = []
    for s in rig.sensors:
        if not s.enabled:
            continue
        p = profiles.get(s.profile.get("source", ""), s.type, s.profile.get("name", "")) if profiles else None
        if s.type == "camera":
            res = camera_frame_size(s, p, getattr(profiles, "isaac_version", ""))
        else:
            res = s.params.get("resolution") or ((p.overridable.get("resolution") or {}).get("default") if p else None)
        out.append(dict(id=s.id, type=s.type, rate_hz=float(s.params.get("rate_hz", (p.rate_hz if p else None) or 10)),
                        resolution=res or [1280, 720], channels=(p.raw.get("channels") if p else None),
                        profile_name=s.profile.get("name", "")))
    return out


def expected_run(sensors: List[dict], ultrasonic: str = "") -> dict:
    """ESTIMATE of one full-turn run. sensors: [{id, type, rate_hz, resolution, channels, profile_name}] (enabled only).
    -> {per_sensor: {id: bytes}, ultrasonic_bytes, total_bytes, total_gb, minutes, basis}."""
    per = {}
    for s in sensors:
        rate = float(s.get("rate_hz") or 10.0)
        if s.get("type") == "camera":
            w, h = s.get("resolution") or (1280, 720)
            frame = CAMERA_BYTES_PER_FRAME_1280x720 * (w * h) / (1280 * 720)
        elif s.get("type") == "lidar":
            frame = lidar_bytes_per_scan(s.get("channels"), s.get("profile_name", ""))
        else:
            continue
        per[s["id"]] = frame * rate * RECORDED_SIM_S
    if ultrasonic:
        raise ValueError(ultrasonic_refusal(ultrasonic))
    us_b = 0.0                                             # no ultrasonic head in the room in v0.2.0
    total = sum(per.values()) + us_b + FIXED_BYTES
    return dict(per_sensor=per, ultrasonic_bytes=us_b, total_bytes=total, total_gb=round(total / 1e9, 2),
                minutes=MINUTES["full_turn"],
                basis="ESTIMATE: CALIBRATION_ROOM_PLAN.md sections 9 and 13 (camera 3.1 MB per 1280x720 PNG, lidar "
                      "points per scan from its profile, 80 % returns, 24 B per point with rings and columns, "
                      "else 16 B, 61 s recorded; no ultrasonic heads in v0.2.0); minutes NOT CONFIRMED")


def disk_refusal(free_bytes: float, expected_gb: float, floor_gb: float = FLOOR_GB) -> Optional[str]:
    """The guards' own test (guards.py:27-29, decimal GB): refused when free - expected < floor."""
    free_gb = round(free_bytes / 1e9, 2)
    if free_gb - expected_gb < floor_gb:
        return (f"not enough disk: {free_gb:.1f} GB free - {expected_gb:.2f} GB expected is below the "
                f"{floor_gb:.0f} GB floor")
    return None


# ---------------------------------------------------------------------------------------------- room rule per lidar
# User decision 2026-12-17: "In the Studio calibration screen, these lidars show 'room calibration not available for
# this lidar' with the reason, not a blank or a silent skip." The room has a lidar rule only for the reference lidar
# (rules CAL-L, docs/v020_sensors/CALIBRATION_PASS_RULES_DRAFT.md:600: "one reference lidar, the M4 roof lidar (OS1
# 128x1024)", queue job C4b) on the roof mount r01_lidar_slot. CAL-L6 (the six C6 lidars) is not run in the room for
# v0.2.0 (user decision 2026-12-17, "C6: not checkable in the room approved"; rules section 14). Lead decision
# 2026-12-17 (B5): every lidar of the rig is listed, disabled ones too (marked disabled); "available" only for the OS1
# profile on r01_lidar_slot; any other mount or profile -> "room calibration not available for this lidar: <reason>".
# The table is the runner's (tools/v020/calibration/contract.py `room_lidar_rule`, used by estimate.run_all for the
# same decision), mirrored here verbatim (the Studio never imports the runner's modules); tests/unit/
# test_calibration_core.py compares the two. One table of reasons; nothing else decides it.
REFERENCE_LIDAR_PROFILE = "OS1_REV7_128ch10hz1024res"   # contract.py REFERENCE_LIDAR_PROFILE
REFERENCE_LIDAR_MOUNT = "r01_lidar_slot"                 # contract.py REFERENCE_LIDAR_MOUNT
ROOM_LIDAR_RULE = "CAL-L pose check (C24-C26): the room's reference lidar (job C4b)"
ROOM_LIDAR_RULES = {REFERENCE_LIDAR_PROFILE: ROOM_LIDAR_RULE}
NO_ROOM_RULE = "no room rule"
ROOM_LIDAR_UNAVAILABLE = "room calibration not available for this lidar"
C6_LIDARS = ("VLS_128", "multiScan136_Profile01_20Hz_0p125deg", "multiScan166_Profile01_20Hz_0p125deg",
             "Profile01_4p0m_33p3Hz", "Profile03_5p5m_33p3Hz", "nanoScan3")    # docs/GATES_V020_CHANGES.md:711-722
NO_ROOM_RULE_REASON = {
    "c6": ("not checkable in the room: its committed G2 references are garage surfaces; it is not in v0.2.0 (dropped / "
           "held, docs/GATES_V020_CHANGES.md:711-722); its mount check is the G2 garage gate (user decision 2026-12-17)"),
    "other": ("the room judges only the reference lidar OS1_REV7_128ch10hz1024res (rules CAL-L: one reference lidar, "
              "the roof OS1 128x1024); no room rule exists for this profile"),
    "mount": ("the room's lidar rule (CAL-L, job C4b) is for the reference OS1 on the roof mount r01_lidar_slot only "
              "(its crops and visibility check are computed from that mount); no room rule exists for this mount"),
}
DISABLED_NOTE = "disabled in this rig: not recorded, not checked"
LIDAR_STYLES = dict(available="calibration.lidar.available", unavailable="calibration.lidar.unavailable",
                    disabled="calibration.lidar.disabled")


def room_lidar_rule(profile_name: Optional[str], mount: Optional[str]) -> dict:
    """-> {available, rule, reason} (contract.py room_lidar_rule, verbatim): available only for the reference profile
    on the reference mount; otherwise NO_ROOM_RULE and the reason from NO_ROOM_RULE_REASON."""
    name, mt = profile_name or "", mount or ""
    if name == REFERENCE_LIDAR_PROFILE and mt == REFERENCE_LIDAR_MOUNT:
        return dict(available=True, rule=ROOM_LIDAR_RULE, reason=None)
    key = "c6" if name in C6_LIDARS else ("mount" if name == REFERENCE_LIDAR_PROFILE else "other")
    return dict(available=False, rule=NO_ROOM_RULE, reason=NO_ROOM_RULE_REASON[key])


def rig_lidars(rig) -> List[dict]:
    """Every lidar of the rig, enabled or not (sensor_infos lists only enabled sensors): {id, type, profile_name,
    mount, enabled}."""
    return [dict(id=s.id, type=s.type, profile_name=(s.profile or {}).get("name", ""), mount=s.mount,
                 enabled=bool(s.enabled)) for s in rig.sensors if s.type == "lidar"]


def lidar_room_lines(lidars: List[dict]) -> List[dict]:
    """One visible line per lidar (rig_lidars rows; a row without `enabled` counts as enabled): {id, profile, mount,
    enabled, available, style, text}. A lidar without a room rule says ROOM_LIDAR_UNAVAILABLE with its reason, never a
    blank or a silent skip; a disabled lidar is listed and marked disabled (never available: it is not recorded)."""
    out = []
    for s in lidars:
        if s.get("type") != "lidar":
            continue
        name, mount, on = s.get("profile_name") or "", s.get("mount") or "", s.get("enabled", True) is not False
        r = room_lidar_rule(name, mount)
        head = f"{s['id']} ({name or 'no profile'} on {mount or 'no mount'})" + ("" if on else " [disabled]")
        if r["available"] and on:
            text = f"{head}: room calibration: {r['rule']}"
        elif r["available"]:
            text = f"{head}: {ROOM_LIDAR_UNAVAILABLE}: {DISABLED_NOTE} (enabled, it would get: {r['rule']})"
        else:
            text = f"{head}: {ROOM_LIDAR_UNAVAILABLE}: {r['reason']}" + ("" if on else f"; {DISABLED_NOTE}")
        avail = bool(r["available"] and on)
        out.append(dict(id=s["id"], profile=name, mount=mount, enabled=on, available=avail, text=text,
                        style=LIDAR_STYLES["available" if avail else ("unavailable" if on else "disabled")]))
    return out


# ---------------------------------------------------------------------------------------------- judged room runs
# Lead decision 2026-12-17: the "Judged (rules revision 8)" option stays visible but DISABLED.
# User's condition: all 12 C8 acceptance items yes before any judged room run (user 2026-12-17).
# The single switch; only a user decision may change it.
# User decision 2026-12-24: judged runs stay switched off in Studio for v0.2.0; the setting is unchanged. The reason
# no longer says "and validated" (nothing defines it); user's text, verbatim.
JUDGED_ROOM_RUNS_OPEN = False
JUDGED_CLOSED_REASON = "Not available in v0.2.0. OpenRobotaxi runs calibration as a rehearsal."   # D3 (user 2026-12-24)


def judged_available(flag: Optional[bool] = None) -> bool:
    """True when a judged room run may be chosen. Reads JUDGED_ROOM_RUNS_OPEN unless a flag is passed (tests)."""
    return bool(JUDGED_ROOM_RUNS_OPEN if flag is None else flag)


def run_options(flag: Optional[bool] = None) -> List[dict]:
    """The Run choices the setup screen shows: value (rehearsal), text, enabled, and the visible reason when disabled."""
    ok = judged_available(flag)
    return [dict(rehearsal=True, text="Rehearsal (not judged)", enabled=True, reason=None),
            dict(rehearsal=False, text="Judged (rules revision 8)", enabled=ok,
                 reason=None if ok else JUDGED_CLOSED_REASON)]


# User 2026-12-23: "Calibration screen: say clearly that v0.2.0 offers rehearsal only. Do not show the judged option as
# something the user can unlock." The screens (both UIs) draw only the enabled run_options and, while judged
# room runs are closed, this line; JUDGED_CLOSED_REASON and run_options stay as they are (start_refusals, tests).
REHEARSAL_ONLY_TEXT = "v0.2.0 offers rehearsal runs only. A rehearsal is not judged: it gives no PASS or FAIL."


def run_scope_text(flag: Optional[bool] = None) -> Optional[str]:
    """The line under the Run choices: REHEARSAL_ONLY_TEXT while judged room runs are closed, else None."""
    return None if judged_available(flag) else REHEARSAL_ONLY_TEXT


def start_refusals(*, runner_present: bool, rig_errors: List[str], blockers: List[str], sensor_types: List[str],
                   free_bytes: float, expected_gb: float, busy: Optional[str] = None,
                   rehearsal: bool = True, outside: Optional[str] = None) -> List[str]:
    """Every reason the Start button is refused (empty = may start). Shown, never silent. outside: the refusal for a
    run outside this Studio, or a failed process check (core/active_runs.start_check; guard approved 2026-12-22)."""
    out = []
    if not rehearsal and not judged_available():
        out.append(f"judged run not available: {JUDGED_CLOSED_REASON}")
    if not runner_present:
        out.append(f"the calibration runner is not in this installation ({RUNNER_REL}; it is not in "
                   f"data/delivery_include.txt)")
    if busy:
        out.append(busy_refusal(busy))
    elif outside:
        out.append(outside)
    if rig_errors or blockers:
        out.append("the rig cannot be simulated - see the Rig screen")     # as Drive (drive_view.py `_start_run`)
    from mybots_runtime.rig import sensor_types as _st
    for t in sorted({str(t) for t in sensor_types}):                     # radar, RTX Acoustic, Physics Raycast (2026-12-22)
        ref = _st.refusal(t)
        if ref:
            out.append(ref[1])
    d = disk_refusal(free_bytes, expected_gb)
    if d:
        out.append(d)
    return out


def ultrasonic_refusal(value: str) -> str:
    """Why a room run with ultrasonic heads is refused in v0.2.0 (user decision 2026-12-22), naming each option asked
    for: "raycast" = NVIDIA Physics Raycast, removed; "acoustic" = NVIDIA RTX Acoustic, not available in v0.2.0."""
    from mybots_runtime.rig import sensor_types
    names = {"raycast": sensor_types.RAYCAST_REMOVED_MESSAGE, "acoustic": sensor_types.ACOUSTIC_MESSAGE}
    parts = [names.get(u.strip(), f"unknown ultrasonic option {u.strip()!r}") for u in str(value).split(",") if u.strip()]
    return "the calibration room records cameras and the lidar only in v0.2.0: " + " ".join(parts)


def stop_button(cal_run: Optional[dict]) -> Tuple[str, bool]:
    """(text, enabled) of the Stop button. Only while the runner process exists (starting / running): in 'releasing'
    there is no process yet and a press would do nothing (review 2026-12-17: never silent)."""
    s = (cal_run or {}).get("state")
    if s == "stopping":
        return "Stop sent", False
    if s in ("starting", "running"):
        return "Stop", True
    return "Stop (once the runner has started)", False


def build_command(*, repo: Path, rig_path: Path, run_dir: Path, campus_tag: str, rehearsal: bool, ultrasonic: str,
                  expected_gb: float, isaac_python: str = ISAAC_PYTHON_DEFAULT) -> List[str]:
    """The runner CLI (runner.py:555-573) as the plan's C8 command (section 13), without the gate tools' outer limit."""
    if ultrasonic:                                         # v0.2.0: never passed on (user decision 2026-12-22)
        raise ValueError(ultrasonic_refusal(ultrasonic))
    repo = Path(repo)
    cmd = [isaac_python, str(repo / RUNNER_REL),
           "--run-dir", str(run_dir), "--rig", str(rig_path), "--campus-tag", str(campus_tag),
           "--compat", str(repo / "data" / "compatibility.json"), "--damping", f"{DECK_DAMPING:g}",
           "--set-dps", f"{SET_DPS:g}", "--limits", str(repo / LIMITS_REL),
           "--max-wall-s", str(MAX_WALL_S), LIMIT_OUTSIDE_RECORDING, "--expected-disk-gb", f"{expected_gb:.2f}"]
    if rehearsal:
        cmd += ["--rehearsal"]
    return cmd


KIT_ENV_DROP = ("PYTHONHOME", "PYTHONPATH_ORIG", "CARB_APP_PATH", "EXP_PATH", "ISAAC_PATH", "LD_LIBRARY_PATH",
                "LD_PRELOAD")                          # as drive_view.py `_start_run` (the Studio's Kit variables)


def launch_env(base: dict, repo: Path, studio_context_json: str) -> dict:
    """Child environment: the runtime on PYTHONPATH, MYBOTS_STUDIO_CONTEXT (required by C, HANDOVER_C_TO_S.md section
    1), and none of the Studio's own Kit variables."""
    env = dict(base, PYTHONPATH=str(Path(repo) / "packages" / "mybots_runtime"))
    env["MYBOTS_STUDIO_CONTEXT"] = studio_context_json
    for k in KIT_ENV_DROP:
        env.pop(k, None)
    return env


def stop_file_text(now_wall: float) -> str:
    """SENSOR_ADAPTERS.md 3.3: `stop <wall_utc>` (the runner accepts any content, contract.py:6)."""
    return "stop " + time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(now_wall)) + "\n"


def read_json(path: Path) -> Optional[dict]:
    """None when missing or not (yet) valid JSON. The runner writes atomically (contract.write_json_atomic)."""
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


EXIT_CODES = {                                         # plan 13; runner.py:603, :620; guards.py HardTimeLimit / require_disk
    0: "finished or stopped",
    1: "runner exception, or a failure after result.json (see runner.log)",
    2: "result status other than finished or stopped (see result.json)",
    3: "runner wall-time limit",
    4: "disk refused",
}
# NOT CONFIRMED: Isaac's python.sh may map every non-zero status to 1 (cli_run.py:6-7); result.json is what counts.


def watchdog_ended(run_dir) -> bool:
    """Q18: the runtime's watchdog ended the runner (it stopped making progress while Kit ran; mybots_runtime/watchdog.py):
    its thread wrote <run_dir>/watchdog.json, or its native backstop (Python blocked) wrote watchdog_native.txt with
    "Timeout" (an armed backstop that never fired leaves that file empty; supervise.py reads both the same way)."""
    if not run_dir:
        return False
    d = Path(run_dir)
    try:
        return (d / "watchdog.json").is_file() or (d / "watchdog_native.txt").read_text(errors="replace").startswith(
            "Timeout")
    except OSError:
        return False


def exit_text(code: Optional[int]) -> str:
    if code is None:
        return ""
    return f"exit code {code}" + (f" ({EXIT_CODES[code]})" if code in EXIT_CODES else "")


# ---------------------------------------------------------------------------------------------- the run monitor
class CalibrationMonitor:
    """State sequence of one calibration run as the Studio sees it (pure; the view polls the files and the process).

    starting  -> process alive, no progress.json yet
    running   -> progress.json read (phase = the runner's)
    stopping  -> the Studio wrote the stop file, process alive
    then, after the process exits: finished | stopped | timeout | error (result.json `status`), terminated (P3 fired, no
    result.json), exited (no result.json for another reason).
    `notes` carries "runner not responding" (P2); `action` = "terminate" once when P3 fires.
    `events` is the Studio's own log of the run (the exit time is recorded here: the runner cannot write after it exits,
    SENSOR_ADAPTERS.md 3.5).
    """

    FINAL = ("finished", "stopped", "timeout", "error", "terminated", "exited")

    def __init__(self, started_wall: float, run_dir: str = ""):
        self.started = float(started_wall)
        self.run_dir = run_dir
        self.state = "starting"
        self.progress: Optional[dict] = None
        self.last_change = self.started
        self.stop_wall: Optional[float] = None
        self.terminated_wall: Optional[float] = None
        self.exit_code: Optional[int] = None
        self.result: Optional[dict] = None
        self.not_responding = False
        self.hung = False                                  # Q18: ended by the runtime's watchdog (watchdog_ended)
        self.events: List[dict] = [dict(event="start", wall=self.started)]

    def _event(self, name, now, **kw):
        self.events.append(dict(event=name, wall=float(now), **kw))

    def request_stop(self, now: float) -> Optional[str]:
        """The Stop button. Returns the stop file text (None when there is nothing to stop or it was already sent)."""
        if self.state in self.FINAL or self.stop_wall is not None:
            return None
        self.stop_wall = float(now)
        self.state = "stopping"
        self._event("stop_written", now)
        return stop_file_text(now)

    def tick(self, now: float, alive: bool, exit_code: Optional[int], progress: Optional[dict],
             result: Optional[dict]) -> dict:
        action = None
        if progress is not None and progress != self.progress:
            self.progress = progress
            self.last_change = float(now)
        if self.state in self.FINAL:
            return self.snapshot(now)
        if alive:
            silent = now - self.last_change
            nr = silent > NO_PROGRESS_S
            if nr and not self.not_responding:
                self._event("no_progress", now, silent_s=round(silent, 1))
            self.not_responding = nr
            if self.stop_wall is not None:
                self.state = "stopping"
                if self.terminated_wall is None and now - self.stop_wall > STOP_FALLBACK_S:
                    self.terminated_wall = float(now)
                    self._event("terminate", now, after_stop_s=round(now - self.stop_wall, 1))
                    action = "terminate"
            else:
                self.state = "running" if self.progress is not None else "starting"
            snap = self.snapshot(now)
            snap["action"] = action
            return snap
        self.exit_code = exit_code
        self.not_responding = False
        self.result = result
        if result is not None and result.get("status") in RUNNER_STATUSES:
            self.state = result["status"]
        elif result is not None and result.get("status") in ("passed", "failed"):      # SENSOR_ADAPTERS.md 3.4 form
            self.state = "finished"
        elif self.terminated_wall is not None:
            self.state = "terminated"
        else:
            self.state = "exited"
            self.hung = watchdog_ended(self.run_dir)
        self._event("exit", now, exit_code=exit_code, state=self.state, result_json=result is not None)
        return self.snapshot(now)

    def snapshot(self, now: float) -> dict:
        p = self.progress or {}
        angle = p.get("angle_deg")
        out = dict(state=self.state, phase=p.get("phase"), angle_deg=angle,
                   turn_fraction=None if angle is None else max(0.0, min(1.0, float(angle) / 360.0)),
                   speed_dps=p.get("speed_dps"), t_sim_s=p.get("t_sim_s"), frames=dict(p.get("frames") or {}),
                   stop_seen=p.get("stop_seen"), message=p.get("message") or "", wall_s=round(now - self.started, 1),
                   exit_code=self.exit_code, notes=[], action=None)
        if p and p.get("schema") not in (None, RUNNER_SCHEMA):
            out["notes"].append(f"unknown progress schema {p.get('schema')!r}: shown as read")
        if self.not_responding and self.state in ("starting", "running", "stopping"):
            out["notes"].append(f"runner not responding (progress.json unchanged for "
                                f"{now - self.last_change:.0f} s)")
        out["status_line"] = status_line(out, self)
        return out


def status_line(snap: dict, mon: CalibrationMonitor) -> str:
    s = snap["state"]
    if s == "starting":
        return "starting"
    if s == "running":
        a = snap.get("angle_deg")
        return f"{snap.get('phase') or 'running'}" + (f" - deck {a:.1f} deg" if a is not None else "")
    if s == "stopping":
        seen = " - stop seen by the runner" if snap.get("stop_seen") else ""
        return f"stopping ({snap['wall_s'] - (mon.stop_wall - mon.started):.0f} s since Stop){seen}"
    if s == "terminated":
        return "runner did not stop; terminated"                        # SENSOR_ADAPTERS.md 3.3
    code = f" ({exit_text(snap.get('exit_code'))})" if snap.get("exit_code") is not None else ""   # Q18: unknown
    if s == "exited" and mon.hung:                                       # after a restart: no "()"
        return "runner stopped making progress and was ended by its watchdog, without result.json" + code
    if s == "exited":
        return "runner exited without result.json" + code
    return s


# ---------------------------------------------------------------------------------------------- the result table
STATE_KIND = {"PASS": "pass", "FAIL": "fail", "NOT JUDGED": "not_judged", "REPORTED": "reported",
              "NOT USED": "not_judged", "NOT USED at design pose": "not_judged",
              "rehearsal, not judged": "rehearsal",
              "NVIDIA crash, not judged": "not_judged"}          # crash rule, user decision 2026-12-19 (contract.py)


def state_kind(state) -> str:
    """Style-name suffix for a check state (calibration.state.<kind>)."""
    return STATE_KIND.get(str(state), "other")


def load_limit_values(path: Path) -> Dict[str, dict]:
    """frozen_limits_rev8.json `values` ({key: {value, row, text}}); {} when missing."""
    d = read_json(path) or {}
    return dict(d.get("values") or {})


def _limit_numbers(v) -> List[float]:
    """The numbers of a limit value (a number, a list of numbers, a dict's number values), for _fmt_num."""
    if isinstance(v, bool) or v is None:
        return []
    if isinstance(v, (int, float)):
        return [v] if math.isfinite(v) else []
    if isinstance(v, (list, tuple)):
        return [x for y in v for x in _limit_numbers(y)]
    if isinstance(v, dict):
        return [x for y in v.values() if not isinstance(y, (dict, list, tuple)) for x in _limit_numbers(y)]
    return []


def _onto_limit(v: float, shown: float, limits) -> bool:
    """The text `shown` of `v` was rounded onto or across one of `limits` (bug 16)."""
    return any((v < lim <= shown) or (shown <= lim < v) for lim in limits)


def _fmt_num(v, limits=()) -> str:
    if isinstance(v, bool) or v is None:
        return str(v)
    if isinstance(v, int):
        return str(v)
    if isinstance(v, float):
        if not math.isfinite(v):
            return str(v)
        n = 6 if abs(v) >= 100 else 4
        txt = f"{v:.{n}g}"                                   # P19: 360.0096 deg read "360" against a [360, 362] limit
        # review of d67aa96 (nit): a value rounded onto a round number (a limit is one: 360, 0.05) is never shown as
        # that number: 359.99996 -> "359.99996", not "360"; 0.0500004 -> "0.0500004", not "0.05"
        sig = re.sub(r"[^0-9]", "", txt.split("e")[0]).strip("0")
        if float(txt) != v and len(sig) <= 2:
            n, txt = 10, f"{v:.10g}"
        # bug 16: nor onto or across a limit of its row (`limits`): 362.0004 against [360, 362] read "362" and 1.0201
        # against 1.02 read "1.02", next to a FAIL; one more digit until the text is on the value's side of the limit
        while n < 17 and _onto_limit(v, float(txt), limits):
            n += 1
            txt = f"{v:.{n}g}"
        return txt
    return str(v)


def fmt_measured(v, max_items: int = 6, limits=()) -> str:
    """Compact text of a `measured` value: numbers to 4 significant digits; dicts as k=v for their scalar items.
    `limits`: the numbers of the row's limit (bug 16: never shown rounded onto one)."""
    if v is None:
        return ""
    if isinstance(v, dict):
        items = [(k, x) for k, x in v.items() if isinstance(x, (int, float, str, bool)) or x is None]
        txt = ", ".join(f"{k}={_fmt_num(x, limits)}" for k, x in items[:max_items])
        more = len(v) - min(len(items), max_items)
        return txt + (f" (+{more} more in result.json)" if more > 0 else "")
    if isinstance(v, (list, tuple)):
        return "[" + ", ".join(_fmt_num(x, limits) for x in v[:max_items]) + (", ..." if len(v) > max_items else "") + "]"
    return _fmt_num(v, limits)


_MEASURED_SKIP = {"state", "reason", "measured", "traceback", "limit", "note"}


def fmt_measured_row(v, limits=()) -> str:
    """The Measured column of a check row (P19, brand pass part B: the 6-value cap of fmt_measured pushed the key value,
    e.g. CAL-T2's turn_angle_deg, into "+N more", and nested values such as `speed` were never shown). Every scalar of
    the dict is shown, then the scalars of each nested dict as name.key=value; only deeper values and lists of a nested
    dict stay "+N more in result.json"."""
    if not isinstance(v, dict):
        return fmt_measured(v, limits=limits)
    scal = lambda x: isinstance(x, (int, float, str, bool)) or x is None  # noqa: E731
    parts, more = [], 0
    for k, x in v.items():
        if scal(x):
            parts.append(f"{k}={_fmt_num(x, limits)}")
    for k, x in v.items():
        if isinstance(x, dict):
            for kk, xx in x.items():
                if scal(xx):
                    parts.append(f"{k}.{kk}={_fmt_num(xx, limits)}")
                else:
                    more += 1
        elif not scal(x):
            more += 1
    return ", ".join(parts) + (f" (+{more} more in result.json)" if more else "")


def _measured_of(c: dict, limits=()) -> str:
    if "measured" in c:
        return fmt_measured_row(c["measured"], limits)
    rest = {k: v for k, v in c.items() if k not in _MEASURED_SKIP and not k.startswith("limit")
            and not (isinstance(v, dict) and "state" in v)}
    return fmt_measured(rest, limits=limits)


def _limit_keys(check_id: str, part: str, values: Dict[str, dict]) -> List[str]:
    """The frozen limits file's keys of a row: by its key prefix (e.g. CAL-T2 -> T2_*) or its rules row (e.g. C21)."""
    keys = []
    if part and re.fullmatch(r"C\d+", part):
        keys = [k for k, v in values.items() if v.get("row") == part]
    elif part and re.fullmatch(r"[A-Z]\d+", part):
        keys = [k for k in values if k.startswith(part + "_")]
    elif not part:
        m = re.fullmatch(r"CAL-([A-Z]\d+)", check_id.split(":")[0])
        if m:
            keys = [k for k in values if k.startswith(m.group(1) + "_")]
    return keys


def limit_values(check_id: str, part: str, c: dict, values: Dict[str, dict]) -> List[float]:
    """Bug 16: the numbers of the limit a row shows (limit_text): the run's own `limit*` values, else the frozen
    limits file's values of the row. The Measured text is never rounded onto one of them."""
    own = [v for k, v in c.items() if k.startswith("limit") and not isinstance(v, dict)]
    if own:
        return _limit_numbers(own)
    return _limit_numbers([values[k].get("value") for k in _limit_keys(check_id, part, values)])


def limit_text(check_id: str, part: str, c: dict, values: Dict[str, dict]) -> str:
    """The limit shown in a row. A limit the run wrote itself (`limit*` keys) first; else the frozen limits file's own
    row text, matched by its key prefix (e.g. CAL-T2 -> T2_*) or its rules row (e.g. C21). Nothing is typed here."""
    own = {k: v for k, v in c.items() if k.startswith("limit") and not isinstance(v, dict)}
    if own:
        return ", ".join(f"{k}={_fmt_num(v)}" for k, v in own.items()) + " (from the run)"
    keys = _limit_keys(check_id, part, values)
    seen, out = set(), []
    for k in keys:
        row, text = values[k].get("row"), values[k].get("text")
        if (row, text) not in seen:
            seen.add((row, text))
            out.append(f"{row}: {text}")
    return "; ".join(out)


def _raw_of(c: dict) -> dict:
    """The values behind a row's Measured and Limit texts, as result.json has them (brand pass part B, CAL37 / CAL38:
    core/calibration_words.py words them on screen; the texts above are unchanged)."""
    rest = {k: v for k, v in c.items() if k not in _MEASURED_SKIP and not k.startswith("limit")
            and not (isinstance(v, dict) and "state" in v)}                   # as _measured_of
    return dict(measured_raw=c["measured"] if "measured" in c else rest,
                limit_raw={k: v for k, v in c.items() if k.startswith("limit") and not isinstance(v, dict)})


def _rows_from_dict_checks(checks: dict, values: dict) -> List[dict]:
    rows = []
    for cid, c in checks.items():
        if not isinstance(c, dict):
            continue
        lims = limit_values(cid, "", c, values)
        rows.append(dict(check=cid, part="", state=c.get("state"), kind=state_kind(c.get("state")),
                         measured=_measured_of(c, lims), limit=limit_text(cid, "", c, values),
                         reason=str(c.get("reason") or ""), limit_values=lims, **_raw_of(c)))
        for part, sub in c.items():
            if isinstance(sub, dict) and "state" in sub:
                lims = limit_values(cid, part, sub, values)
                rows.append(dict(check=cid, part=part, state=sub.get("state"), kind=state_kind(sub.get("state")),
                                 measured=_measured_of(sub, lims), limit=limit_text(cid, part, sub, values),
                                 reason=str(sub.get("reason") or ""), limit_values=lims, **_raw_of(sub)))
    return rows


def _rows_from_list_checks(checks: list) -> List[dict]:
    """SENSOR_ADAPTERS.md 3.4 form: [{id, sensor, method, reference, measured, limit, unit, pass, note}]."""
    rows = []
    for c in checks:
        p = c.get("pass")
        state = "PASS" if p is True else "FAIL" if p is False else "NOT JUDGED"
        unit = f" {c['unit']}" if c.get("unit") else ""
        rows.append(dict(check=str(c.get("id")) + (f":{c['sensor']}" if c.get("sensor") else ""), part="",
                         state=state, kind=state_kind(state),
                         measured=fmt_measured(c.get("measured"), limits=_limit_numbers(c.get("limit"))) + unit,
                         limit=fmt_measured(c.get("limit")) + unit, reason=str(c.get("note") or ""),
                         method=c.get("method"), reference=c.get("reference")))
    return rows


def p2_rows(checks) -> List[dict]:
    """CAL-P2 per-target report (estimators/lidar.screen_matids: {targets: {name: {dominant_matid, share, expected,
    ok}}, session_ok}) for every lidar whose check carries one. Empty while CAL-P2 is NOT JUDGED (estimate.py:232)."""
    out = []
    if not isinstance(checks, dict):
        return out
    for cid, c in checks.items():
        p2 = c.get("P2") if isinstance(c, dict) else None
        if not (isinstance(p2, dict) and isinstance(p2.get("targets"), dict)):
            continue
        for name, t in p2["targets"].items():
            ok = t.get("ok")
            # P10 (brand pass part B): the room runner writes dominant_share / expected_id and no "ok" (real result.json
            # files of 2026-12-22/23); screen_matids writes share / expected / ok. Both are read; no verdict is made up:
            # without "ok" the cell shows what the runner wrote (its P2 state), never "None".
            share = t.get("share", t.get("dominant_share"))
            expected = t.get("expected", t.get("expected_id"))
            # Review of d67aa96 (item 4): the per-target verdict the runner does write is would_exclude; it is shown
            # (and coloured) on its own row. The check-level P2 state is not a per-target verdict: it is drawn once
            # above the table (p2_states), never on every target row.
            state = str(p2.get("state") or "")
            kind = "pass" if ok is True else "fail" if ok is False else "other"
            if "ok" in t:
                ok_text = str(t["ok"])
            elif t.get("would_exclude") is True:
                ok_text = "would be excluded"
                kind = "not_judged" if ("not judged" in state or "rehearsal" in state) else "fail"
            elif t.get("would_exclude") is False:
                ok_text = "not excluded"
            else:
                ok_text = "not written by the runner"
            reason = t.get("reason") or t.get("label") or ""
            out.append(dict(check=cid, target=name, dominant_matid=t.get("dominant_matid"), share=share,
                            expected=expected, ok=ok, ok_text=ok_text, reason=reason, kind=kind, state=state,
                            session_ok=p2.get("session_ok")))
    return out


def p2_states(rows) -> List[Tuple[str, str]]:
    """(check, its P2 state) once per check of the P2 table (review of d67aa96, item 4), in table order."""
    seen, out = set(), []
    for r in rows:
        if r["check"] not in seen and r.get("state"):
            seen.add(r["check"])
            out.append((r["check"], r["state"]))
    return out


ANGLE_BASIS_RESULT = ("angle = the whole deck turn from the first to the last sample, braking included (result.json "
                      "turntable.turn_angle_deg), not the angle at which the stop was seen")
ANGLE_BASIS_PROGRESS = "angle = the last deck angle the runner reported (progress.json); result.json has none"


def result_table(result: Optional[dict], values: Dict[str, dict], last_progress: Optional[dict] = None) -> dict:
    """Everything the result screen shows, from result.json. Rehearsal: "rehearsal, not judged" and no verdict. A STOP is
    never PASS or FAIL (HANDOVER_C_TO_S.md section 1): "Stopped by you at N deg" and the measured stop time."""
    if result is None:
        return dict(title="no result.json", kind="other", verdict=None, lines=[], rows=[], p2=[])
    status = result.get("status")
    rehearsal = result.get("judged") is False
    crashed = result.get("crashed") is True                 # crash rule (user decision 2026-12-19): never judged
    lines = []
    if result.get("schema") not in (RUNNER_SCHEMA, SPEC_SCHEMA):
        lines.append((f"unknown result schema {result.get('schema')!r}: shown as read", "warn"))
    tt = result.get("turntable") or {}
    if crashed:
        title, kind = f"{str(status).capitalize()} - NVIDIA crash, not judged", "not_judged"
        lines.append((result.get("verdict_note") or "NVIDIA crash in this session: not judged", "warn"))
        lines += [(f"Kit log {ln}", "muted") for ln in (result.get("crash_lines") or [])]
    elif status == "stopped":
        # Title wording: HANDOVER_C_TO_S.md section 1. What N is, said in a line below (review 2026-12-17): the
        # runner's turn_angle_deg is the whole deck turn, first to last sample, braking included
        # (estimators/turntable.py turn_angle), not the angle at which the stop was seen.
        ang, basis = tt.get("turn_angle_deg"), ANGLE_BASIS_RESULT
        if ang is None and last_progress:
            ang, basis = last_progress.get("angle_deg"), ANGLE_BASIS_PROGRESS
        title = "Stopped by you" + (f" at {ang:.1f} deg" if isinstance(ang, (int, float)) else "")
        if isinstance(ang, (int, float)):
            lines.append((basis, "muted"))
        kind = "stopped"
        stop_s = tt.get("stop_s")
        lines.append(("Deck at rest " + (f"{stop_s:.2f} s (simulated) after the stop was seen" if
                                         isinstance(stop_s, (int, float)) else "time: not measured"), "body"))
        lines.append(("No verdict: a stopped run is never PASS or FAIL", "body"))
    elif status == "finished" and rehearsal:
        title, kind = "Finished - rehearsal, not judged", "rehearsal"
    elif status == "finished":
        v = result.get("verdict")
        title, kind = f"Finished - {v}", state_kind(v)
    elif status in ("passed", "failed"):                                # SENSOR_ADAPTERS.md 3.4 form
        title, kind = f"Finished - {status.upper()}", "pass" if status == "passed" else "fail"
    else:
        title, kind = f"{str(status).capitalize()}: {result.get('reason') or 'no reason given'}", "fail"
    if rehearsal and not crashed:
        lines.append((f"Rehearsal ({result.get('purpose') or 'not judged'}): {result.get('verdict_note') or 'rehearsal, not judged'}",
                      "rehearsal"))
    if status != "stopped" and result.get("reason") and status == "finished":
        lines.append((f"Reason: {result['reason']}", "body"))
    rules = result.get("rules") or {}
    if result.get("rules_revision"):
        lines.append((f"Rules: {result['rules_revision']}", "muted"))
    if rules.get("path"):
        lines.append((f"Rules file: {rules['path']} sha256 {str(rules.get('sha256'))[:12]}", "muted"))
    checks = result.get("checks")
    if isinstance(checks, list):
        rows = _rows_from_list_checks(checks)
    elif isinstance(checks, dict):
        rows = _rows_from_dict_checks(checks, values)
    else:
        rows = []
    nj = result.get("not_judged")
    if isinstance(nj, dict):
        for sid, reason in nj.items():
            rows.append(dict(check=str(sid), part="", state="NOT JUDGED", kind="not_judged", measured="", limit="",
                             reason=str(reason)))
    return dict(title=title, kind=kind, verdict=None if (rehearsal or status != "finished") else result.get("verdict"),
                lines=lines, rows=rows, p2=p2_rows(checks))


# ---------------------------------------------------------------------------------------------- Studio log
def log_lines(events: List[dict]) -> List[str]:
    """JSON lines for <run_dir>/studio_calibration.jsonl (wall time as UTC text and as seconds)."""
    out = []
    for e in events:
        d = dict(e, wall_utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(e["wall"])))
        out.append(json.dumps(d, sort_keys=True))
    return out


# ---------------------------------------------------------------------------------------------- after a restart (Q18)
RUN_FOLDER = re.compile(r"^\d{8}T\d{6}_")                 # calibration_view: <UTC %Y%m%dT%H%M%S>_<rig name>


def last_run_end(cal_dir, values: Dict[str, dict], log_name: str, snapshot) -> Optional[dict]:
    """Q18 (owner: "A frozen run must still be ended, with a clear message, also when the app was closed in the
    meantime"): when the app opens again, how the newest run folder in `cal_dir` ended, as the screen showed it at the
    run's end (calibration_view._monitor: the same monitor and result table, so the same words). The exit code, and an
    end by P3, come from the Studio's own log of the run (`log_name`) when the Studio saw the end; else not known.
    None (nothing changes): no run folder; the newest has no Studio log (its runner never started: the Studio writes
    the log as soon as the runner started); or `snapshot()` (core/active_runs) failed or lists a process of that run
    (a run still going on); `snapshot` is read only when such a run folder exists."""
    from . import active_runs as AR
    d = Path(cal_dir)
    runs = sorted(p for p in d.iterdir() if RUN_FOLDER.match(p.name) and p.is_dir()) if d.is_dir() else []
    if not runs:
        return None
    run = runs[-1]
    if not (run / log_name).is_file():                     # a failed start: nothing to show (as before)
        return None
    snap = snapshot()
    if snap.get("error") or AR.writers_of(run, snap):
        return None
    end = {}
    try:
        for line in (run / log_name).read_text().splitlines():
            e = json.loads(line) if line.strip() else None
            end = e if isinstance(e, dict) and e.get("event") == "exit" else end
    except (OSError, ValueError):
        pass
    now = time.time()
    mon = CalibrationMonitor(now, str(run))
    if end.get("state") == "terminated":
        mon.terminated_wall = now
    out = mon.tick(now, False, end.get("exit_code"), read_json(run / "progress.json"), read_json(run / "result.json"))
    return dict(out, run_dir=str(run), table=result_table(mon.result, values, mon.progress))
