"""One set of result words for Drive and Recordings (brand pass part B, problems P1-P3, P12, P13; user 2026-12-24:
display-only logic fixes approved). Pure python: both UIs (classic and redesign) draw these texts.

The status CODES stay as they are everywhere else (core/recordings_core.run_status: PASS / FAIL / STOPPED / PREVIEW /
INCOMPLETE / ABORTED / ERROR / the summary's own status; saved files are never changed). Only what a label shows goes
through ``status_word``. Table: PARTB_B2_TABLE_2026-12-24.md, "Status words (one set for Drive and Recordings)".
A failed or stopped run never reads "Completed", and a stopped run is never drawn in the good colour.
"""
from __future__ import annotations

import builtins
import errno
import json
import os
import re
from typing import Optional, Tuple

# code -> (word on the chip / list, chip kind: ok / warning / error / info = neutral)
STATUS_WORDS = {
    "PASS": ("Completed", "ok"),
    "STOPPED": ("Stopped early", "warning"),
    "FAIL": ("Checks failed", "error"),
    "PREVIEW": ("Preview", "warning"),
    "INCOMPLETE": ("Unfinished", "info"),             # never green: still being written, or the process died
    "ABORTED": ("Ended: hung", "error"),
    "ERROR": ("Ended with an error", "error"),
}
UNKNOWN_WORD = "Result unknown"                       # summary.json has no status (run_status gives "?")


def status_word(code) -> str:
    """The word shown for a run status code. A code this table does not know (an older recording's own status) is shown
    as written; no status at all is "Result unknown"."""
    if code in STATUS_WORDS:
        return STATUS_WORDS[code][0]
    return UNKNOWN_WORD if code in (None, "", "?") else str(code)


def status_kind(code) -> str:
    """Chip kind of a status code: ok only for PASS (Completed); unknown codes are neutral ("info")."""
    return STATUS_WORDS.get(code, (None, "info"))[1]


def status_search_text(code) -> str:
    """What the run-list filter matches for a status: the old code ("pass", "stopped") and the shown word."""
    return f"{code} {status_word(code)}"


def check_word(passed) -> str:
    """A check row's word: Passed / Failed (was PASS / FAIL; same colours)."""
    return "Passed" if passed else "Failed"


# ------------------------------------------------------------------------------------------------ Drive's heading
COMPLETED = "Completed - all checks passed"
COMPLETED_LIDAR_OVER = "Completed - drive checks passed, lidar scan quality over the limit"   # B.a (user 2026-12-25)
STOPPED_OK = "Stopped early - route not finished; the checks cover only the part driven"
STOPPED_FAILED = "Stopped early - and a check failed"
CHECKS_FAILED = "Checks failed"
HUNG = "Ended: hung - the simulation stopped making progress and was ended automatically"
# B-1 (2026-12-27): a drive the app started whose start-up did not finish within its limit (Q18: 30 minutes; the
# supervisor's watchdog.json gives startup_limit_s). Not "stopped making progress": a slow start-up and a frozen one
# cannot be told apart, so the sentence says what happened.
HUNG_STARTUP = "Ended: hung - the simulation did not finish starting within {m} minutes and was ended automatically"


def startup_limit_minutes(watchdog) -> Optional[str]:
    """The minutes of the start-up limit that ended a drive (watchdog.json of mybots_runtime.supervise: B-1), as
    written in the words ("30"); None for any other end."""
    v = watchdog.get("startup_limit_s") if isinstance(watchdog, dict) else None
    if isinstance(v, bool) or not isinstance(v, (int, float)) or not v > 0:
        return None
    return f"{v / 60:g}"
ENDED_WITH_ERROR = "Ended with an error"
UNFINISHED = "Unfinished - the simulation ended before writing its result"
NOT_STARTED = "Run not started"
PREVIEW_ENDED = "Preview drive ended - no sensor data (the checks below cover the drive only)"


def drive_heading(run: dict, snapshot: Optional[dict]) -> Tuple[str, str]:
    """(text, tone) of Drive's result line for a run that is not a refused click and not a keyboard preview drive.
    tone: "ok" / "warning" / "error". `run`: AppState.run; `snapshot`: the run controller's last read of the run folder
    (core/drive_core.read_run: summary, watchdog, error)."""
    snap = snapshot or {}
    s = snap.get("summary") or {}
    if (run.get("state") == "finished" and s and run.get("mode") == "preview" and s.get("status") == "PASS"
            and not s.get("stopped_by_user")):        # review nit: as Recordings' Preview; only a passed preview drive
        return PREVIEW_ENDED, "warning"               # (short check 2026-12-24: a failed or stopped one keeps its tone)
    if run.get("state") == "finished" and s:
        status = s.get("status")
        if s.get("stopped_by_user") and status in ("PASS", "FAIL"):   # Stop drops the route-end check (run_route.py)
            return (STOPPED_OK, "warning") if status == "PASS" else (STOPPED_FAILED, "error")
        if status == "PASS":
            if lidar_over_limit(s.get("rtx_anomalies"), run.get("run_dir")):   # B.a: never "all checks passed"
                return COMPLETED_LIDAR_OVER, "warning"
            return COMPLETED, "ok"
        if status == "FAIL":
            return CHECKS_FAILED, "error"
        return UNKNOWN_WORD, "error"
    if snap.get("watchdog"):
        m = startup_limit_minutes(snap["watchdog"])
        return (HUNG_STARTUP.format(m=m) if m else HUNG), "error"
    if not run.get("run_dir") and run.get("error"):    # refused before a run folder was made (Re-run inputs missing)
        return NOT_STARTED, "error"
    if snap.get("error") or run.get("error"):
        return ENDED_WITH_ERROR, "error"
    return UNFINISHED, "error"


def drive_time_line(s: dict, run: dict) -> str:
    """Drive's "route - time - speed" line (P13, D25). The speed is the runtime's simulated time over the runtime's
    own driving time (summary wall_s); the app's total time from the click (run wall_s) includes Isaac start-up, so
    the two are labelled separately and never divided into each other (decision 15 (a): show both and say so)."""
    drive_s = s.get("wall_s")
    total = run.get("wall_s")
    sim = s.get("sim_s")
    head = f"{route_label(s.get('route'))} - " + (f"{float(sim):.1f} s simulated" if sim is not None else "simulated time not available")
    if drive_s is not None:
        head += f" in {float(drive_s):.0f} s of driving"
    head += f" - {speed_text(s.get('realtime_factor'))}"
    if total is not None:
        head += f" (total time {float(total):.0f} s, including start-up)"
    return head + (" - stopped early" if s.get("stopped_by_user") else "")


def drive_time_raw(s: dict, run: dict) -> str:
    """Developer mode: the raw values of the line above."""
    return (f"{s.get('route')}: sim_s {s.get('sim_s')}, wall_s {s.get('wall_s')} (runtime), realtime_factor "
            f"{s.get('realtime_factor')}, app wall_s {run.get('wall_s')}")


def rec_time_line(s: dict) -> str:
    """Recordings' "route - time - speed - mode" line (REC29)."""
    sim = s.get("sim_s")
    return (f"{route_label(s.get('route'))} - " + (f"{float(sim):.1f} s simulated" if sim is not None else
                                                     "simulated time not available")
            + f" - {speed_text(s.get('realtime_factor'))} - " + ("stopped early" if s.get("stopped_by_user") else mode_word(s)))


def _lidar_limits():
    """The runtime's own limits (never a new number): very few points (severely thinned) at most SEVERE_MAX_SHARE of
    the scans (R5h-limits, 3 %), incomplete scans at most skipped_limit(scans) (R5b-incomplete)."""
    from mybots_runtime.sensors import lidar_quality as Q
    return Q.SEVERE_MAX_SHARE, Q.skipped_limit


# P2 (docs/CRITERION_PROPOSALS.md, APPROVED 2026-11-22): at most 0.5 % collapsed scans per run. The approved number as
# the route test uses it (tests/sim/test_m4_route.py LIDAR_COLLAPSED_MAX: collapsed <= 0.005 x the run's scans); cited
# here for the display, never a new limit (the runtime has no constant for it).
COLLAPSED_MAX_SHARE = 0.005


def lidar_over_parts(a: dict, meta_anomalies: Optional[dict] = None) -> dict:
    """Review fix A1 (2026-12-25): which parts of one lidar stream's scan quality are over their APPROVED limits.
    `a`: the counts of the summary / manifest (rtx_anomalies[sid]); `meta_anomalies`: the stream's own verdicts
    (stream_anomalies: meta.json, else the manifest's stream entry). One place for the lidar line's "over the limit"
    words and for the result heading (lidar_over_limit), so the two always agree:
      collapsed  - collapsed scans over P2's share (COLLAPSED_MAX_SHARE of the scans);
      skipped    - isolated skipped scans over lidar_quality.skipped_limit(expected scans) (P3 / P7);
      bad_gaps   - any bad gap (two or more scans in a row missing: always fails, P3);
                   skipped or bad_gaps is exactly ``not lidar_quality.skips_ok(skipped, expected, bad gaps)``;
      severely_thinned - very few points over SEVERE_MAX_SHARE of the scans, or the stream's own verdict
                   (severely_thinned_ok false: it also applies "no three in a row", R5h-limits);
      incomplete - incomplete scans over skipped_limit(scans), or the stream's own verdict (incomplete_ok false: no two
                   adjacent, R5b-incomplete).
    A non-zero count within its limit (e.g. 1 skipped scan of 124, 1 collapsed scan of 400) is not over the limit."""
    from mybots_runtime.sensors import lidar_quality as Q
    share_max, inc_limit = _lidar_limits()
    meta = meta_anomalies or {}
    scans = int(a.get("scans") or 0)
    skipped = int(a.get("skipped") or 0)
    gaps = a.get("bad_gaps", 0)
    gaps = len(gaps) if isinstance(gaps, list) else int(gaps or 0)
    expected = int(a.get("expected_scans") or 0) or scans + skipped
    sev = int(a.get("severely_thinned") or 0)
    inc = int(a.get("incomplete") or 0)
    return dict(collapsed=int(a.get("collapsed") or 0) > COLLAPSED_MAX_SHARE * scans,
                skipped=skipped > Q.skipped_limit(expected),
                bad_gaps=gaps > 0,
                severely_thinned=sev > share_max * scans or meta.get("severely_thinned_ok") is False,
                incomplete=inc > inc_limit(scans) or meta.get("incomplete_ok") is False)


def _share_pct(n: int, scans: int, share_max: float, bad: bool) -> str:
    """The very-thin share with one decimal; a share over the limit gets more decimals until it no longer prints at or
    under the limit (review of d67aa96, nit: 11 of 362 = 3.04 % printed "3.0 %" next to "limit 3 %, over the limit")."""
    val, lim = 100.0 * n / scans, share_max * 100
    d = 1
    while bad and d < 6 and round(val, d) <= lim:
        d += 1
    return f"{val:.{d}f}"


OVER_LIMIT = "over the limit"


def lidar_line(sid: str, a: dict, meta_anomalies: Optional[dict] = None) -> Tuple[str, bool]:
    """(text, warn) of one lidar stream's scan counts, for Drive and Recordings (P2, P3). `a`: the counts of the
    summary / manifest (rtx_anomalies[sid]); `meta_anomalies`: the stream's own verdicts (stream_anomalies). Every part
    over its approved limit says "over the limit" (lidar_over_parts; review fix A1: also collapsed scans over P2's
    share, skipped scans over the skip limit and missing sections). warn (the warning colour of the line, as before):
    any collapsed, skipped or bad-gap count, or a part over its limit."""
    share_max, _inc_limit = _lidar_limits()
    over = lidar_over_parts(a, meta_anomalies)
    scans = int(a.get("scans") or 0)
    sev = int(a.get("severely_thinned") or 0)
    inc = int(a.get("incomplete") or 0)
    gaps = a.get("bad_gaps", 0)
    gaps = len(gaps) if isinstance(gaps, list) else int(gaps or 0)
    share = f"{_share_pct(sev, scans, share_max, over['severely_thinned'])} %" if scans else "no scans"
    text = (f"{sid}: {a.get('scans')} of {a.get('expected_scans', '?')} scans - collapsed {a.get('collapsed', 0)}"
            + (f" ({OVER_LIMIT})" if over["collapsed"] else "")
            + f", skipped {a.get('skipped', 0)}" + (f" ({OVER_LIMIT})" if over["skipped"] else "")
            + f", thinned {a.get('thinned', 0)}. "
            f"Very few points: {sev} ({share} of scans; limit {share_max * 100:g} %)"
            + (f", {OVER_LIMIT}" if over["severely_thinned"] else "")
            + f". Incomplete scan: {inc}" + (f", {OVER_LIMIT}" if over["incomplete"] else "")
            + f". Missing section: {gaps}" + (f", {OVER_LIMIT}" if over["bad_gaps"] else "") + ".")
    bad = bool(a.get("collapsed", 0) or a.get("skipped", 0) or gaps)
    return text, bool(bad or any(over.values()))


def lidar_over_limit(anomalies: Optional[dict], run_dir=None) -> bool:
    """Display fix B.a (user-approved 2026-12-25): whether any lidar stream's scan quality is over its limit. A passed
    run with such a lidar is not called "all checks passed". Review fix A1 (2026-12-25): decided ONLY from the approved
    limits, by the same lidar_over_parts as the lidar line's own "over the limit" words (the line and the heading
    always agree); a non-zero count within its limit (1 skipped scan of 124, 1 collapsed scan of 400) keeps "all checks
    passed" (the line's warning colour for such a count stays). Review fix A2: the stream's verdicts come from
    meta.json, else from the run's manifest.json (Record off deletes sensors/). The checks, the limits, the run status
    and the saved files are unchanged."""
    return any(any(lidar_over_parts(a or {}, stream_anomalies(run_dir, sid)).values())
               for sid, a in (anomalies or {}).items())


def lidar_warning(code, lidar_over) -> bool:
    """B.a: a passed run (status code PASS) whose lidar scan quality is over the limit (recordings_core.lidar_over):
    Recordings draws its status in the warning colour and says COMPLETED_LIDAR_OVER. The status code is unchanged."""
    return code == "PASS" and bool(lidar_over)


def stream_anomalies(run_dir, sid):
    """The stream's own anomaly verdicts (severely_thinned_ok, incomplete_ok: they also apply the runtime's "three in a
    row" / "two adjacent incomplete" rules): its meta.json "anomalies" (review of d67aa96, item 3: Drive read only the
    summary counts, Recordings read these too). Review fix A2 (2026-12-25): when meta.json is missing or unreadable
    (Record off: Drive deletes sensors/ after the run), the same verdicts from the run's manifest.json
    "streams".<sid>."anomalies" (written by the runtime with the stream's meta.json, kept with the run). None when
    neither is there. Read only."""
    import json
    from pathlib import Path
    if not run_dir:
        return None
    try:
        return (json.loads((Path(run_dir) / "sensors" / sid / "meta.json").read_text()) or {}).get("anomalies")
    except (OSError, ValueError, AttributeError, RecursionError):     # bug 67: nested too deeply = damaged
        pass
    try:
        streams = (json.loads((Path(run_dir) / "manifest.json").read_text()) or {}).get("streams") or {}
        return (streams.get(sid) or {}).get("anomalies")
    except (OSError, ValueError, AttributeError, RecursionError):
        return None


# ------------------------------------------------------------------------------------------------ GPU box (P11, P12, B1)
GPU_BOX_HEAD = "! Other GPU-heavy / Isaac / Kit processes were running when this recording started"   # Developer mode
OWN_WATCHDOG = "OpenRobotaxi's own run watchdog (mybots_runtime.supervise, no GPU memory)"            # Developer mode
GPU_LIMITATION = "A busy GPU makes lidar scan problems more likely."    # KL-OUT: the limits document does not ship


def developer(state) -> bool:
    """Developer mode (the top bar's box, AppState.developer): the internal details (raw names, paths, commands,
    process lists, JSON) are shown only then. Both UIs ask this one function."""
    return bool(getattr(state, "developer", False))


def gpu_box_text(at_start: dict) -> str:
    """The raw process list of the GPU box (Developer mode): the heavy GPU processes by name, else the Isaac / Kit
    processes, each named. On older recordings the only entry is often the app's own watchdog (``python3 -m
    mybots_runtime.supervise``, which newer runtimes leave out: R/gpu_env.is_studio_supervisor); it is named as such."""
    heavy = at_start.get("heavy") or []
    if heavy:
        return "; ".join(f"{p.get('name') or p.get('cmd', '')[:40]} ({p.get('mem_mib', '?')} MiB)" for p in heavy)
    from mybots_runtime.gpu_env import is_studio_supervisor
    kit = at_start.get("other_isaac_kit_processes") or []
    own = OWN_WATCHDOG if not newer_runtime(at_start) else OTHER_WATCHDOG
    names = [own if is_studio_supervisor(str(k.get("cmd", ""))) else (k.get("name") or str(k.get("cmd", ""))[:40])
             for k in kit]
    return f"{len(kit)} Isaac/Kit process(es)" + (": " + "; ".join(names) if names else "")


OTHER_WATCHDOG = "another OpenRobotaxi run watchdog (mybots_runtime.supervise)"                     # Developer mode


def newer_runtime(at_start: dict) -> bool:
    """A recording of a runtime that already leaves the app's own watchdog out (R/gpu_env.classify records it as
    studio_monitor.supervisor). On such a recording a supervise entry that is still listed is NOT this app's own
    watchdog but another app's (review of d67aa96, item 2)."""
    mon = at_start.get("studio_monitor")
    return isinstance(mon, dict) and "supervisor" in mon


def _gib(mib) -> str:
    return f"{float(mib) / 1024:.1f} GiB"


def only_own_watchdog(at_start: dict) -> bool:
    """B1 (user 2026-12-24): the saved check found nothing but the app itself. True only when: no heavy GPU process;
    every Isaac / Kit entry is the app's own watchdog (R/gpu_env.is_studio_supervisor, the exact
    ``python3 -m mybots_runtime.supervise`` command) holding no GPU memory; and the app was recorded as its own 10 Hz
    run monitor that does not warn (studio_monitor warns false). Any other case is a real warning."""
    from mybots_runtime.gpu_env import is_studio_supervisor
    if at_start.get("heavy") or newer_runtime(at_start):
        return False
    mon = at_start.get("studio_monitor")
    if not isinstance(mon, dict) or mon.get("warns") is not False or not str(mon.get("label", "")).startswith("Studio monitor"):
        return False
    gpu_pids = {p.get("pid") for p in at_start.get("other_gpu_processes") or []}
    kit = at_start.get("other_isaac_kit_processes") or []
    return all(is_studio_supervisor(str(k.get("cmd", ""))) and not k.get("mem_mib") and k.get("pid") not in gpu_pids
               for k in kit)


def certainly_own_watchdog(k: dict, newer: bool, gpu_pids=()) -> bool:
    """Last fixes 2026-12-25 (B row 16, REC44): an Isaac / Kit entry of the saved check that is certainly the app's own
    run watchdog: the exact ``python3 -m mybots_runtime.supervise`` command (R/gpu_env.is_studio_supervisor), on an
    older recording (a newer runtime leaves the app's own watchdog out, so a listed one is another app's), holding no
    GPU memory and not in the GPU process list. Any other or uncertain entry is not."""
    from mybots_runtime.gpu_env import is_studio_supervisor
    return (not newer and is_studio_supervisor(str(k.get("cmd", ""))) and not k.get("mem_mib")
            and k.get("pid") is not None and k.get("pid") not in set(gpu_pids))


def _program(p: dict, newer: bool = False) -> str:
    """A plain name of a process of the saved check: Isaac Sim for a Kit process, else the program's file name. A
    supervise entry is the app's own watchdog on an older recording, another app's on a newer one (`newer`)."""
    from mybots_runtime.gpu_env import is_studio_supervisor
    cmd, name = str(p.get("cmd", "")), str(p.get("name") or "")
    if is_studio_supervisor(cmd):
        return "another OpenRobotaxi run watchdog" if newer else "OpenRobotaxi's own run watchdog"
    if "/kit/kit" in cmd or "/kit/kit" in name or "isaac" in (cmd + name).lower() or name.rstrip("/").endswith("kit"):
        return "Isaac Sim"
    base = (name or cmd.split(" ")[0]).rstrip("/").split("/")[-1]
    return base or "a program"


GPU_ONLY_OWN_HEAD = "! The GPU check warned when this recording started"
GPU_ONLY_OWN_TEXT = ("It named no other program: the only process it listed belongs to OpenRobotaxi itself and held "
                     "no GPU memory (the full list is shown in Developer mode). The check warned all the same. This can "
                     "cause missing or very sparse lidar scans.")


def gpu_only_own_text(n: int) -> str:
    """Review fix M4 (2026-12-25, round 3): the text under GPU_ONLY_OWN_HEAD. One hidden entry: GPU_ONLY_OWN_TEXT; two
    or more (all certainly the app's own watchdog): the same sentence in the plural."""
    if n <= 1:
        return GPU_ONLY_OWN_TEXT
    return (f"It named no other program: the {n} processes it listed belong to OpenRobotaxi itself and held no GPU "
            "memory (the full list is shown in Developer mode). The check warned all the same. This can cause missing "
            "or very sparse lidar scans.")


def gpu_note(at_start: dict, dev: bool = False):
    """What the Recordings screen shows for the GPU check saved when the recording started (manifest
    gpu_environment.at_start), or None when the check did not warn. Returns (kind, lines): kind "info" (a calm line,
    B1: only the app itself was there) or "warning" (the yellow box, every other case); lines are (text, role) with
    role head / text / dim. The raw process list goes to Developer mode (`dev`)."""
    if not at_start or not at_start.get("warning"):
        return None
    raw = [(GPU_BOX_HEAD, "dim"), (gpu_box_text(at_start), "dim")] if dev else []
    if only_own_watchdog(at_start):
        mon = at_start["studio_monitor"]
        mem = f" ({_gib(mon['mem_mib'])} of GPU memory)" if isinstance(mon.get("mem_mib"), (int, float)) else ""
        return "info", [("No other program was using the GPU when this recording started. OpenRobotaxi itself was "
                         f"running in its 10 Hz monitor mode{mem}.", "text")] + raw
    heavy = at_start.get("heavy") or []
    heavy_pids = {p.get("pid") for p in heavy}
    newer = newer_runtime(at_start)
    parts = [f"{_program(p, newer)}, {_gib(p['mem_mib'])}" if isinstance(p.get("mem_mib"), (int, float)) else
             _program(p, newer) for p in heavy]
    kit = [k for k in at_start.get("other_isaac_kit_processes") or []
           if k.get("pid") not in heavy_pids or k.get("pid") is None]
    parts += [f"{_program(k, newer)}, no GPU memory" for k in kit]
    hidden = 0
    if not dev:
        # last fixes 2026-12-25 (B row 16, REC44): an entry that is certainly the app's own watchdog is listed in
        # Developer mode only (Developer mode keeps the full list and count). Review fix M4 (2026-12-25): the normal
        # screen's head counts only the programs it names; every other entry stays named
        gpu_pids = {p.get("pid") for p in at_start.get("other_gpu_processes") or []} | heavy_pids
        before = len(parts)
        parts = parts[:len(heavy)] + [f"{_program(k, newer)}, no GPU memory" for k in kit
                                      if not certainly_own_watchdog(k, newer, gpu_pids)]
        hidden = before - len(parts)
    n = len(parts)
    if hidden and not parts:
        # M4: the only entry was certainly the app's own watchdog: the warning stays (the saved check warned), but no
        # program is named and the user is not told to close one
        return "warning", [(GPU_ONLY_OWN_HEAD, "head"), (gpu_only_own_text(hidden), "text"), (GPU_LIMITATION, "dim")] + raw
    head = ("! Another program was using the GPU when this recording started" if n <= 1 else
            f"! {n} other programs were using the GPU when this recording started")
    body = ((f"({'; '.join(parts)}). " if parts else "") +
            "This can cause missing or very sparse lidar scans. For clean data, close " + ("it" if n <= 1 else "them")
            + " and record again.")
    return "warning", [(head, "head"), (body, "text"), (GPU_LIMITATION, "dim")] + raw


# ------------------------------------------------------------------------------------------------ dates (P7)
def run_list_date(r: dict) -> str:
    """The run list's date, labelled UTC: the folder name's stamp (Drive names it in UTC, time.gmtime), else the
    recording's created_utc. Trash times stay local time and say so (TRASHED_LOCAL)."""
    import re
    n = str(r.get("name") or "")
    if re.match(r"^\d{8}T\d{4}", n):
        return f"{n[:4]}-{n[4:6]}-{n[6:8]} {n[9:11]}:{n[11:13]} UTC"
    c = str(r.get("created") or "")
    return (c[:16].replace("T", " ") + " UTC") if re.match(r"^\d{4}-\d\d-\d\dT\d\d:\d\d", c) else n


def trashed_text(size_text: str, trashed: str) -> str:
    return f"{size_text} - trashed {trashed} (local time)"


# ------------------------------------------------------------------------------------------------ Re-run (P4, P17)
RERUN_NOTE = ("Re-run uses this recording's own copy of the rig, its route and time of day, with the campus and vehicle "
              "installed now (this recording: campus {campus}, vehicle {vehicle}). A preview drive is re-run as a preview "
              "drive with its own driver; any other recording is re-run with the route follower")
RERUN_RECORD = {True: ", and its sensor data is recorded.",
                False: ". Record sensor data is off on the Drive screen, so the re-run's sensor data is deleted after it ends."}


def rerun_note(campus, vehicle, record) -> str:
    """REC52 / P17: what a Re-run drives, and (review of d67aa96, nit) whether its sensor data is kept: Drive's "Record
    sensor data" box applies to a re-run too (drive_view: record=dv["record"])."""
    return RERUN_NOTE.format(campus=campus, vehicle=vehicle) + RERUN_RECORD[bool(record)]


def rerun_missing_text(missing) -> str:
    """The refusal when a run lacks inputs (core/recordings_core.rerun_args "missing", unchanged): one sentence."""
    phrases = []
    for m in missing:
        m = str(m)
        if m == "the run's rig copy (rig.json)":
            phrases.append("no copy of its rig")             # brand pass B2 (REC53): no file name
        elif m.startswith("the "):
            phrases.append("no " + m[len("the "):])
        else:
            phrases.append("no " + m)
    return "cannot re-run with the same inputs: this recording has " + " and ".join(phrases)


# ================================================================================ brand pass B2: Drive and Recordings
# The wording of Drive (tab 5), Recordings (tab 6) and the shared bars (user decisions 2026-12-24, display only; the
# table PARTB_B2_TABLE_2026-12-24.md rows D*, REC*, SH*; the choices PARTB_DECISIONS_TAKEN_2026-12-24.md). Numbers and
# units stay exact; a failed value is never rounded onto or under its limit; nothing that is a problem changes colour.
# The internal details (raw keys, JSON, file names, hashes, commands) are shown when Developer mode is on.

def _num(v, d: int = 2, limit=None, failed: bool = False, over: bool = True) -> str:
    """`v` with `d` decimals; a failed value gets more decimals while it would print at or inside its limit (D28)."""
    if v is None:
        return "not recorded"
    v = float(v)
    if failed and limit is not None:
        lim = float(limit)
        while d < 6 and ((round(v, d) <= lim) if over else (round(v, d) >= lim)):
            d += 1
    return f"{v:.{d}f}"


def _lim(v) -> str:
    return f"{float(v):g}"


ROUTE_LABELS = {          # D5 / D14 (user 2026-12-24): a plain label for the campus route ids, on screen only
    "garage_exit_short": "Garage exit (short)",
    "garage_hall_loop": "Garage hall loop",
    "garage_j1_loop": "Garage J1 loop",
}
_DESC_DROP = re.compile(r"\s*\(smoke test\)|\s*First-goal route\.")


def route_label(route_id) -> str:
    """The route's plain label (the id itself when the campus has a route this table does not know)."""
    return ROUTE_LABELS.get(route_id, "not available yet" if not route_id else str(route_id))


def route_description(text) -> str:
    """The campus route description without "(smoke test)" and "First-goal route." (D14, on screen only)."""
    out = _DESC_DROP.sub("", str(text or "")).strip()
    return re.sub(r"\s+\.", ".", out)


def driver_word(driver) -> str:
    return "keyboard" if driver == "keyboard" else "route follower"


def check_text(key: str, c: dict) -> str:
    """One check of a run (D27-D31, REC35-REC40) in plain words, with its measured value and limit (summary.json
    checks: passed / measured / bounds, mybots_runtime/sim/run_route.py)."""
    m, b, ok = c.get("measured") or {}, c.get("bounds") or {}, bool(c.get("passed"))
    if key == "route_completed":
        tol = b.get("goal_tolerance_m", 1.0)
        d = _num(m.get("distance_to_end_m"), 2, tol, not ok)
        tail = f"car at {m.get('route_s_m')} m of the {m.get('route_length_m')} m route"
        if ok:
            return f"Reached the end of the route and stopped: {d} m from the end (limit {_lim(tol)} m); {tail}"
        return f"Did not finish at the end of the route: {d} m from the end (must be within {_lim(tol)} m and stopped); {tail}"
    if key == "max_lateral_error":
        lim = b.get("max_m")
        return f"Largest distance from the route: {_num(m.get('max_m'), 2, lim, not ok)} m" + \
            (f" (limit {_lim(lim)} m)" if lim is not None else "")
    if key == "max_speed_error":
        lim = b.get("max_mps")
        return f"Largest difference from the target speed: {_num(m.get('max_mps'), 2, lim, not ok)} m/s" + \
            (f" (limit {_lim(lim)} m/s)" if lim is not None else "")
    if key == "no_body_contact":
        n = len(m.get("contacts") or [])
        if not n:
            return "No collisions"
        return f"Collision: the car body touched something ({'10 or more' if n >= 10 else n} contact pair{'' if n == 1 else 's'})"
    if key == "estop_stop":
        if m.get("v0_mps") in (None, 0, 0.0) and m.get("at_route_s_m") is None:
            return "Emergency stop was never triggered (the route ended first)"
        if m.get("stop_distance_m") is None:
            return "Emergency stop: the car did not come to a stop"
        lim = b.get("max_distance_m")
        return (f"Emergency stop: stopped in {_num(m.get('stop_distance_m'), 2, lim, not ok)} m and "
                f"{_num(m.get('stop_time_s'))} s from {_num(m.get('v0_mps'))} m/s (allowed up to {_lim(lim)} m)")
    return f"{str(key).replace('_', ' ')}: {'passed' if ok else 'failed'}"


def check_raw(key: str, c: dict) -> str:
    """Developer mode: the check's key and its measured values as written by the runtime."""
    return f"{key}  {json.dumps(c.get('measured'))}"


def speed_text(rtf) -> str:
    if rtf is None:
        return "Speed: not available"
    if float(rtf) < 0.01:
        return "Speed: under 0.01x real time"
    return f"Speed: {float(rtf):.2f}x real time"


def mode_word(s: dict) -> str:
    return {"route": "route drive", "estop": "emergency-stop test", "keyboard": "keyboard drive"}.get(s.get("mode"), "drive")


# Bug 18 (fix round 2026-12-26): a start that failed with an error of the system ("<type>: [Errno N] <text>[: '<path>']")
# says its cause; the error itself is in Developer mode (Drive: below the line; Calibration: the status). Any other
# failure (an error of OpenRobotaxi itself) keeps the general text.
_START_OS_ERROR = re.compile(r"^(?P<type>\w+): \[Errno (?P<no>\d+)\] [^:]*(?:: (?P<q>['\"])(?P<path>.*?)(?P=q))?(?: -> .*)?$",
                             re.S)
_OS_ERRORS = frozenset(n for n, t in vars(builtins).items() if isinstance(t, type) and issubclass(t, OSError))
_PYTHON_PROGRAM = re.compile(r"python[\d.]*(?:\.sh)?")
DRIVE_PROGRAM = "the system python (python3)"           # drive_view.sys_python: the route needs the system's Lanelet2


def start_cause(error: str, program: str) -> Optional[str]:
    """Bug 18: why a run could not start, in plain words, from the error after "could not start: ", or None (not an
    error of the system: the general text stays). `program`: the python the run starts ("Isaac Sim's python" for the
    calibration, DRIVE_PROGRAM for a drive), named when the error is about it (its path ends in python3, python.sh ...)."""
    m = _START_OS_ERROR.match(str(error).strip())
    if not m or m["type"] not in _OS_ERRORS:
        return None
    no, path = int(m["no"]), m["path"]
    prog = path is not None and _PYTHON_PROGRAM.fullmatch(os.path.basename(path)) is not None
    if no == errno.ENOSPC:
        return "the disk is full"
    if no == errno.EDQUOT:
        return "the disk quota is used up"
    if no == errno.EROFS:
        return "the disk it writes to is read-only"
    if no in (errno.EACCES, errno.EPERM):
        return f"{program} could not be run (no permission)" if prog else \
            "a folder or file it writes is not writable (Developer mode shows which)"
    if no == errno.ENOENT and path is not None:
        return f"{program} was not found" if prog else \
            "a file or folder it needs was not found (Developer mode shows which)"
    return "the system reported an error (Developer mode shows it)"


def run_error_text(run: dict, snapshot: Optional[dict] = None) -> str:
    """Drive's error line in plain words (D24); the exception, the watchdog label and the traceback are shown in
    Developer mode (run_error_raw). Same error colour."""
    err = str(run.get("error") or "")
    snap = snapshot or {}
    if snap.get("watchdog") or err.startswith("runtime watchdog abort"):
        m = startup_limit_minutes(snap.get("watchdog"))
        if m:                                                     # B-1: the start-up limit
            return f"The simulation did not finish starting within {m} minutes and was ended automatically."
        return "The simulation stopped making progress and was ended automatically."
    if err.startswith("the run could not start"):
        cause = start_cause(err[len("the run could not start: "):], DRIVE_PROGRAM)       # bug 18
        return f"The run could not start: {cause}." if cause else "The run could not start because of an internal error."
    if err.startswith("the run was not started: "):
        return "The run was not started: " + err[len("the run was not started: "):]
    if err.startswith("cannot re-run with the same inputs"):          # REC53: the refusal itself, capitalised
        return err[0].upper() + err[1:] + ("" if err.endswith(".") else ".")
    if err.startswith("not re-run: "):                                # REC54
        return "Not re-run: " + refusal_text(run.get("refused") or err[len("not re-run: "):])
    if err.startswith("the rig cannot be simulated"):
        return "The run was not started: the rig cannot be simulated. Fix it on the Rig screen."
    return "The simulation ended with an error."


def run_error_raw(run: dict, n: int = 400) -> str:
    err = str(run.get("error") or "")
    return err if len(err) <= n else "..." + err[-n:]


DRIVE_READY = "Ready: the rig has no errors and can be simulated."


def drive_can_line(can: bool, blockers, dev: bool = False, state=None) -> str:
    """D1 / D2: the line under Start (the raw blockers in Developer mode). Screen fix 3 (2026-12-25): in the normal
    view each blocker in the words of the Problems tab (rig_words.blocker_text: no raw field name such as rate_hz)."""
    from .plain_words import plain
    if can:
        return DRIVE_READY + (" (rig OK - pins OK - simulation allowed)" if dev else "")
    if blockers:
        if not dev:
            from .rig_words import blocker_text
            blockers_shown = [blocker_text(b, state, False) for b in blockers]
        else:
            blockers_shown = list(blockers)
        return ("Cannot start: " + "; ".join(plain(b).rstrip(".") for b in blockers_shown) + ". Fix this on the Rig screen."
                + (f" [raw: {'; '.join(blockers)}]" if dev else ""))
    return "Cannot start: the rig has errors. Fix them on the Rig screen."


def viewport_render_text(manifest: dict, dev: bool = False) -> Optional[str]:
    """D19: why the simulation also renders its own view (warning), else None."""
    reason = manifest.get("viewport_render_reason")
    if not (manifest.get("viewport_render") and reason and reason != "preview"):
        return None
    if "MYBOTS_VIEWPORT_RENDER" in str(reason):
        text = "The simulation's own view is on (developer setting); the run is slower."
    else:
        text = "This rig has no camera, so the simulation also renders its own view; the run is slower than one with a camera."
    return text + (f" ({reason})" if dev else "")


RELEASING_LONG = ("Preparing the run: OpenRobotaxi slows its own 3D view to leave the GPU to the simulation ...")
RELEASING_SHORT = "Preparing the run ..."


def releasing_text(dev: bool = False) -> str:
    """Last fixes 2026-12-25 (B row 6, D12): "Preparing the run ..." on the normal screen; how the 3D view is slowed
    (RELEASING_LONG) in Developer mode."""
    return RELEASING_LONG if dev else RELEASING_SHORT
STARTING = "Starting the simulation (Isaac Sim, campus, vehicle, sensors) ..."
STOP_NOTE = "Stop ends the run and keeps everything recorded so far."
STOP_NOTE_DEV = " (summary + manifest are written)"
KEYBOARD_HEAD = "Keyboard (click into the OpenRobotaxi window first)"
ESTOP_KEY = "emergency stop (stays on until you press R)"
LIVE_LABELS = ("Vehicle speed", "Steering angle, front left wheel", "Simulated time", "Speed")
CHASE_VIEWPORT = "Chase camera (the simulation's own view) - this is not a sensor"


def own_gpu_text(sg: dict) -> str:
    """D13 (decision 20: kept in the normal view). Screen fix 6 (2026-12-25): it said "freeing it for the run" when
    the two numbers were equal; now the words follow the numbers (less after / the same / more after). A value that is
    not a number is shown as it is, without a comparison."""
    b, a = sg.get('before_mib'), sg.get('after_release_mib')
    try:
        fb, fa = float(b), float(a)
    except (TypeError, ValueError):
        return f"OpenRobotaxi GPU memory: {b} MiB before preparing the run, {a} MiB after"
    if fa < fb:
        return (f"OpenRobotaxi GPU memory: {b} MiB before, {a} MiB after freeing some for the run "
                f"({fb - fa:g} MiB less)")
    if fa == fb:
        return f"OpenRobotaxi GPU memory: {b} MiB before and after preparing the run (no memory was freed)"
    return (f"OpenRobotaxi GPU memory: {b} MiB before, {a} MiB after preparing the run ({fa - fb:g} MiB more; "
            f"none was freed)")


LAST_FRAME_UNKNOWN = "time of the last frame not available"


def _real(x) -> bool:
    """A finite number (not true / false): a statistic that can be shown as a number."""
    import math
    return isinstance(x, (int, float)) and not isinstance(x, bool) and math.isfinite(x)


def sensor_live_text(si: Optional[dict], age) -> str:
    """D16: a sensor's live line ("points" for "pts"); "no data" before a frame stays (decision 8 asked). Bug 69: a
    statistic that is missing or not a number (the newest frame's time could not be read: core/drive_core.snapshot
    gives age None) is said to be not available - the frame count, the age (LAST_FRAME_UNKNOWN) -, or left out (the
    points), never shown as a number and never an error of the screen."""
    if si is None:
        return "no data"
    frames = si.get("frames") if isinstance(si, dict) else None
    n = si.get("n") if isinstance(si, dict) else None
    return (f"{frames} frames" if _real(frames) else "frames not available") + ", " + \
        (f"last {age:.1f} s ago" if _real(age) else LAST_FRAME_UNKNOWN) + (f", {n:,} points" if _real(n) and n else "")


def frame_on_time(si: Optional[dict], age, rtf) -> bool:
    """A sensor's live line is good (green): it has a frame and the newest is at most 1 + 1 / rtf wall seconds old (rtf:
    the real-time factor, at least 0.05; none yet: 0.2). Bug 69: an age that is missing or not a number is not good."""
    return si is not None and _real(age) and age <= 1.0 + 1.0 / max(rtf if _real(rtf) and rtf else 0.2, 0.05)


# Q9 (owner, message 3: "Yes, but only until the first frame is due. If a frame is late, or the run ends without one,
# the red 'no data' stays."): the live line of a sensor that has no frame yet, while its first frame is not due.
FIRST_FRAME_WAIT = "waiting for the first frame"
LIVE_STATES = ("releasing", "starting", "running")


def first_frame_waiting(snap: Optional[dict], run: Optional[dict], rate_hz) -> bool:
    """Q9: True while a sensor without a frame (its line would say "no data") is not late yet: the run is live (in
    LIVE_STATES, not stopping, no summary and no error written yet) and either the simulation has not started (no
    event yet: no frame is due) or its first frame is not due yet. A sensor's clock starts with the simulation: its
    first frame is due one frame interval (1 / rate_hz, the runtime's rate of the sensor: rig/validate.sensor_rate_hz)
    after the first event, with the allowance every later frame of the line has (the line is good while its newest
    frame is at most 1 + 1 / rtf wall seconds old, i.e. 1 + rtf simulated seconds, rtf as the line reads it). Anything
    not known (no simulated time, no usable rate) is not waiting: the red "no data" stays, as before."""
    snap, run = snap or {}, run or {}
    if run.get("state") not in LIVE_STATES or run.get("stopping"):
        return False                                        # the run ends (Stop) or has ended
    if snap.get("summary") is not None or snap.get("error"):
        return False                                        # its summary or error is written: it has ended
    if snap.get("events") is None:
        return True                                         # the simulation has not started: nothing is due yet
    sim_s = snap.get("sim_s")
    try:
        hz, sim_s = float(rate_hz), float(sim_s)
    except (TypeError, ValueError):
        return False
    if not (0 < hz < float("inf")) or sim_s != sim_s:       # no usable rate, or NaN
        return False
    rtf = max(snap.get("rtf") or 0.2, 0.05)
    return sim_s <= 1.0 / hz + 1.0 + rtf


def sensor_live_line(si: Optional[dict], age, snap: Optional[dict] = None, run: Optional[dict] = None,
                     rate_hz=None) -> Tuple[str, str]:
    """Q9: a sensor's live line and its tone: "ok" (a frame within the allowance), "waiting" (no frame yet, its first
    frame is not due: first_frame_waiting; drawn in the neutral colour) or "error" (a late frame, or "no data")."""
    snap = snap or {}
    if si is not None:
        return sensor_live_text(si, age), "ok" if frame_on_time(si, age, snap.get("rtf")) else "error"
    if first_frame_waiting(snap, run, rate_hz):
        return FIRST_FRAME_WAIT, "waiting"
    return sensor_live_text(None, None), "error"


def lidar_top_text(lid_id: str, n) -> str:
    return f"{lid_id} - top view, 30 m around the sensor ({n or 0:,} points)"


def running_subtitle(run: dict, time_of_day) -> str:
    return f"{route_label(run.get('route'))} - {time_of_day} - {driver_word(run.get('driver'))}"


def refusal_text(refusal, dev: bool = False) -> str:
    """A refusal as the normal view shows it (core/active_runs.Refusal.plain); its full detail in Developer mode."""
    if refusal is None:
        return ""
    return str(refusal) if dev or not hasattr(refusal, "plain") else refusal.plain


# ------------------------------------------------------------------------------------------------ Recordings (REC*)
FILTER_HINT = "  filter: route, rig, result ..."                                         # REC9
TRASH_HEAD = "Trash: recordings here can be restored until you delete them permanently."   # REC12
NO_RECORDINGS = "No recordings yet. Use Run with rig on the Drive screen to make one."     # REC14
SCRUB_HINT = "(marks on the timeline; the cameras and the lidar move together, each at its recorded time)"   # REC27
LIDAR_HEAD = "Lidar scan quality"                                                        # REC41
INPUTS_MISSING = "Inputs (rig, campus, vehicle): not recorded."            # REC32; screen fix 2: no manifest.json
FRAME_UNREADABLE = "This frame could not be read."                                       # REC25
MARK_WORDS = {"collapsed": "Collapsed", "skipped": "Missed scan", "thinned": "Fewer points", "bad_gap": "Missing section",
              "severely_thinned": "Very few points", "incomplete": "Incomplete scan"}  # REC24 / REC26
SESSION_WORDS = {"record": "sensors recorded", "preview": "preview (no sensor data)",
                 "live": "sensors recorded (fast live mode)"}                            # REC33, decision 23


def mark_word(kind) -> str:
    return MARK_WORDS.get(kind, str(kind).replace("_", " "))


def legend_text(kind, n) -> str:
    return f"| {mark_word(kind)} {n}"


NOT_RECORDED = "not recorded"          # screen fix 2: an item the run folder does not hold


def run_route(r: dict):
    """Screen fix 2 (2026-12-25): the route of a listed run: summary.json / manifest.json, else the name in the folder's
    route.json (an unfinished run has only that), else None."""
    return r.get("route") or r.get("route_file") or None


def run_route_text(r: dict) -> str:
    rt = run_route(r)
    return route_label(rt) if rt else f"route {NOT_RECORDED}"


def recording_name(r: dict) -> str:
    """A recording as the normal view names it: its date (UTC) and route (the folder name is in Developer mode)."""
    return f"{run_list_date(r)}  -  {run_route_text(r)}"


LAST_DRIVE = "Last drive"


def last_drive_heading(r: dict) -> Optional[str]:
    """Last fixes 2026-12-25 (A): the heading over the previous run's result on the Drive screen: its rig and its time,
    as Recordings names them (the rig name saved in the run's rig copy, rig.json; the folder's UTC stamp, run_list_date).
    Display only: what is not in the run folder says "not recorded". Review fix M3 (2026-12-25): None when no drive
    happened (no run folder: a refused or failed start, a Re-run with missing files); its error text stays."""
    from pathlib import Path
    from .recordings_core import run_rig_name
    if not r.get("run_dir"):
        return None
    d = Path(r["run_dir"])
    rig = run_rig_name(d)
    when = run_list_date({"name": d.name}) if re.match(r"^\d{8}T\d{4}", d.name) else None
    return f"{LAST_DRIVE}  -  rig {rig or NOT_RECORDED}  -  {when or 'time ' + NOT_RECORDED}"


def rerun_refused_line(run: Optional[dict], path, dev: bool = False) -> Optional[str]:
    """Review fix (2026-12-25, round 3): a refused Re-run changed nothing visible on Recordings. When the stored run is
    the refused Re-run of recording `path` (rerun_of is that recording and the click was refused), its refusal in the
    words Drive uses ("Refused: <reason>", refusal_text), for the line under the Re-run button; else None. Display
    only: the screen is not switched."""
    r = run or {}
    if not r.get("refused") or not r.get("rerun_of") or str(r["rerun_of"]) != str(path):
        return None
    return f"Refused: {refusal_text(r['refused'], dev)}"


def previous_result_hidden(r: Optional[dict], rig_refused: bool) -> bool:
    """Review fix S1 (2026-12-25): whether Drive leaves the stored run out while the open rig is refused. Left out:
    any finished drive with a run folder and no error that is not a Re-run - of any rig (the stored run does not say
    which rig it drove) and whatever its checks; it stays in Recordings (design A, approved). Never left out: a failure
    or an error (a failed Re-run, a start that failed before its run folder existed, a watchdog abort), a refused click
    (drawn by its own branch) and a Re-run's result. User rule: "The error from a failed Re-run must always be visible,
    also while the open rig is refused." """
    r = r or {}
    return bool(rig_refused and r.get("state") == "finished" and r.get("run_dir") and not r.get("error")
                and not r.get("refused") and not r.get("rerun_of"))


def recording_title(r: dict, dev: bool = False) -> str:
    return f"Recording {recording_name(r)}" + (f"  ({r.get('name')})" if dev else "")      # REC28


def player_heading(r: dict) -> str:
    if lidar_warning(r.get("status"), r.get("lidar_over")):                                  # B.a (2026-12-25)
        return f"{recording_name(r)}  -  {COMPLETED_LIDAR_OVER}"
    return f"{recording_name(r)}  -  {status_word(r.get('status'))}"                         # REC15


def list_line(r: dict, size_text: str) -> str:
    """Screen fix 2: what the folder holds; "not recorded" for an item it does not hold (it said "not available yet")."""
    return "".join(list_line_parts(r, size_text))


def list_line_parts(r: dict, size_text: str) -> tuple:
    """list_line as (the route and rig, the size with its dash): Q19 / B5 (round 2 B2), the size is never shortened
    where the line is narrower than the list."""
    return f"{run_route_text(r)}  -  rig {r.get('rig') or NOT_RECORDED}", f"  -  {size_text}"


def driver_text(r: dict) -> str:
    """REC11: who drove (" - driven with the keyboard"), only for a keyboard drive as before."""
    return "  -  driven with the keyboard" if r.get("driver") == "keyboard" else ""


def frame_text(sid, i, n, t_text, lag_ms, marks) -> str:
    """REC24: one picture's caption."""
    return (f"{sid}  frame {i + 1} of {n}  (recorded at {t_text}" + (f", {lag_ms:.0f} ms before the cursor" if lag_ms > 1 else "")
            + ")" + ("  " + ", ".join(mark_word(m) for m in marks) if marks else ""))


def inputs_line(rig, campus, vehicle, time_of_day, session_mode, sha=None, dev: bool = False) -> str:
    """REC33: the inputs of a recording; the rig's hash and the raw session mode in Developer mode."""
    from .plain_words import na
    word = SESSION_WORDS.get(session_mode, na(session_mode))
    return (f"Inputs: rig {na(rig)} - campus {na(campus)} - vehicle {vehicle} - {na(time_of_day)} - {word}"
            + (f"  (rig sha256 {str(sha or '')[:8] or 'not available yet'}, session mode {session_mode})" if dev else ""))


def vehicle_missing_text(tag) -> str:
    return (f"This recording used vehicle {tag}, which is not installed here. No other vehicle is shown in its place, "
            f"and it cannot be re-run.")                                                  # REC31


def lens_text(sid, model) -> str:
    return f"! {sid}: its lens model ({model}) is not simulated yet; simulated as a pinhole camera."   # REC48


def size_line(size_text: str) -> str:
    return f"Size: {size_text}"                                                           # REC49


def confirm_lines(kind: str, r_like: dict, size_text: str) -> list:
    """REC59 / REC60: the delete confirmation's lines (the folder name in Developer mode is added by the caller)."""
    name = recording_name(r_like)
    if kind == "trash":
        return [(f"Delete this recording?  {name}", "head"),
                (f"{size_text}: camera frames, lidar scans, logs and run details.", "text"),
                ("It goes to the Trash (top of the left panel) and can be restored from there. Deleting it permanently "
                 "is a separate step.", "dim")]
    return [(f"Delete permanently?  {name}", "head"),
            (f"{size_text} will be freed. This cannot be undone.", "text")]


_SKIP_RAYCAST = re.compile(r"^stream (?P<sid>\S+): NVIDIA Physics Raycast \(type \S+\) was removed in (?P<v>\S+); "
                           r"this stream is skipped, the rest of the recording opens$")
_SKIP_ACOUSTIC = re.compile(r"^stream (?P<sid>\S+): (?P<label>Ultrasonic \(NVIDIA RTX Acoustic\)) \(type \S+\): "
                            r"(?P<planned>.+?) This stream is skipped, the rest of the recording opens$")
_SKIP_OTHER = re.compile(r"^stream (?P<sid>\S+): type \S+ is not supported by this reader; skipped$")
_SKIP_LATER = re.compile(r"^stream (?P<sid>\S+): type \S+ is recorded; the player does not show it yet$")


def stream_note(note: str, dev: bool = False) -> str:
    """REC16-REC18 (D21): the runtime's skip notes reworded in the app; the runtime's own text in Developer mode (and in
    the log, unchanged)."""
    if dev:
        return note
    m = _SKIP_RAYCAST.match(note)
    if m:
        return f"{m['sid']}: NVIDIA Physics Raycast data is not shown (removed in {m['v']}). The rest of the recording plays."
    m = _SKIP_ACOUSTIC.match(note)
    if m:
        return f"{m['sid']}: {m['label']} data is not shown. {m['planned']} The rest of the recording plays."
    m = _SKIP_OTHER.match(note)
    if m:
        return f"{m['sid']}: this kind of data cannot be shown in this version; skipped."
    m = _SKIP_LATER.match(note)
    if m:
        return f"{m['sid']}: recorded, but the player cannot show this kind of data yet."
    return note


def recording_like(path) -> dict:
    """{name, route} of a recording folder for its plain name (REC59): the route from the folder name
    (<stamp>_<route>[_<epoch>][_preview], S/drive_view.py)."""
    from pathlib import Path as _P
    name = _P(str(path)).name
    rest = name.split("_", 1)[1] if re.match(r"^\d{8}T\d{6}_", name) else ""
    rest = re.sub(r"_preview$", "", rest)
    rest = re.sub(r"_\d{9,}$", "", rest)
    return dict(name=name, route=rest or None)


# ------------------------------------------------------------------------------------------------ shared bars (SH*)
PHYSICS_TOOLTIP = ("Values of the vehicle's physics (mass, inertia, tyres, steering and braking limits, ...) that are "
                   "estimated, not measured. They affect the turning radius and the braking distance, not the camera or "
                   "lidar data. The other values are taken from the 3D model; mount positions are not counted here.")


def vehicle_status(pi: dict, dev: bool = False) -> Tuple[str, str]:
    """SH17: (text, tone) of the strip's vehicle item; "pinned" and the commit in Developer mode (P8: a release
    candidate in the warning colour)."""
    cand = pi.get("vehicle_candidate")
    text = f"Vehicle {pi.get('vehicle_tag')}" + (" (release candidate)" if cand else "")
    if dev:
        text += " pinned" + (f" (commit {str(pi.get('vehicle_commit'))[:12]})" if pi.get("vehicle_commit") else "")
    return text, ("warning" if cand else "ok")


def campus_status(pi: dict, dev: bool = False) -> str:
    return f"Campus {pi.get('campus_tag')}" + (" pinned" if dev else "")     # SH18


def physics_status(vehicle) -> str:
    """SH19 (user 2026-12-24): the number comes from the vehicle data (estimates_in_use: dynamics values with status
    ESTIMATE; mount positions are not dynamics and are not counted). Warning colour."""
    return f"Vehicle physics: {len(vehicle.estimates_in_use())} estimated values"


_RUN_STATE = {"releasing": "preparing", "starting": "starting", "running": "running", "stopping": "stopping"}


def runtime_status(run, cal_run, dev: bool = False) -> str:
    """SH21: what the simulation is doing, in plain words ("Idle", "Drive with rig: running (Garage exit (short))")."""
    from .drive_core import runtime_label
    c, r = cal_run or {}, run or {}
    if c.get("state") in _RUN_STATE:
        out = f"Calibration: {_RUN_STATE[c['state']]}"
    elif r.get("state") in ("releasing", "starting", "running"):
        what = "Preview drive" if r.get("mode") == "preview" else "Drive with rig"
        out = f"{what}: {_RUN_STATE[r['state']]}" + (f" ({route_label(r['route'])})" if r.get("route") else "")
    else:
        out = "Idle"
    return out + (f"  (runtime: {runtime_label(run, cal_run)})" if dev else "")


DISPLAY_LIGHT_TIP = ("Display light: two extra lights that make the car easier to see in the 3D view. Only for viewing: "
                     "never saved, never in sensor data. Turns off by itself during every drive or recording, RTX output, "
                     "the Coverage live view and calibration, then comes back as you set it.")              # SH9
DISPLAY_LIGHT_TIP_DEV = " (session layer, never saved; each switch is in the Log)"
DEVELOPER_TIP = ("Developer mode: shows the full Isaac Sim interface (menus, toolbar, Stage, Property, Console) and the "
                 "technical details on every screen (file names, commands, raw values); the keyboard shortcuts are off "
                 "in Developer mode")                      # SH10
LEVEL_WORDS = {"WARN": "Warning", "ERROR": "Error", "FATAL": "Fatal error"}                                    # SH14


def _light_reason(r: str) -> str:
    r = str(r)
    if r.startswith("run start"):
        return "drive"
    if r.startswith(("RTX output", "RTX capture")):
        return "RTX output"
    if r.startswith("live view"):
        return "live view"
    if r.startswith("calibration"):
        return "calibration"
    return r


def display_light_text(dl, dev: bool = False) -> str:
    """SH7 / SH8: the top bar's display-light switch ("Display light OFF (during: drive, RTX output)"); the raw
    reasons in Developer mode. ON while held stays a warning look (the caller's)."""
    on = dl.authored()
    if dl.held and on:
        return "Display light ON: it should be off now but has not switched off (see the Log)" + \
            (" [ON (held: switch-off pending)]" if dev else "")
    if dl.held:
        why = list(dict.fromkeys(_light_reason(r) for r in dl.reasons))
        return f"Display light OFF (during: {', '.join(why)})" + (f" [{', '.join(dict.fromkeys(dl.reasons))}]" if dev else "")
    return "Display light ON" if on else "Display light OFF"


def live_tab_text(kind: str, text: str, state) -> str:
    """SH15 / SH16: the Live view tab's line in plain words (the raw error in Developer mode)."""
    dev = developer(state)
    if kind == "coverage_live":
        lv = state.live_view or {}
        return (f"Coverage live view of {lv.get('sensor_id')}: {lv.get('state')}. Shown in the Coverage panel (real RTX "
                f"sensor output)." + (" (in-process)" if dev else ""))
    if kind == "failed":
        if dev:
            return text
        err = str((state.rtx_output or {}).get("error", ""))
        m = re.match(r"no lidar returns in ([\d.]+) s", err)
        if m:
            return f"RTX output failed: no lidar points came back in {m.group(1)} s."
        m = re.match(r"no camera frame in ([\d.]+) s", err)
        if m:
            return f"RTX output failed: no camera frame came back in {m.group(1)} s."
        m = re.match(r"no result in ([\d.]+) s - capture aborted", err)              # S33 (brand pass part B)
        if m:
            return f"RTX output failed: no result after {m.group(1)} s, so the capture was stopped. See the Log."
        return "RTX output failed: " + re.split(r"(?<=[.!?])\s|\s\(", err, maxsplit=1)[0]   # its first sentence
    return text
