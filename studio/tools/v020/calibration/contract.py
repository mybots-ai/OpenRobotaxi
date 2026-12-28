"""Files between the Studio and a calibration run (PROPOSED contract; Agent S owns the final form).

Agent S's docs/v020_sensors/SENSOR_ADAPTERS.md did not exist when this was written (2026-12-16), so this follows the
drive-run convention instead: the Studio starts a separate process with a run folder and talks to it only through files
(Studio drive_view.py:136-176, runtime sim/run_route.py:104,118-121).

    <run_dir>/stop            written by the Studio: graceful stop (any content)
    <run_dir>/progress.json   written by the runner, atomically, at most every 1/PROGRESS_HZ = 0.5 s of wall time (S's P1,
                              APPROVED 2026-12-16, user, round 2 item 9: "progress.json write interval (runner): at
                              most every 0.5 s of wall time", S_PASS_RULES_DRAFT.md P1)
    <run_dir>/result.json     written by the runner once, atomically, at the end (also on stop, timeout, error)

progress.json: {"schema", "phase", "pid", "t_wall_s", "t_sim_s", "physics_step", "angle_deg", "speed_dps",
                "frames": {sensor_id: n}, "stop_seen": bool, "message"}
result.json:   {"schema", "status", "verdict", "reason", "rules_revision", "checks": {rule_id: {...}},
                "turntable": {...}, "sensors": {sensor_id: {...}}, "disk": {...}, "wall_s"}
status:  finished | stopped | timeout | error
verdict: PASS | FAIL | NOT JUDGED | null (null whenever status != finished; a STOP is never PASS or FAIL)
The hidden shift of the test-only proof is never in either file.
"""
from __future__ import annotations

import json
import os
import time
from pathlib import Path
from typing import Optional

REHEARSAL_STATE = "rehearsal, not judged"
CRASH_STATE = "NVIDIA crash, not judged"       # crash rule (user decision 2026-12-19, plan section 9b)


def _scrub_item(k, v, text=REHEARSAL_STATE):
    if k == "state" and v in ("PASS", "FAIL", "INCOMPLETE"):      # INCOMPLETE: C24 with a plane MISSING (T2)
        return text
    if k == "passed" and isinstance(v, bool):              # D2 (2026-12-17): per-frame verdicts, e.g. raycast.json
        return None
    return scrub_states(v, text)


def scrub_states(d, text=REHEARSAL_STATE):
    """Copy with every "state": "PASS" / "FAIL" / "INCOMPLETE" (any depth) set to "rehearsal, not judged" (the C24
    "incomplete" flag and "missing" list stay visible) and every boolean "passed"
    (any depth: the per-frame verdicts of estimators/ultrasonic.py judge_frame / judge_acoustic_frame) set to null; the
    measured values (error_m, limit_m, ...) are kept (plan section 13: with --rehearsal no result carries PASS / FAIL;
    used for result.json, since C8 F3 every estimates/*.json, since D2 estimate.main's printout). `text`: the state
    written instead (CRASH_STATE for a session with an NVIDIA crash, plan section 9b)."""
    if isinstance(d, dict):
        return {k: _scrub_item(k, v, text) for k, v in d.items()}
    if isinstance(d, list):
        return [scrub_states(v, text) for v in d]
    return d


# ---------------------------------------------------------------------------------------------- crash rule
# User decision 2026-12-19 (plan section 9b): "a crashed session is not judged and is re-run, at most 2 re-runs; if all
# 3 crash, stop and report." What marks a session as crashed (lead/agent detail, PROPOSED, shown to the user with the
# rule): a line of the session's Kit log (<run_dir>/kit.log, sim/session.py kit_log_path) at Kit's [Fatal] level, or
# a CUDA error 700 (cudaErrorIllegalAddress) line. Seen together in the bench crash (docs/SIM_FINDINGS.md SF-6):
# "[Fatal] [omni.rtx] Out of resource descriptors!" then "[carb.cudainterop.plugin] CUDA error 700: ...".
CRASH_MARKERS = ("] [Fatal] [", "CUDA error 700")
CRASH_LINES_KEPT = 5


def nvidia_crash_lines(kit_log, keep: int = CRASH_LINES_KEPT) -> list:
    """The first `keep` crash lines of the Kit log ("<line number>: <text>", text cut to 300 characters); [] when the
    log is missing or has none. Reads line by line and stops at `keep` hits (a crashed log can hold millions of
    CUDA error lines, SF-6: 3,021,692)."""
    out = []
    try:
        with open(kit_log, "rb") as fh:
            for n, raw in enumerate(fh, 1):
                if b"Fatal" not in raw and b"CUDA error 700" not in raw:
                    continue
                line = raw.decode("utf-8", "replace").rstrip("\r\n")
                if any(m in line for m in CRASH_MARKERS):
                    out.append(f"{n}: {line[:300]}")
                    if len(out) >= keep:
                        break
    except OSError:
        return []
    return out


SCHEMA = "mybots.calibration_run.v0"          # PROPOSED name; S decides
RULES_REVISION = "CALIBRATION_PASS_RULES_DRAFT revision 8 (FROZEN 2026-12-16, user round 2)"
RULES_REL = "docs/v020_sensors/CALIBRATION_PASS_RULES_DRAFT.md"
RULES_FILE = Path(__file__).resolve().parents[3] / RULES_REL
PHASES = ("preflight", "load", "settle", "turn", "brake", "finalise", "estimate", "done")
STATUSES = ("finished", "stopped", "timeout", "error")
VERDICTS = ("PASS", "FAIL", "NOT JUDGED")
PROGRESS_HZ = 2.0                              # S's P1 (APPROVED): at most one write per 0.5 s of wall time

# ---------------------------------------------------------------------------------------------- room rule per lidar
# ONE table for the runner (estimate.run_all) and the Studio (core/calibration_core.py mirrors it verbatim; a unit test
# compares the two). The room has a lidar rule only for the reference lidar: rules CAL-L "Which lidar is calibrated in
# the judged run: one reference lidar, the M4 roof lidar (OS1 128x1024)" (CALIBRATION_PASS_RULES_DRAFT.md:600), job C4b
# (CALIBRATION_ROOM_PLAN.md:680), on the roof lidar mount r01_lidar_slot (the C8 rig rigs/calibration/
# c8_rehearsal.rig.json; the CAL-L crops were computed from that mount: estimators/lidar.py, visibility.py MOUNT).
# CAL-L6 (the six C6 lidars) is not run in the room for v0.2.0 (user decision 2026-12-17, rules section 14).
# Lead decisions 2026-12-17 (B4, B5): CAL-L / C24 only for that profile on that mount; every other lidar stream gets
# "no room rule" with the reason below, the Studio shows "room calibration not available for this lidar: <reason>".
REFERENCE_LIDAR_PROFILE = "OS1_REV7_128ch10hz1024res"
REFERENCE_LIDAR_MOUNT = "r01_lidar_slot"
ROOM_LIDAR_RULE = "CAL-L pose check (C24-C26): the room's reference lidar (job C4b)"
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


def room_lidar_rule(profile_name: Optional[str], mount: Optional[str]) -> dict:
    """-> {available, rule, reason}: available only for the reference profile on the reference mount; otherwise
    rule NO_ROOM_RULE and the reason from NO_ROOM_RULE_REASON (one table; nothing else decides it)."""
    name, mt = profile_name or "", mount or ""
    if name == REFERENCE_LIDAR_PROFILE and mt == REFERENCE_LIDAR_MOUNT:
        return dict(available=True, rule=ROOM_LIDAR_RULE, reason=None)
    key = "c6" if name in C6_LIDARS else ("mount" if name == REFERENCE_LIDAR_PROFILE else "other")
    return dict(available=False, rule=NO_ROOM_RULE, reason=NO_ROOM_RULE_REASON[key])


def _json_default(o):
    """numpy scalars and other numbers as float; anything else (e.g. a USD value in the load read-back, now in every
    result since C8 F6) as its text, so writing result.json never fails on a type."""
    try:
        return float(o)
    except (TypeError, ValueError):
        return str(o)


def write_json_atomic(path: Path, obj) -> None:
    path = Path(path)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(obj, indent=1, sort_keys=True, default=_json_default))
    os.replace(tmp, path)


class RunFiles:
    def __init__(self, run_dir, wait_forced: bool = True):
        """Writes are at most every 1/PROGRESS_HZ = 0.5 s (P1). A forced write (phase change) inside the interval
        waits for the rest of it, so no two writes are closer than P1 allows; unit tests pass wait_forced=False (the
        forced write is then made at once, for speed only)."""
        self.min_interval_s = 1.0 / PROGRESS_HZ
        self.wait_forced = bool(wait_forced)
        self.run_dir = Path(run_dir)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.stop_path = self.run_dir / "stop"
        self.progress_path = self.run_dir / "progress.json"
        self.result_path = self.run_dir / "result.json"
        self.t0 = time.time()
        self._last_progress = 0.0
        self._stop_seen = False

    # -- STOP: checked every physics step; os.path.exists is a stat call, cheap enough at 600 Hz
    def stop_requested(self) -> bool:
        if not self._stop_seen and self.stop_path.exists():
            self._stop_seen = True
        return self._stop_seen

    def progress(self, phase: str, force: bool = False, **fields) -> bool:
        if phase not in PHASES:
            raise ValueError(f"unknown phase {phase}")
        now = time.time()
        if now - self._last_progress < self.min_interval_s:
            if not force:
                return False
            if self.wait_forced:
                time.sleep(self.min_interval_s - (now - self._last_progress))
                now = time.time()
        self._last_progress = now
        write_json_atomic(self.progress_path, dict(schema=SCHEMA, phase=phase, pid=os.getpid(),
                                                   t_wall_s=round(now - self.t0, 2), stop_seen=self._stop_seen, **fields))
        return True

    def result(self, status: str, verdict: Optional[str], reason: str = "", **fields) -> dict:
        if status not in STATUSES:
            raise ValueError(f"unknown status {status}")
        if status != "finished" and verdict is not None:
            raise ValueError("only a finished run carries a verdict")
        if verdict is not None and verdict not in VERDICTS:
            raise ValueError(f"unknown verdict {verdict}")
        if self.result_path.exists():
            raise RuntimeError("result.json is written once")
        doc = dict(schema=SCHEMA, status=status, verdict=verdict, reason=reason, rules_revision=RULES_REVISION,
                   rules=rules_ref(), wall_s=round(time.time() - self.t0, 1), compute_env=compute_env(), **fields)
        forbidden = {"hidden_shift", "shift", "shift_m", "shift_deg"} & set(doc)
        if forbidden:
            raise ValueError(f"result.json must not carry {forbidden}")
        write_json_atomic(self.result_path, doc)
        return doc


def compute_env() -> dict:
    """The interpreter and numpy of THIS process (user 2026-12-22 evening, rules section 20.15 point 1: "Record the
    Python and numpy versions in every judged result."). Written into result.json and every estimates/*.json; never
    read by a check. numpy is the module the estimators import (sys.modules), else imported here."""
    import sys
    out = dict(python=sys.version.split()[0], python_full=sys.version, python_executable=sys.executable,
               numpy=None, numpy_file=None)
    try:
        import numpy
        out.update(numpy=numpy.__version__, numpy_file=numpy.__file__)
    except Exception as e:                                             # noqa: BLE001 - recorded, never raised
        out["numpy_error"] = f"{type(e).__name__}: {e}"
    return out


def rules_ref() -> dict:
    """Path and sha256 of the committed rules file the run used (S's SENSOR_ADAPTERS.md 3.4 `rules`). The rules file
    does not ship: in a package (tools/package/build_package.py, mybots_runtime.pins.is_package) its SHA-256 at the
    packaged Studio commit comes from the build's list (studio/data/package_checksums.json, studio.recorded_sha256), so
    a package records the same value, with the same fields, as the git folders."""
    import hashlib
    listed = _package_recorded_sha256()
    if listed is not None:
        return dict(path=str(RULES_FILE), sha256=listed)
    try:
        return dict(path=str(RULES_FILE), sha256=hashlib.sha256(RULES_FILE.read_bytes()).hexdigest())
    except OSError as e:
        return dict(path=str(RULES_FILE), sha256=None, error=str(e))


def _package_recorded_sha256() -> Optional[str]:
    """In a package: the SHA-256 the build recorded for the rules file (studio.recorded_sha256 of the list), else None
    (git folders, or a list without it: then the file itself is read, as before)."""
    try:
        from mybots_runtime.pins import is_package, read_package_list
    except ImportError:
        return None
    studio = RULES_FILE.parents[len(Path(RULES_REL).parts) - 1]
    if not is_package(studio):
        return None
    doc, _problem = read_package_list(studio)
    rec = ((doc or {}).get("studio") or {}).get("recorded_sha256")
    v = rec.get(RULES_REL) if isinstance(rec, dict) else None
    return v if isinstance(v, str) else None


def missing_planes_note(checks: dict):
    """User decision 2026-12-17: "A judged run with any MISSING plane is reported to me, never passed." -> the status
    text "incomplete: MISSING planes — report to the user" plus the lidar checks and planes, or None. The verdict itself
    comes from combine_verdicts (a CAL-L check INCOMPLETE is NOT JUDGED; a FAIL stays FAIL): never PASS."""
    parts = []
    for name, c in sorted(checks.items()):
        miss = (c.get("C24") or {}).get("missing") if isinstance(c, dict) else None
        if miss:
            parts.append(f"{name}: " + ", ".join(m["name"] for m in miss))
    if not parts:
        return None
    return "incomplete: MISSING planes — report to the user (" + "; ".join(parts) + ")"


def combine_verdicts(checks: dict) -> str:
    """PASS only if every check passed; NOT JUDGED if any precondition was not met and none failed (any state that is
    not PASS / FAIL, e.g. a CAL-L check INCOMPLETE with a plane MISSING, counts as not judged, never as PASS); else
    FAIL."""
    states = [c.get("state") for c in checks.values() if c.get("state") != "REPORTED"]   # reported, not judged
    if any(s == "FAIL" for s in states):
        return "FAIL"
    if any(s != "PASS" for s in states) or not states:
        return "NOT JUDGED"
    return "PASS"
