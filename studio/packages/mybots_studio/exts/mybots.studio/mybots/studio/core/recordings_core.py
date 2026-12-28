"""Recordings (pure): list runs, the synchronized camera/lidar timeline with anomaly markers, and the trash.
(v0.2.0, user decision 2026-12-22: no ultrasonic player; an ultrasonic stream of an old or internal recording is left
out with a visible note, and the note is written to the log.)

Owner decisions 2026-11-23: Delete first moves a run to a trash folder inside the workspace (restorable); permanent
deletion is a separate step with its own confirmation. Only folders inside the Studio workspace are ever moved or
deleted.
"""
from __future__ import annotations

import bisect
import json
import os
import shutil
import time
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np


VEHICLE_MISSING = "Recorded with a vehicle that is not installed. The car is not shown."


def dir_size(p: Path) -> int:
    total = 0
    for root, _dirs, files in os.walk(p):
        for f in files:
            try:
                total += os.path.getsize(os.path.join(root, f))
            except OSError:
                pass
    return total


def _json(p: Path) -> Optional[dict]:
    """A file of a recording as JSON, or None when it cannot be read: missing, damaged, not valid UTF-8, (bug 67)
    nested so deeply that Python cannot read it (RecursionError; it stopped the whole Recordings build), or (review
    B-3) valid JSON that is not an object ([1], "OR68 rig", 5: every file read here holds one object; such a value
    stopped the whole Recordings list). A rig copy read as None is refused by name on its recording's page
    (rig_words.recorded_rig_refusal: Rig.load's reason)."""
    try:
        doc = json.loads(p.read_text())
    except (OSError, ValueError, RecursionError):
        return None
    return doc if isinstance(doc, dict) else None


def run_rig_name(run_dir) -> Optional[str]:
    """The rig name saved in a run's rig copy (as list_runs reads it for Recordings), or None (last fixes 2026-12-25,
    A: the Drive screen's "Last drive" heading). Read only."""
    rig = _json(Path(run_dir) / "rig.json") if run_dir else None
    return rig.get("name") if isinstance(rig, dict) else None


def lidar_over(d: Path, status: str = None) -> bool:
    """Display fix B.a (2026-12-25): a passed run (status PASS) whose lidar scan quality is over its limit
    (run_words.lidar_over_limit over the summary's or the manifest's rtx_anomalies, the streams' verdicts included:
    meta.json, else the manifest's stream entry, review fix A2; only the approved limits count, review fix A1). Read
    only; False for any other status (their own words already say what happened)."""
    if (status or run_status(d)) != "PASS":
        return False
    from . import run_words as RW
    s = _json(d / "summary.json") or {}
    an = s.get("rtx_anomalies") or (_json(d / "manifest.json") or {}).get("rtx_anomalies") or {}
    return RW.lidar_over_limit(an, d)


def run_status(d: Path) -> str:
    s = _json(d / "summary.json")
    m = _json(d / "manifest.json") or {}
    if s is None:
        if (d / "watchdog.json").is_file():
            return "ABORTED"
        if (d / "error.txt").is_file():
            return "ERROR"
        return "INCOMPLETE"
    if m.get("session_mode") == "preview" or s.get("produces_sensor_data") is False:
        return "PREVIEW"
    if s.get("stopped_by_user"):                            # ended early with Stop: never shown as a passed recording
        return "STOPPED"
    return s.get("status", "?")


def list_runs(runs_dir: Path, sizes: bool = True) -> List[dict]:
    """Newest first: name, path, status, route, rig, mode, driver, time, sim_s, size (bytes)."""
    from . import run_words as RW
    out = []
    if not Path(runs_dir).is_dir():
        return out
    for d in sorted(Path(runs_dir).iterdir(), reverse=True):
        if not d.is_dir():
            continue
        s = _json(d / "summary.json") or {}
        m = _json(d / "manifest.json") or {}
        rig = _json(d / "rig.json") or {}
        status = run_status(d)
        out.append(dict(name=d.name, path=str(d), status=status, route=s.get("route") or m.get("route_id"),
                        lidar_over=lidar_over(d, status),     # B.a (2026-12-25): display only
                        # screen fix 2 (2026-12-25): the route name in route.json, for a run with no summary or
                        # manifest (read only; shown in its place, the saved files are not changed)
                        route_file=(_json(d / "route.json") or {}).get("name"),
                        rig=rig.get("name"), mode=s.get("mode"), driver=s.get("driver"),
                        session_mode=m.get("session_mode"), created=m.get("created_utc") or time.strftime(
                            "%Y-%m-%dT%H:%M:%SZ", time.gmtime(d.stat().st_mtime)),
                        sim_s=s.get("sim_s"), rtf=s.get("realtime_factor"),
                        # B-1 (2026-12-27): a drive ended by its start-up limit (the supervisor's watchdog.json)
                        startup_minutes=RW.startup_limit_minutes(_json(d / "watchdog.json")) if status == "ABORTED" else None,
                        size=dir_size(d) if sizes else None))
    return out


def _index(d: Path, sid: str) -> List[dict]:
    p = d / "sensors" / sid / "index.jsonl"
    rows = []
    try:
        with open(p, "rb") as f:                            # review B-3: bytes, so a line that is not UTF-8 is one line
            for ln in f:
                try:
                    row = json.loads(ln)
                except (ValueError, RecursionError):       # bug 67 / B-3: a line nested too deeply, or not UTF-8, is
                    continue                               # skipped as damaged
                if isinstance(row, dict):                  # B-3: so is a line that is not an object
                    rows.append(row)
    except OSError:
        pass
    return rows


# Stream types the player shows: cameras and lidars only (v0.2.0, user decision 2026-12-22). The ultrasonic player is
# removed; its code is kept outside the product for v0.3.0 (tools/internal/v030/ultrasonic_player.py).
PLAYER_TYPES = ("camera", "lidar")


def _not_shown_note(sid: str, typ) -> Optional[str]:
    """Why a stream is not in the player, or None: the removed NVIDIA Physics Raycast, the not-yet-available NVIDIA RTX
    Acoustic, or a type this reader does not know (D2, RECORDING_FORMAT_PROPOSAL.md section 2, APPROVED 2026-12-16).
    The stream is skipped with a visible note and the rest opens (mybots_runtime.recording.skip_note)."""
    if typ in PLAYER_TYPES:
        return None
    from mybots_runtime.recording import skip_note
    return skip_note(sid, typ) or f"stream {sid}: type {typ} is recorded; the player does not show it yet"


def timeline(run_dir) -> dict:
    """Camera and lidar streams of a run on one time axis (sim time from the first frame), with lidar
    anomalies: {'t0_ns', 't1_ns', 'streams': {sid: {'type', 't_ns': [...], 'files': [...]}}, 'markers': [{'t_ns', 'kind',
    'sensor', 'index'}], 'notes': [str]} - kinds: collapsed, skipped, thinned (from the stream metadata / manifest);
    notes: streams left out of the player (_not_shown_note); each note is also written to the log
    (mybots_runtime.recording.log_skip)."""
    d = Path(run_dir)
    streams, markers, notes = {}, [], []
    sd = d / "sensors"
    if sd.is_dir():
        for s in sorted(sd.iterdir()):
            meta = _json(s / "meta.json") or {}
            note = _not_shown_note(s.name, meta.get("type")) if (s / "meta.json").is_file() else None
            if note:
                notes.append(note)
                from mybots_runtime.recording import log_skip
                log_skip(d, note)
                continue
            rows = _index(d, s.name)
            if not rows:
                continue
            streams[s.name] = dict(type=meta.get("type"), t_ns=[r["t_ns"] for r in rows], files=[r["file"] for r in rows])
            an = meta.get("anomalies") or {}
            for i in an.get("collapsed_indices", []):
                if i < len(rows):
                    markers.append(dict(t_ns=rows[i]["t_ns"], kind="collapsed", sensor=s.name, index=i))
            for i in an.get("thinned_indices", []):
                if i < len(rows):
                    markers.append(dict(t_ns=rows[i]["t_ns"], kind="thinned", sensor=s.name, index=i))
            for i in an.get("severely_thinned_indices", []):             # R5d / R5f
                if i < len(rows):
                    markers.append(dict(t_ns=rows[i]["t_ns"], kind="severely_thinned", sensor=s.name, index=i))
            for i in an.get("incomplete_indices", []):
                if i < len(rows):
                    markers.append(dict(t_ns=rows[i]["t_ns"], kind="incomplete", sensor=s.name, index=i))
            for t in an.get("skipped_t_ns", []):
                markers.append(dict(t_ns=t, kind="skipped", sensor=s.name, index=None))
            for g in an.get("bad_gaps", []):
                i = g.get("after_index")
                if i is not None and i < len(rows):
                    markers.append(dict(t_ns=rows[i]["t_ns"], kind="bad_gap", sensor=s.name, index=i))
    ts = [t for st in streams.values() for t in st["t_ns"]]
    return dict(t0_ns=min(ts) if ts else 0, t1_ns=max(ts) if ts else 0, streams=streams,
                markers=sorted(markers, key=lambda m: m["t_ns"]), notes=notes)


def scrub_step_ns(streams: Dict[str, dict], default_ns: int = 100_000_000) -> int:
    """The < / > step of the player: the median frame spacing of the first camera stream, else of the first stream with
    two rows (a run without a camera), else default_ns (100 ms, the player's earlier fixed step). (Was in the removed
    core/ultrasonic_player.py; unchanged.)"""
    cams = [s for s in streams.values() if s.get("type") == "camera" and len(s["t_ns"]) > 1]
    rest = [s for s in streams.values() if len(s["t_ns"]) > 1]
    for s in cams or rest:
        step = int(np.median(np.diff(s["t_ns"])))
        if step > 0:
            return step
    return int(default_ns)


def frame_at(stream: dict, t_ns: int) -> Optional[int]:
    """Index of the newest frame of a stream at or before t_ns (the scrubbed time); None before its first frame."""
    i = bisect.bisect_right(stream["t_ns"], t_ns) - 1
    return i if i >= 0 else None


# ---------------------------------------------------------------------------------------------------- trash
def _inside(p: Path, root: Path) -> bool:
    try:
        Path(p).resolve().relative_to(Path(root).resolve())
        return True
    except ValueError:
        return False


def move_to_trash(run_dir, workspace) -> Path:
    """Delete step 1 (restorable): workspace/runs/<name> -> workspace/trash/<name>."""
    run_dir, workspace = Path(run_dir), Path(workspace)
    if not _inside(run_dir, workspace / "runs"):
        raise ValueError(f"not a workspace run: {run_dir}")
    trash = workspace / "trash"
    trash.mkdir(parents=True, exist_ok=True)
    dst = trash / run_dir.name
    if dst.exists():
        dst = trash / f"{run_dir.name}_{int(time.time())}"
    shutil.move(str(run_dir), str(dst))
    (dst / ".trashed_from").write_text(str(run_dir) + "\n")
    return dst


def restore_from_trash(trashed, workspace) -> Path:
    trashed, workspace = Path(trashed), Path(workspace)
    if not _inside(trashed, workspace / "trash"):
        raise ValueError(f"not in the workspace trash: {trashed}")
    orig = trashed / ".trashed_from"
    dst = Path(orig.read_text().strip()) if orig.is_file() else workspace / "runs" / trashed.name
    if not _inside(dst, workspace / "runs") or dst.exists():
        dst = workspace / "runs" / trashed.name
    if dst.exists():
        raise FileExistsError(dst)
    shutil.move(str(trashed), str(dst))
    (dst / ".trashed_from").unlink(missing_ok=True)
    return dst


def delete_permanently(trashed, workspace) -> int:
    """Delete step 2 (own confirmation in the UI): only folders inside workspace/trash. Returns the bytes freed."""
    trashed, workspace = Path(trashed), Path(workspace)
    if not _inside(trashed, workspace / "trash") or trashed.resolve() == (workspace / "trash").resolve():
        raise ValueError(f"not a trashed run: {trashed}")
    n = dir_size(trashed)
    shutil.rmtree(trashed)
    return n


def list_trash(workspace) -> List[dict]:
    t = Path(workspace) / "trash"
    if not t.is_dir():
        return []
    return [dict(name=d.name, path=str(d), size=dir_size(d), status=run_status(d), lidar_over=lidar_over(d),
                 trashed=time.strftime("%Y-%m-%d %H:%M", time.localtime(d.stat().st_mtime)))
            for d in sorted(t.iterdir(), reverse=True) if d.is_dir()]


def rig_sensor_refusals(run_dir) -> list:
    """Why the rig copy of a recording cannot be opened today because of its sensor types (empty: it can, or there is
    no readable rig copy): one line per sensor of a type that is not in this version, with the same text as the rig
    loader gives (mybots_runtime.rig.sensor_types.rig_dict_refusals: radar and NVIDIA RTX Acoustic "Not available in
    v0.2.0. Planned for v0.3.0.", NVIDIA Physics Raycast removed; user decision 2026-12-22). A rig with cameras and a
    lidar only gives an empty list."""
    from mybots_runtime.rig import sensor_types
    rig = _json(Path(run_dir) / "rig.json")
    return sensor_types.rig_dict_refusals(rig) if isinstance(rig, dict) else []


def old_rig_notes(run_dir) -> list:
    """Notes for a recording whose rig breaks today's design-mount rules (offset, own angle, mount of another type, several
    lidars) or holds a sensor type that is not in this version (rig_sensor_refusals). The recording plays as it was
    recorded; its sensor positions are the recorded ones."""
    from mybots_runtime.rig.model import design_refusals
    rig = _json(Path(run_dir) / "rig.json")
    if not isinstance(rig, dict):
        return []
    notes = [f"Recorded with a rig that is no longer allowed: {w}. The recording plays as recorded (sensor positions as "
             f"recorded); the rig cannot be opened or re-run." for w in design_refusals(rig)]
    # review 2026-12-22 (3.1, should fix 1): said here, on the Recordings screen, not as a failed run after the click
    notes += [f"Recorded with a rig that cannot be opened in this version: {w} The camera and lidar streams play as "
              f"recorded; Re-run is not available for this recording." for w in rig_sensor_refusals(run_dir)]
    return notes


def rerun_args(run_dir) -> dict:
    """The inputs of a run, for 'Re-run with same inputs': its own rig copy, route, time of day, mode, driver."""
    d = Path(run_dir)
    s = _json(d / "summary.json") or {}
    m = _json(d / "manifest.json") or {}
    rt = _json(d / "route.json") or {}
    route = s.get("route") or m.get("route_id") or rt.get("name") or rt.get("id")
    # A run that failed before it started has no rig copy (acceptance run 2026-11-23): say so, never start with None
    missing = [x for x, ok in (("the run's rig copy (rig.json)", (d / "rig.json").is_file()), ("the route", bool(route))) if not ok]
    rig_doc = _json(d / "rig.json")
    from mybots_runtime.rig.model import design_refusals
    if isinstance(rig_doc, dict) and design_refusals(rig_doc):  # design-mount rules (2026-12-15): such a rig is refused
        missing.append("rig that can be loaded today (its rig uses a sensor offset, its own sensor angle, a mount of another type or more than one lidar)")
    refused = rig_sensor_refusals(d)                            # sensor types not in this version (2026-12-22): refused
    if refused:                                                 # before any run folder is made (the button is disabled
        missing.append("rig that can be opened in this version (" + "; ".join(refused) + ")")   # on `refused`)
    return dict(rig=str(d / "rig.json"), route=route, missing=missing, refused=refused,
                time_of_day=s.get("time_of_day") or m.get("time_of_day") or "day",
                mode="preview" if m.get("session_mode") == "preview" else "run",
                driver=s.get("driver") or "route",
                pins={k: v.get("tag") for k, v in (m.get("pins") or {}).items()},
                rig_sha256=(m.get("rig") or {}).get("sha256"))
