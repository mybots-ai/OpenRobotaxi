"""Phase 6 of a room run (offline, no Kit): every estimator on the recorded NVIDIA output with the per-physics-step
read-back (poses.npz), and CAL-F1 for every sensor. Pure python; called by runner.Runner after finalise, and runnable
on a finished run folder:

    python3 tools/v020/calibration/estimate.py <run_dir> --limits tools/v020/calibration/frozen_limits_rev8.json

Order (C38): checksums of every camera frame are written FIRST (thinning.write_checksums), then the estimators; the
camera estimator output holds every frame's detections ("all detections"). Thinning itself runs only after result.json
exists (thin_after_result, called by runner.main), so that its hash can be recorded.

Checks written (the rules' names; values only from the frozen limits file):
  CAL-F1:<sensor>     camera / lidar C15 gaps + C16 count; Raycast per head: read-step window, exact count, 0 invalid,
                      spacing 0.1 s +/- 1/1200 s, constant lag; Acoustic: NOT JUDGED (round 2 item 1), counts listed
  CAL-C:<camera>      P4, C21, C22, C23 (estimators/camera.py)
  CAL-L:<lidar>       only the reference lidar (OS1_REV7_128ch10hz1024res on r01_lidar_slot; rules CAL-L, plan C4b;
                      lead decision 2026-12-17 B4); any other lidar stream: state REPORTED, "no room rule" and the
                      reason (contract.room_lidar_rule, the table the Studio shows), CAL-F1 still checked.
                      C24, C25, C26 (estimators/lidar.py); C24's plane set without the planes removed by rule
                      (rule change 2026-12-17: the two hall liners and the three floor ChArUco boards, listed
                      "removed by rule: <reason>"); a plane under its floor on the FULL recording, per
                      scan with R2's scan counts (user decision 2026-12-17 option 3: walls >= 5 scans at 3000,
                      floor and boards every scan at 300; P2 collapsed scans skipped and listed by index as
                      r2_planes.py:61,66, a share over P2's <= 0.5 % per run reported), is MISSING (full and subsample counts listed), excluded
                      from the pose fit, status_text "incomplete: MISSING planes — report to the user" on a judged
                      run, and C24 is INCOMPLETE, never PASS (T2; rehearsal: state scrubbed, "missing" and
                      "incomplete" kept); CAL-P2 report per target (D5): rehearsal "rehearsal, not
                      judged", judged runs NOT JUDGED (exclusion over at most 3 sessions needs a session count)
                      [2026-12-22, rules section 20: that is the path WITHOUT --p2-exclusion (C5, rehearsals, the
                      judged C4b re-run of record). With p2_apply (runner --p2-exclusion; C4a and C4b) p2_screen
                      decides the exclusion from obj / matId only and writes estimates/p2_screening_<id>.json,
                      fsynced, BEFORE the plane counts and the fit; excluded: C24, C25, C26 are not computed and read
                      "not judged", CAL-F1 is still judged; not excluded: row P2 PASS; the kept evidence (object
                      table, one raw scan) is written for every session]
  CAL-U1:<head>       C30 per judged frame (authored rays x recorded pose), C31 coverage per pole
  CAL-U2:<head>       C33 (estimators/ultrasonic.py judge_acoustic_*)
Each part is computed on its own; an exception in one part makes that part NOT JUDGED with the error, never a crash.
A camera's CAL-F1 is its own part (camera_f1_part): a CAL-C exception does not drop it (user decision 2026-12-19 B).
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import shutil
import sys
import time
import traceback
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[2] / "packages" / "mybots_runtime"))
sys.path.append(str(HERE.parents[2] / "tests" / "sim"))    # m4_checks.collapsed_scans: P2, as r2_planes.py:61 (appended:
                                                           # never shadows this folder's modules)

import room_record as RR                                    # noqa: E402
from contract import compute_env, room_lidar_rule, scrub_states   # noqa: E402
import thinning                                             # noqa: E402
from estimators import camera as CE                         # noqa: E402
from estimators import lidar as LE                          # noqa: E402
from estimators import turntable as tt                      # noqa: E402
from estimators import ultrasonic as us                     # noqa: E402
import m4_checks as M4                                      # noqa: E402

LIDAR_POINT_BUDGET = 2_000_000    # points used for the lidar fit, drawn evenly from every scan of the turn (PROPOSED
                                  # method parameter: memory; never a limit). MISSING is decided on every point
                                  # (estimators/lidar.py full_crop_counts, per scan), not on this subsample


# ----------------------------------------------------------------------------------------------------- inputs
class Poses:
    """poses.npz (runner._write_poses): per physics step t_s, step, deck / chassis read-back, marks."""

    def __init__(self, run_dir):
        z = np.load(Path(run_dir) / "poses.npz", allow_pickle=False)
        self.z = {k: z[k] for k in z.files}
        self.t = self.z["t_s"]
        self.hz = round(1.0 / float(np.median(np.diff(self.t)))) if len(self.t) > 1 else 600
        self.step = self.z["step"].astype(int) if "step" in self.z else np.round(self.t * self.hz).astype(int)
        self.chassis_yaw_unwrapped = tt.unwrap_deg(self.z["chassis_yaw_deg"])
        self._look = None

    def mark(self, k):
        v = self.z.get(k)
        return None if v is None or not np.isfinite(float(v)) else float(v)

    def index_of_step(self, step) -> int:
        """Row of an exact physics step (raises if that step is not recorded: never a neighbour's pose)."""
        i = int(np.searchsorted(self.step, int(step)))
        if i >= len(self.step) or self.step[i] != int(step):
            raise KeyError(f"physics step {step} not in poses.npz")
        return i

    def head_at_step(self, step, mount) -> "us.HeadPose":
        """Head pose = chassis read-back of that exact step x the pinned mount pose."""
        i = self.index_of_step(step)
        return us.head_pose_world(self.z["chassis_pos"][i], self.z["chassis_quat_xyzw"][i], mount["translation_m"],
                                  mount["quaternion_wxyz"])

    def chassis_at_t(self, t_ns):
        if self._look is None:
            self._look = LE.chassis_pose_lookup(self.t, self.z["chassis_pos"], self.z["chassis_quat_xyzw"])
        R, p = self._look(np.atleast_1d(t_ns))
        return R, p

    def yaw_at_t(self, t_s):
        return np.interp(np.asarray(t_s, float), self.t, self.chassis_yaw_unwrapped)


def lidar_range_accuracy(profile: dict) -> dict:
    """rangeAccuracyM of the lidar profile the rig loads, read from the cached NVIDIA USD (offline asset cache, the
    file the Session builds the lidar from), as tools/gates/r5/g2_anyrate.py:297-310 reads
    `omni:sensor:Core:rangeAccuracyM` (lead order F4; not the extsDeprecated JSON). The profile's variant is SELECTED
    before reading (the Session creates the lidar with `variant=`, session.py:453-455): a string variant is looked up
    in the variant set that holds it. g2_anyrate's `_accuracy` selects only dict variants, so for a string variant it
    reads the default variant (OS1.usd default OS1_REV6_128ch10hz1024res, 0.03 m, where REV7 gives 0.025 m):
    reported to the lead, that file is not changed here."""
    from pxr import Usd
    from mybots_runtime import asset_cache as A
    from mybots_runtime.profiles import ProfileTable
    ver = profile.get("isaac") or "6.1.0"
    prof = ProfileTable.load(ver).get(profile.get("source", "isaac_rtx"), "lidar", profile["name"])
    if prof is None:
        raise ValueError(f"lidar profile {profile!r} not in the profile table {ver}")
    got = A.require(prof.raw["asset"], ver)
    if got.get("problem") or not got.get("path"):
        raise FileNotFoundError(f"{prof.raw['asset']}: not in the offline asset cache ({got.get('problem')})")
    st = Usd.Stage.Open(got["path"])
    var = prof.raw.get("variant")
    selected = {}
    for q in st.Traverse():
        vs = q.GetVariantSets()
        for n in vs.GetNames():
            want = var.get(n) if isinstance(var, dict) else (var if var in vs.GetVariantSet(n).GetVariantNames() else None)
            if want:
                vs.GetVariantSet(n).SetVariantSelection(want)
                selected[f"{q.GetPath()}:{n}"] = want
    if var and not selected:
        raise ValueError(f"{got['path']}: variant {var!r} not found")
    lid = [q for q in st.Traverse() if q.GetTypeName() == "OmniLidar"]
    if len(lid) != 1:
        raise ValueError(f"{got['path']}: {len(lid)} OmniLidar prims")
    a = lid[0].GetAttribute("omni:sensor:Core:rangeAccuracyM")
    if not a or a.Get() is None:
        raise ValueError(f"{got['path']}: no omni:sensor:Core:rangeAccuracyM")
    return dict(value=round(float(a.Get()), 6), attribute="omni:sensor:Core:rangeAccuracyM", prim=str(lid[0].GetPath()),
                usd=prof.raw["asset"], path=got["path"], sha256=got.get("sha256"), variant=selected)


def turn_window(P: Poses):
    """(step_start, step_cut, t_start, t_cut): the read-step window of CAL-F1 [step_start, step_cut)."""
    s0, s1 = P.mark("step_start"), P.mark("step_cut")
    if s0 is None or s1 is None:
        raise ValueError("no turn window: the cut at 360 deg did not happen (step_cut missing)")
    return int(s0), int(s1), int(s0) / P.hz, int(s1) / P.hz


# ----------------------------------------------------------------------------------------------------- CAL-F1
def f1_frames(frame_t_s, rate_hz, P: Poses, limits) -> dict:
    """C15 / C16 for a camera or lidar stream: frames with t in [t_start, t_cut)."""
    _, _, t0, t1 = turn_window(P)
    t = np.asarray(frame_t_s, float)
    t = t[(t >= t0) & (t < t1)]
    dur = t1 - t0
    speed = 360.0 / dur
    gap_lim = float(limits["F1_gap_periods"]) / float(rate_hz) * speed
    need = float(limits["F1_count_frac"]) * float(rate_hz) * dur
    yaw = P.yaw_at_t(t) - P.yaw_at_t(t0) if len(t) else np.zeros(0)
    gap = tt.coverage_gaps(yaw)
    dup = int(len(t) - len(np.unique(t)))
    ok = gap <= gap_lim and len(t) >= need and dup == 0
    return dict(state="PASS" if ok else "FAIL", frames=int(len(t)), count_min=need, largest_gap_deg=gap,
                gap_limit_deg=gap_lim, duplicates=dup, turn_s=dur, rate_hz=float(rate_hz))


def f1_raycast(rows, n_every: int, P: Poses, limits, invalid_reads=()) -> dict:
    """CAL-F1 Raycast (Alternative, round 2 item 1) by read step: [s_start, s_cut). rows = valid readings (index.jsonl,
    NVIDIA time in `nvidia_time_s` as S's us_record), invalid_reads = invalid_reads.jsonl."""
    s0, s1, _, _ = turn_window(P)
    win = [r for r in rows if s0 <= int(r["read_step"]) < s1]
    sched = [s for s in range(s0, s1) if s % n_every == 0]
    valid = win
    invalid = [r for r in invalid_reads if s0 <= int(r["read_step"]) < s1]
    steps = [int(r["read_step"]) for r in valid]
    exact = sorted(steps) == sched
    times = np.asarray([r["nvidia_time_s"] for r in valid], float)
    sp = np.diff(times)
    nominal, tol = float(limits["F1_raycast_spacing_s"]), float(limits["F1_raycast_spacing_tol_s"])
    spacing_ok = bool(len(sp) and np.all(np.abs(sp - nominal) <= tol))
    lags = sorted({int(r["read_step"]) - int(round(r["nvidia_time_s"] * P.hz)) for r in valid})
    ok = exact and not invalid and spacing_ok and len(lags) == 1
    return dict(state="PASS" if ok else "FAIL", scheduled=len(sched), valid=len(valid), invalid=len(invalid),
                exact_count=exact, spacing_ok=spacing_ok,
                spacing_min_s=float(sp.min()) if len(sp) else None, spacing_max_s=float(sp.max()) if len(sp) else None,
                lags=lags, window_steps=[s0, s1])


# ----------------------------------------------------------------------------------------------------- per sensor type
def _streams(run_dir):
    for d in sorted((Path(run_dir) / "sensors").glob("*/meta.json")):
        yield d.parent.name, json.loads(d.read_text())


def _dump(path, obj, rehearsal: bool, **kw) -> None:
    """Write an estimator output file; with --rehearsal every PASS / FAIL state is replaced first (plan section 13; C8
    F3: the files held 4 / 2 and 20 / 8 PASS / FAIL states). Written before thinning, so the sha256 that
    thinning_log.json pins is the scrubbed file's."""
    path = Path(path)
    path.parent.mkdir(exist_ok=True)
    if isinstance(obj, dict) and "compute_env" not in obj:     # rules section 20.15 point 1 (a copy: obj is unchanged)
        obj = dict(obj, compute_env=compute_env())
    if rehearsal:
        obj = scrub_states(json.loads(json.dumps(obj, default=float)))
    path.write_text(json.dumps(obj, default=float, **kw))


def camera_part(run_dir, sid, meta, P: Poses, limits, targets, rehearsal: bool = False) -> dict:
    from mybots_runtime.recording import load_index, read_image
    _, rows = load_index(run_dir, sid)
    d = Path(run_dir) / "sensors" / sid
    table = CE.world_tag_table(targets)
    _, _, t0, t1 = turn_window(P)
    dets, frames_out, ch, used_rows = [], [], [], []
    for r in rows:
        det = CE.detect(read_image(d / r["file"]), table)
        frames_out.append(dict(i=r["i"], t_ns=r["t_ns"], file=r["file"], labels=det["labels"],
                               points_px=det["points_px"].round(3).tolist(),
                               points_world=det["points_world"].round(6).tolist()))
        t = r["t_ns"] * 1e-9
        if t0 <= t < t1:
            R, p = P.chassis_at_t([r["t_ns"]])
            dets.append(det)
            ch.append((R[0], p[0]))
            used_rows.append(r["i"])
    model = CE.authored_model(meta["intrinsics"])
    res = CE.judge(dets, ch, model, meta["extrinsic"], limits)
    out_path = Path(run_dir) / "estimates" / f"camera_{sid}.json"
    _dump(out_path, dict(schema="mybots.calibration.camera_estimate/1", sensor_id=sid,
                         intrinsics="authored (meta.json), never fitted", frames=frames_out,
                         turn_frames=used_rows, result=res), rehearsal)
    res["estimator_output"] = str(out_path.relative_to(run_dir))
    states = [res["P4"]["state"], res["authored"]["C21"]["state"], res["authored"]["C22"]["state"],
              res.get("C23", {}).get("state", "NOT JUDGED")]
    res["state"] = _worst(states)
    return res


# [2026-12-22: still written by every run WITHOUT --p2-exclusion (C5, and it is in the judged C4b result of record);
# with --p2-exclusion the exclusion is applied (p2_screen below, rules section 20) and this reason is not written]
P2_JUDGED_REASON = ("CAL-P2 judged path not wired: the rule excludes the session for this lidar and repeats it, at most 3 "
                    "sessions per lidar (C2 / C3 rows); the runner keeps no session count across runs, and building one "
                    "needs more than the rule text. The report below is computed; no exclusion is applied")


def camera_f1_part(run_dir, sid, meta, P: Poses, limits) -> dict:
    """CAL-F1 (C15 / C16) of a camera stream, computed on its own (user decision 2026-12-19 B: an exception in CAL-C,
    e.g. the 9a-4 C23 TypeError of C8 heavy's owl, must not drop the frame-coverage check). Uses the index only."""
    from mybots_runtime.recording import load_index
    _, rows = load_index(run_dir, sid)
    return f1_frames([r["t_ns"] * 1e-9 for r in rows], meta["rate_hz"], P, limits)


def p2_part(run_dir, sid, meta, rows, t0, t_end, targets, p2_bindings, limits, rehearsal: bool) -> dict:
    """D5: CAL-P2 report for one lidar (estimators/lidar.py p2_report) on every return of the turn's scans (not the
    fit's subsample), from the recorded matId / obj columns and sensors/<id>/<id>_objects.json. Report only."""
    cols = list((meta.get("points") or {}).get("columns") or [])
    state = "rehearsal, not judged" if rehearsal else "NOT JUDGED"
    if "matId" not in cols or "obj" not in cols:
        return dict(state="NOT JUDGED", reason="no matId / obj columns in this recording (recorded since D5)")
    d = Path(run_dir) / "sensors" / sid
    tab = d / f"{sid}_objects.json"
    if not tab.is_file():
        return dict(state="NOT JUDGED", reason=f"{tab.name} missing")
    import lidar_objid as LO
    objects = LO.load_objects(tab)
    im, io = cols.index("matId"), cols.index("obj")
    counts = {}
    for r in rows:
        if not (t0 <= r["t_ns"] * 1e-9 < t_end):
            continue
        a = np.load(d / r["file"])
        if not len(a):
            continue
        pair, n = np.unique(np.c_[a[:, io], a[:, im]].astype(np.int64), axis=0, return_counts=True)
        for (k, m), c in zip(pair.tolist(), n.tolist()):
            counts[(k, m)] = counts.get((k, m), 0) + c
    rep = LE.p2_report(counts, objects, LE.p2_targets(targets), p2_bindings or {}, LE.load_nonvisual_spec(),
                       float(limits["P2_dominant_share"]))
    rep.update(state=state, reason="rehearsal, not judged: report only" if rehearsal else P2_JUDGED_REASON,
               objects_table=tab.name, window_s=[t0, t_end],
               returns_without_object=int(sum(c for (k, _), c in counts.items() if k < 0)),
               expected_source="non-visual material bound on the run stage (room load) -> "
                               f"{LE.NONVISUAL_JSON}; base + coating << 8 (non_visual_material.py:255-258)")
    return rep


# ------------------------------------------------------------------------------- CAL-P2 screening (rules section 20)
OBJECTS_HIT_SCHEMA = "mybots.calibration.objects_hit/1"
P2_EVIDENCE_SCHEMA = "mybots.calibration.p2_evidence/1"
KEPT_SCAN_RULE = ("rules section 20.4, fixed before any run: the scans of the turn window in index order; start at the "
                  "middle one (element len // 2); the first scan at or after it that is neither collapsed nor "
                  "incomplete in the index; if none, the nearest such scan before it; if none at all: stop")


def sha256_file(path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for b in iter(lambda: fh.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def write_once(path, data: bytes) -> None:
    """Create `path` (it must not exist: O_EXCL), write, fsync the file and its folder. A decision or evidence file
    is written once per session and never replaced."""
    path = Path(path)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    try:
        view = memoryview(data)
        while view:
            view = view[os.write(fd, view):]
        os.fsync(fd)
    finally:
        os.close(fd)
    dfd = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(dfd)
    finally:
        os.close(dfd)


def _utc_now() -> str:
    t = time.time()
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.gmtime(t)) + f".{int((t % 1) * 1e6):06d}Z"


def kept_scan_row(window_rows: list) -> dict:
    """The one scan kept as evidence (KEPT_SCAN_RULE; rules section 20.4). Raises when the window has no scan that is
    neither collapsed nor incomplete."""
    def clean(r):
        return not r.get("collapsed") and not r.get("incomplete")
    mid = len(window_rows) // 2
    for r in window_rows[mid:]:
        if clean(r):
            return r
    for r in reversed(window_rows[:mid]):
        if clean(r):
            return r
    raise ValueError("kept scan: no scan of the turn window is neither collapsed nor incomplete (rules section 20.4)")


def objects_hit_table(sid, objects_doc: dict, counts_all: dict, counts_win: dict, isum: dict, targets_with_roles: list,
                      spec: dict, facts: dict) -> dict:
    """The kept object table (rules section 20.4): one row per object with at least one return in any scan."""
    by_index = {int(r["index"]): r for r in objects_doc.get("objects", [])}
    per = {}
    for (k, m), n in counts_all.items():
        per.setdefault(int(k), {})[int(m)] = int(n)
    rows = []
    for k in sorted(per):
        o = by_index.get(k) or {}
        path = o.get("path")
        binds = o.get("nonvisual") or []
        ids = sorted({e for e in (LE.expected_matid(b, spec)[0] for b in binds) if e is not None})
        notes = [LE.expected_matid(b, spec)[1] for b in binds if LE.expected_matid(b, spec)[0] is None]
        n = sum(per[k].values())
        tot_i = sum(isum.get((k, m), 0.0) for m in per[k])
        row = dict(index=k, objId=o.get("stable_id"), prim_path=path,
                   expected_matid=ids[0] if len(ids) == 1 else None,
                   matids={str(m): c for m, c in sorted(per[k].items())},
                   matids_in_window={str(m): int(c) for (kk, m), c in sorted(counts_win.items()) if int(kk) == k},
                   returns=n, mean_intensity=(tot_i / n) if n else None,
                   mean_intensity_by_matid={str(m): isum.get((k, m), 0.0) / c for m, c in sorted(per[k].items()) if c},
                   p2_role=None, p2_name=None)
        if len(ids) != 1:
            row["expected_note"] = ((f"{len(ids)} expected IDs {ids}" if ids else "no expected ID")
                                    + (f"; {notes}" if notes else "")
                                    + ("" if k in by_index else "; object not in the objects table"))
        for t in targets_with_roles:
            if LE._under(path, t["prefix"]):
                row["p2_role"], row["p2_name"] = t["role"], t["name"]
                break
        rows.append(row)
    return dict(schema=OBJECTS_HIT_SCHEMA, sensor_id=sid, rule="CALIBRATION_PASS_RULES_DRAFT.md section 20.4",
                objId_note="objId = the stable_id of the session's objects table (NVIDIA stable-id-map); index = the "
                           "value of the scan column obj (local index into that table; -1 = objId not read)",
                expected_source="non-visual material bound to the object's prim (objects table `nonvisual`) -> "
                                f"{LE.NONVISUAL_JSON}; base + coating << 8",
                mean_intensity_note="mean of the scan column intensity over the object's returns in all scans; kept as "
                                    "evidence only, never read by the screening decision",
                returns=int(sum(counts_all.values())),
                returns_without_object=int(sum(c for (k, _), c in counts_all.items() if k < 0)),
                objects=rows, **facts)


def p2_screen(run_dir, sid, meta, rows, fit_rows, t0, t_end, targets, p2_bindings, limits, out_dir=None,
              spec=None, poses=None, design=None) -> dict:
    """CAL-P2 screening of one session, BEFORE anything of C24 - C26 is computed (rules section 20.7; user 2026-12-22,
    fourth message, point 6, relayed by the lead: "decide exclusion from matId and objId only, write the decision to
    disk before computing C24-C26").
    1. one pass over every scan of the index: {(obj, matId): returns} over the turn window t0 <= t < t_end (the window
       of p2_part) from the columns obj and matId only; kept apart in the same pass, for the object table only: the
       same counts over all scans and the intensity sum per (obj, matId);
    2. LE.p2_report + LE.p2_decision (20 targets; report-only panels never exclude);
    3. the decision file estimates/p2_screening_<id>.json, canonical JSON, written once (O_EXCL), fsynced with its
       folder, read back, sha256 taken. It holds nothing that depends on x, y, z, intensity or the wall clock (it
       does hold `window_s`, the turn window's two marks in recording time, listed with its `inputs`);
    4. the kept evidence (rules section 20.4): estimates/objects_hit_<id>.json and one complete raw scan, copied byte
       for byte (kept_scan_row);
    5. the evidence manifest estimates/p2_evidence_<id>.json (sha256 and size of decision, object table, kept scan,
       objects table), written once, fsynced.
    A failure in 3 to 5 raises (lidar_part's caller makes the check NOT JUDGED; the session gate stops). out_dir (an
    offline regression check into a scratch folder): every write goes there, and a decision file already in the run
    folder must equal the new one byte for byte.
    Returns without an object ID or without a facet (rules section 20.15 point 3, user 2026-12-22 evening): with
    `poses` (poses.npz arrays t_s, chassis_pos, chassis_quat_xyzw) and `design` (the mount the C24 crops use) given,
    the window's returns whose obj is < 0, not in the objects table, objId 0 / no prim path ("no_object"), or on the
    mesh of a target that has facet subsets ("no_facet") are given by position to the 20 planes
    (LE.assign_by_position at the design pose, as the C24 counts and the fit's first crop) and counted there as WRONG
    in the C2 share (LE.p2_report `unattributed`); those in no crop are listed (decision `unattributed`) and kept in
    memory for lidar_part's check whether the fit could use them. The decision then depends on position for this
    assignment only (user's words); intensity, pose fit and plane fit still never enter it. Without poses / design
    (unit tests of the earlier steps) no return is assigned and the decision says so (`unattributed.applied` false)."""
    run_dir = Path(run_dir)
    d = run_dir / "sensors" / sid
    est = Path(out_dir or run_dir) / "estimates"
    est.mkdir(parents=True, exist_ok=True)
    cols = list((meta.get("points") or {}).get("columns") or [])
    tab = d / f"{sid}_objects.json"
    share = float(limits["P2_dominant_share"])
    win = [r for r in rows if t0 <= r["t_ns"] * 1e-9 < t_end]
    in_win = {r["i"] for r in win}
    problems = []
    outside = [r["i"] for r in fit_rows if r["i"] not in in_win]
    if outside:
        problems.append(f"{len(outside)} scan(s) the pose fit would use lie outside the screened turn window (first "
                        f"index {outside[0]})")
    have_cols = "matId" in cols and "obj" in cols
    if not have_cols:
        problems.append("no matId / obj columns in this recording")
    if not tab.is_file():
        problems.append(f"{tab.name} missing")
    counts_win, counts_all, isum = {}, {}, {}
    import lidar_objid as LO
    objects = LO.load_objects(tab) if tab.is_file() else {}
    spec = LE.load_nonvisual_spec() if spec is None else spec    # a test may give the two NVIDIA tables directly
    tl = LE.p2_targets(targets, with_roles=True)
    # rules section 20.15 point 3: which object indices carry no object ID or no facet, and the 20 planes by position
    un_apply = poses is not None and design is not None and have_cols and tab.is_file()
    obj_rows = json.loads(tab.read_text()).get("objects", []) if tab.is_file() else []
    parents = {t["parent"] for t in tl if t.get("parent")}
    kind_of = {}
    for o in obj_rows:
        if o.get("path") is None or str(o.get("stable_id")) in ("0", "", "None"):
            kind_of[int(o["index"])] = "no_object"
        elif o.get("path") in parents:
            kind_of[int(o["index"])] = "no_facet"
    un_planes = LE.c24_plane_set(LE.planes_from_targets(targets))[0] if un_apply else []
    un_names = [pl["name"] for pl in un_planes]
    un_assigned = {n: {k: 0 for k in LE.P2_UNATTRIBUTED_KINDS} for n in un_names}
    un_tot = {k: dict(returns_in_window=0, assigned=0, unassignable=0) for k in LE.P2_UNATTRIBUTED_KINDS}
    un_multi, un_list, un_pts, un_t = 0, {}, [], []
    look = None
    # code per object index: 0 attributed, 1 no_object, 2 no_facet; an index < 0 or not in the table: no_object
    n_codes = max([int(o["index"]) for o in obj_rows] + [-1]) + 1
    codes = np.ones(n_codes, np.int8)
    for o in obj_rows:
        codes[int(o["index"])] = {"no_object": 1, "no_facet": 2}.get(kind_of.get(int(o["index"])), 0)
    if un_apply:
        look = LE.chassis_pose_lookup(poses["t_s"], poses["chassis_pos"], poses["chassis_quat_xyzw"])
        Re0 = LE.quat_wxyz_to_matrix(design["quaternion_wxyz"])
        te0 = np.asarray(design["translation_m"], float)
    if have_cols:
        im, io = cols.index("matId"), cols.index("obj")
        ii = cols.index("intensity") if "intensity" in cols else None
        for r in rows:
            a = np.load(d / r["file"])
            if not len(a):
                continue
            if un_apply and r["i"] in in_win:
                ob = a[:, io].astype(np.int64)
                ok = (ob >= 0) & (ob < n_codes)
                code = np.ones(len(ob), np.int8)
                code[ok] = codes[ob[ok]]
                sel = code != 0
                if sel.any():
                    sub = a[sel]
                    W = LE.to_world(sub[:, :3].astype(float), *look(r["t_ns"] + sub[:, 4].astype(float)), Re0, te0)
                    m = LE.assign_by_position(W, un_planes)
                    hit = m.any(axis=1)
                    un_multi += int((m.sum(axis=1) > 1).sum())
                    ks = np.where(code[sel] == 2, "no_facet", "no_object")
                    for kd in LE.P2_UNATTRIBUTED_KINDS:
                        kk = ks == kd
                        un_tot[kd]["returns_in_window"] += int(kk.sum())
                        un_tot[kd]["assigned"] += int((kk & hit).sum())
                        un_tot[kd]["unassignable"] += int((kk & ~hit).sum())
                        for j, n in enumerate(un_names):
                            un_assigned[n][kd] += int((kk & m[:, j]).sum())
                    if (~hit).any():
                        miss = sub[~hit]
                        un_pts.append(miss[:, :3].astype(float))
                        un_t.append(r["t_ns"] + miss[:, 4].astype(float))
                        for (k, mm, kd) in zip(miss[:, io].astype(np.int64).tolist(),
                                               miss[:, im].astype(np.int64).tolist(), ks[~hit].tolist()):
                            e = un_list.setdefault((int(k), int(mm), kd), [0, set()])
                            e[0] += 1
                            e[1].add(int(r["i"]))
            pair, inv, n = np.unique(np.c_[a[:, io], a[:, im]].astype(np.int64), axis=0, return_inverse=True,
                                     return_counts=True)
            keys = [(int(k), int(m)) for k, m in pair.tolist()]
            in_window = r["i"] in in_win
            for key, c in zip(keys, n.tolist()):
                counts_all[key] = counts_all.get(key, 0) + c
                if in_window:                               # the decision's counts: obj and matId only
                    counts_win[key] = counts_win.get(key, 0) + c
            if ii is not None:                              # evidence only (object table), never the decision
                sums = np.bincount(np.asarray(inv).reshape(-1), weights=a[:, ii].astype(np.float64),
                                   minlength=len(keys))
                for key, v in zip(keys, sums.tolist()):
                    isum[key] = isum.get(key, 0.0) + v
    by_index = {int(o["index"]): o for o in obj_rows}
    unatt = dict(applied=bool(un_apply), rule=LE.P2_UNATTRIBUTED_RULE,
                 pose="design mount pose (meta.json extrinsic), de-skewed with poses.npz, as the C24 counts" if un_apply
                 else None,
                 totals=un_tot, assigned_by_plane=un_assigned, in_more_than_one_crop=un_multi,
                 unassignable=[dict(index=k, objId=(by_index.get(k) or {}).get("stable_id"),
                                    prim_path=(by_index.get(k) or {}).get("path"), matId=mm, kind=kd, returns=v[0],
                                    scans=len(v[1]), first_scan=min(v[1]))
                               for (k, mm, kd), v in sorted(un_list.items())],
                 note=None if un_apply else "not applied: no poses / design mount given (no return assigned)")
    rep = LE.p2_report(counts_win, objects, tl, p2_bindings or {}, spec, share,
                       unattributed={n: sum(v.values()) for n, v in un_assigned.items()} if un_apply else None)
    for t in tl:
        rep["targets"][t["name"]]["role"] = t["role"]
    facts = dict(window_s=[t0, t_end], scans_in_window=len(win), returns_in_window=int(sum(counts_win.values())),
                 returns_without_object=int(sum(c for (k, _), c in counts_win.items() if k < 0)),
                 objects_table=tab.name, objects_table_sha256=sha256_file(tab) if tab.is_file() else None)
    if un_apply:
        facts["unattributed"] = unatt
        facts["inputs"] = list(LE.P2_DECISION_INPUTS) + [LE.P2_UNATTRIBUTED_INPUT]
    dec = LE.p2_decision(rep, {t["name"]: (t["role"], t.get("report_only_reason")) for t in tl}, sid, share,
                         int(limits["P2_max_sessions"]), problems, facts)
    data = (json.dumps(dec, sort_keys=True, indent=1) + "\n").encode()
    dec_path = est / f"p2_screening_{sid}.json"
    in_run = run_dir / "estimates" / dec_path.name
    if out_dir is not None and in_run.is_file() and in_run.read_bytes() != data:
        raise ValueError(f"{dec_path.name}: the decision computed now differs from the session's own decision file "
                         f"{in_run} (a session is decided once)")
    write_once(dec_path, data)                              # FileExistsError: never decided twice in place
    if dec_path.read_bytes() != data:
        raise OSError(f"{dec_path}: read back differs from what was written")
    out = dict(report=rep, decision=dec, decision_file=f"estimates/{dec_path.name}",
               decision_sha256=hashlib.sha256(data).hexdigest(), decision_written_utc=_utc_now(),
               evidence_file=None, evidence_sha256=None, unattributed=unatt,
               unassignable_points=(np.concatenate(un_pts) if un_pts else np.zeros((0, 3)),
                                    np.concatenate(un_t) if un_t else np.zeros(0)))
    if not have_cols or not tab.is_file():
        return out                                          # "cannot decide": no evidence can be built; nothing deleted
    obj_path = est / f"objects_hit_{sid}.json"
    table = objects_hit_table(sid, json.loads(tab.read_text()), counts_all, counts_win, isum, tl, spec,
                              dict(scans=len(rows), window_s=[t0, t_end],
                                   objects_table=dict(name=tab.name, sha256=facts["objects_table_sha256"])))
    write_once(obj_path, (json.dumps(table, indent=1) + "\n").encode())
    k = kept_scan_row(win)
    src = d / k["file"]
    kept = est / f"kept_scan_{sid}_{Path(k['file']).name}"
    if kept.exists():
        raise FileExistsError(str(kept))
    shutil.copyfile(src, kept)
    with open(kept, "rb") as fh:
        os.fsync(fh.fileno())
    if sha256_file(kept) != sha256_file(src):
        raise OSError(f"{kept}: the copy differs from its source scan {src}")

    def entry(pth):
        return dict(file=f"estimates/{pth.name}", sha256=sha256_file(pth), bytes=pth.stat().st_size)
    man = dict(schema=P2_EVIDENCE_SCHEMA, sensor_id=sid, rule="CALIBRATION_PASS_RULES_DRAFT.md section 20.4",
               compute_env=compute_env(),
               decision=entry(dec_path), objects_hit=entry(obj_path),
               kept_scan=dict(entry(kept), source=f"sensors/{sid}/{k['file']}", source_index=int(k["i"]),
                              columns=cols, rule=KEPT_SCAN_RULE,
                              obj_column="local index into the objects table (kept: objects_table below), which holds "
                                         "the stable objId and the prim path; the scan is not rewritten"),
               objects_table=dict(file=f"sensors/{sid}/{tab.name}", sha256=facts["objects_table_sha256"],
                                  bytes=tab.stat().st_size))
    man_path = est / f"p2_evidence_{sid}.json"
    mdata = (json.dumps(man, sort_keys=True, indent=1) + "\n").encode()
    write_once(man_path, mdata)
    out.update(evidence_file=f"estimates/{man_path.name}", evidence_sha256=hashlib.sha256(mdata).hexdigest())
    return out


def _p2_row(scr: dict, state: str, reason, **extra) -> dict:
    """Row P2 of a session run with the screening applied: the report, the decision's lists and the file checksums."""
    dec = scr["decision"]
    return dict(scr["report"], state=state, reason=reason, applied=True, excluded=dec["excluded"],
                decision=dec["decision"], excluded_by=dec["excluded_by"], report_only_wrong=dec["report_only_wrong"],
                undecided=dec["undecided"], problems=dec["problems"], decision_file=scr["decision_file"],
                decision_sha256=scr["decision_sha256"], evidence_file=scr["evidence_file"],
                evidence_sha256=scr["evidence_sha256"], decision_written_utc=scr["decision_written_utc"],
                objects_table=dec["objects_table"], window_s=dec["window_s"],
                returns_without_object=dec["returns_without_object"], max_sessions=dec["max_sessions"],
                unattributed=scr.get("unattributed"),
                rule=LE.P2_RULE,
                expected_source="non-visual material bound on the run stage (room load) -> "
                                f"{LE.NONVISUAL_JSON}; base + coating << 8 (non_visual_material.py:255-258)", **extra)


def _lidar_not_fitted(scr: dict, f1: dict) -> dict:
    """CAL-L of a session the screening excluded (or could not decide): C24, C25, C26 are NOT computed; each row holds
    exactly state / value / reason. CAL-F1 is judged as in every session (user 2026-12-22, fifth message, B3)."""
    dec = scr["decision"]
    excluded = dec["decision"] == "excluded"
    why = LE.P2_EXCLUDED_REASON if excluded else LE.P2_CANNOT_DECIDE_REASON
    names = dec["excluded_by"] if excluded else sorted(dec["undecided"]) + dec["problems"]
    row = dict(state="NOT JUDGED", value=LE.NOT_JUDGED_VALUE, reason=why)
    return dict(state="NOT JUDGED", reason=why + ": " + ", ".join(str(n) for n in names),
                excluded_by_rule="CAL-P2" if excluded else None, C24=dict(row), C25=dict(row), C26=dict(row),
                P2=_p2_row(scr, "NOT JUDGED", why, unassignable_fit_check=dict(
                    used=None, reason="not computed: no pose fit in a session the screening did not let through")),
                P3=dict(state="NOT JUDGED", reason="C4: reflectance not judged in v0.2.0"), F1=f1,
                missing=None, not_used=None, planes_in_fit=None, status_text=None, collapsed_scans=None,
                not_computed=["C24", "C25", "C26", "missing planes", "pose fit", "collapsed scans"])


def lidar_part(run_dir, sid, meta, P: Poses, limits, targets, rehearsal: bool = False, p2_bindings=None,
               reference=None, p2_apply: bool = False, out_dir=None) -> dict:
    """CAL-L of one reference-lidar stream. The pose everything is judged against is meta.json `extrinsic`: the
    NOMINAL design mount the session recorded from the vehicle release (sim/session.py: sensor_extrinsic(m.translation_m,
    m.quaternion_wxyz) with m = vehicle.mounts[s.mount]); nothing else of the run folder gives this function a pose
    (not `extrinsic_usd_check`, not `rtx_prim`, no prim pose, no shift, seed or proof file).
    `reference` (None in every room run; given only by the hidden-shift proof's step 2, which judges against design +
    shift): C24 / C25 / C26 are then judged against `reference`, while the coarse stage's search and its "beyond the
    limits" comparison stay on meta.json `extrinsic` (user condition 2026-12-21: measured against the nominal design
    mount only; estimators/lidar.py fit_pose_coarse `nominal`)."""
    design = meta["extrinsic"] if reference is None else reference
    nominal = None if reference is None else meta["extrinsic"]
    from mybots_runtime.recording import load_index
    _, rows = load_index(run_dir, sid)
    d = Path(run_dir) / "sensors" / sid
    _, _, t0, t1 = turn_window(P)
    turn_rows = [r for r in rows if t0 <= r["t_ns"] * 1e-9 and (r["t_ns"] + r.get("scan_period_ns", 1e8)) * 1e-9 < P.t[-1]]
    est_dir = Path(out_dir or run_dir) / "estimates"
    scr = None
    if p2_apply:
        # rules section 20.7: the exclusion is decided and on disk BEFORE the plane counts and the fit below. Excluded
        # (or cannot decide): nothing of C24 - C26 is computed; CAL-F1 is judged in every session (fifth message, B3)
        # rules 20.15 point 3: the assignment by position uses the recorded chassis poses and the NOMINAL mount
        # (meta.json extrinsic; never the `reference` of the hidden-shift proof's step 2)
        p2_poses = dict(t_s=P.t, chassis_pos=P.z["chassis_pos"], chassis_quat_xyzw=P.z["chassis_quat_xyzw"])
        p2_mount = design if nominal is None else nominal
        scr = p2_screen(run_dir, sid, meta, rows, turn_rows, t0, t1, targets, p2_bindings, limits, out_dir, None,
                        p2_poses, p2_mount)
        if scr["decision"]["decision"] != "not excluded":
            res = _lidar_not_fitted(scr, f1_frames([r["t_ns"] * 1e-9 for r in rows], meta["rate_hz"], P, limits))
            _dump(est_dir / f"lidar_{sid}.json", res, rehearsal, indent=1)
            return res
        fit_started_utc = _utc_now()
    # P2 (docs/CRITERION_PROPOSALS.md, APPROVED 2026-11-22): collapsed scans are excluded from the geometry tests and
    # listed by index; the same function and skip as R2 (tools/gates/r2_planes.py:61,66). Computation fix 2026-12-17
    # (aligns with the R2 source and approved P2; floors unchanged): skipped in the MISSING counts and the fit.
    bad = set(M4.collapsed_scans(run_dir, sid))
    per_scan = max(1, LIDAR_POINT_BUDGET // max(1, sum(r["i"] not in bad for r in turn_rows)))
    rng = np.random.default_rng(0)
    scans = []
    poses = dict(t_s=P.t, chassis_pos=P.z["chassis_pos"], chassis_quat_xyzw=P.z["chassis_quat_xyzw"])
    # C24 plane set: rule change, user decision 2026-12-17 (before any judged run; limits unchanged): planes the
    # geometric visibility check shows cannot reach their floor are removed (not judged, not MISSING, not fitted) and
    # listed as "removed by rule: <reason>" (estimators/lidar.py REMOVED_BY_RULE, c24_plane_set)
    planes, removed = LE.c24_plane_set(LE.planes_from_targets(targets))
    collapsed = LE.collapsed_report(bad, len(rows), [r["i"] for r in turn_rows])

    def every_scan():
        """One pass over the turn: each FULL non-collapsed scan goes to the MISSING count (C8 review item 2: the
        floors are per-scan counts at their source, decided on every point, not on the subsample), then is subsampled
        for the fit. Collapsed scans are passed on unread (row only) so full_crop_counts lists them, never counted."""
        for r in turn_rows:
            if r["i"] in bad:
                yield r, np.zeros((0, 5))
                continue
            a = np.load(d / r["file"])
            yield r, a
            if len(a) > per_scan:
                a = a[np.sort(rng.choice(len(a), per_scan, replace=False))]
            scans.append((r, a))
    full = LE.full_crop_counts(every_scan(), poses, planes, design, collapsed=bad)
    ra = lidar_range_accuracy(meta.get("profile") or {})

    def full_counts_at(pose):
        """Coarse stage only (estimators/lidar.py docstring item 7; user order 2026-12-21, C5 point 14): the same
        per-scan count of EVERY point as `full`, at the coarse pose instead of the design pose. A second pass over
        the recorded scans; called only when C24 at the design pose is not PASS and the coarse search found a pose
        beyond the C25 / C26 limits from the design pose (the only case in which the coarse pose is used).
        The fit subsample `scans` and its random draw are not touched."""
        return LE.full_crop_counts(((r, np.zeros((0, 5)) if r["i"] in bad else np.load(d / r["file"]))
                                    for r in turn_rows), poses, planes, pose, collapsed=bad)
    res = LE.fit_pose_coarse(scans, poses, planes, design, ra["value"], limits, full_counts=full,
                             removed_by_rule=removed, full_counts_at=full_counts_at, nominal=nominal)
    res["full_counts"] = dict(scans=full["scans"], points=full["points"], collapsed_skipped=full["collapsed_skipped"],
                              basis=full["basis"])
    res["collapsed_scans"] = collapsed
    res["C24"]["collapsed_scans"] = dict(indices_in_turn=full["collapsed_skipped"], note=collapsed["note"])
    res["range_accuracy"] = ra
    res["points_used_per_scan_max"] = per_scan
    res["scans_used"] = len(scans)
    if scr is not None:                # screening applied and not excluded: row P2 PASS (rules section 20)
        # rules section 20.15 point 3: "If the fit used any of them, stop and report." The returns without an object
        # ID or facet that no plane's crop held at the design pose (listed in the decision) are checked against the
        # fit's crops at every pose it cropped at; any one of them inside: row P2 state STOP (the session gate stops,
        # the queue does not relaunch), and the report estimates/p2_unassigned_in_fit_<id>.json is written once
        up, ut = scr["unassignable_points"]
        use = LE.fit_use_of_points(up, ut, poses, planes, res, design)
        if use["used"]:
            rep_path = est_dir / f"p2_unassigned_in_fit_{sid}.json"
            write_once(rep_path, (json.dumps(dict(sensor_id=sid, reason=LE.P2_FIT_USED_UNASSIGNED, check=use,
                                                  unassignable=scr["unattributed"]["unassignable"]),
                                             sort_keys=True, indent=1) + "\n").encode())
            res["P2"] = _p2_row(scr, "STOP", LE.P2_FIT_USED_UNASSIGNED, fit_started_utc=fit_started_utc,
                                unassignable_fit_check=use, unassignable_fit_report=f"estimates/{rep_path.name}")
        else:
            res["P2"] = _p2_row(scr, "PASS", None, fit_started_utc=fit_started_utc, unassignable_fit_check=use)
    else:
        res["P2"] = _guard(f"P2 {sid}", p2_part, run_dir, sid, meta, rows, t0, t1, targets, p2_bindings, limits,
                           rehearsal)
    res["P3"] = dict(state="NOT JUDGED", reason="C4: reflectance not judged in v0.2.0")
    res["F1"] = f1_frames([r["t_ns"] * 1e-9 for r in rows], meta["rate_hz"], P, limits)
    res["state"] = _worst([res["C24"]["state"], res["C25"]["state"], res["C26"]["state"]])
    # user decision 2026-12-17: a judged result with any MISSING plane carries LE.STATUS_MISSING ("incomplete: MISSING
    # planes — report to the user"), never PASS; rehearsal: no status text (null), the missing list stays visible
    if rehearsal:
        res["C24"]["status_text"] = None
    res["status_text"] = res["C24"].get("status_text")
    _dump(est_dir / f"lidar_{sid}.json", res, rehearsal, indent=1)
    return res


def no_room_rule_part(run_dir, sid, meta, P: Poses, limits) -> dict:
    """A lidar stream the room has no rule for (contract.room_lidar_rule: not the reference OS1 on r01_lidar_slot):
    no CAL-L / C24 / P2, state REPORTED (listed, not judged: contract.combine_verdicts skips it) with "no room rule" and
    the reason; CAL-F1 (C15 / C16) as for every recorded stream."""
    from mybots_runtime.recording import load_index
    name, mount = (meta.get("profile") or {}).get("name"), meta.get("mount")
    rr = room_lidar_rule(name, mount)
    out = dict(state="REPORTED", rule=rr["rule"], profile=name, mount=mount,
               reason=f"{rr['rule']}: room calibration not available for this lidar: {rr['reason']}")
    try:
        _, rows = load_index(run_dir, sid)
        out["F1"] = f1_frames([r["t_ns"] * 1e-9 for r in rows], meta["rate_hz"], P, limits)
    except Exception as e:                                  # noqa: BLE001 - one part never stops the others
        out["F1"] = dict(state="NOT JUDGED", reason=f"F1 {sid}: {type(e).__name__}: {e}")
    return out


def _us_streams(run_dir, option):
    base = Path(run_dir) / "calibration" / f"ultrasonic_{option}"
    for m in sorted(base.glob("*/meta.json")):
        meta = json.loads(m.read_text())
        rows = [json.loads(l) for l in open(m.parent / "index.jsonl")]
        yield m.parent.name, meta, rows, m.parent


def raycast_part(run_dir, P: Poses, limits, poles, pole_colliders) -> dict:
    out = {}
    s0, s1, _, _ = turn_window(P)
    for slot, meta, rows, _dir in _us_streams(run_dir, "raycast"):
        rays = us.AuthoredRays.from_meta(meta)
        m = meta["mount"]
        frames, seen = [], {k: 0 for k in pole_colliders}
        for r in rows:
            if not (s0 <= int(r["read_step"]) < s1):
                continue
            head = P.head_at_step(int(r["read_step"]), m)
            for name, cols in pole_colliders.items():
                if any(h in cols for h in r["hit_prim_paths"]):
                    seen[name] += 1
            best = None
            for pl in poles:
                f = us.judge_raycast_frame(r["ray_origins_world"], r["ray_end_points_world"], r["hit_prim_paths"],
                                           set(pole_colliders.get(pl["name"], [])), head, rays, pl["axis_xy"],
                                           pl["z_range"], limits["U1_base_m"], limits["U1_cut_m"],
                                           half_angle_deg=limits["U1_half_cone_deg"])
                if f is not None and (best is None or (f.get("reference_m") or 9e9) < (best.get("reference_m") or 9e9)):
                    best = dict(f, pole=pl["name"], read_step=int(r["read_step"]))
            if best is not None:
                frames.append(best)
        judged = [f for f in frames if f.get("judged")]
        failed = [f for f in judged if f["passed"] is False]
        cov_ok = all(v >= int(limits["U1_min_reports"]) for v in seen.values())
        out[slot] = dict(frames_with_pole=len(frames), judged_frames=len(judged), failed_frames=len(failed),
                         max_abs_error_m=max((abs(f["error_m"]) for f in judged), default=None),
                         C30=_c30_state(slot, judged, failed),
                         C31=dict(state="PASS" if cov_ok else "FAIL", reports_per_pole=seen),
                         F1=f1_raycast(rows, int(meta["read_every_n_steps"]), P, limits, RR.read_invalid(_dir)),
                         reportHitPrimPaths=(meta.get("authored") or {}).get("reportHitPrimPaths"),
                         frames=frames)
        out[slot]["state"] = _worst([out[slot]["C30"]["state"], out[slot]["C31"]["state"], out[slot]["F1"]["state"]])
    return out


def _c30_state(slot, judged, failed) -> dict:
    """Per head. b01, b02, b03, f03 (CAL-U1 "Which heads get a range verdict") with no judged frame = FAIL "no judged
    frame" (lead decision 2026-12-16 (12), consistent with CAL-U2); the other four heads are listed (REPORTED)."""
    if failed:
        return dict(state="FAIL", reason=f"{len(failed)} judged frames outside 1 cm + e_geom")
    if judged:
        return dict(state="PASS")
    if slot in us.JUDGED_ACOUSTIC_HEADS:
        return dict(state="FAIL", reason="no judged frame")
    return dict(state="REPORTED", reason="listed only (in view only beyond 2.0 m)")


def acoustic_part(run_dir, P: Poses, limits, poles, blanking) -> dict:
    out = {}
    s0, s1, _, _ = turn_window(P)
    pl = [(p["name"], p["axis_xy"], p["z_range"]) for p in poles]
    for slot, meta, rows, d in _us_streams(run_dir, "acoustic"):
        T = float((meta.get("authored") or {}).get(us.SAMPLE_DURATION_ATTR, us.SAMPLE_DURATION_S))
        if T != us.SAMPLE_DURATION_S:
            out[slot] = dict(state="NOT JUDGED", reason=f"authored sampleDuration {T} != {us.SAMPLE_DURATION_S} (C33 basis)")
            continue
        m = meta["mount"]
        b = None if blanking is None else blanking.get(slot)
        frames, fs = [], []
        for r in rows:
            fs.append(r["frame_start_ns"])
            st = int(r["physics_step"])
            if not (s0 <= st < s1):
                continue
            with np.load(d / r["file"], allow_pickle=False) as z:
                el = {k: z[k] for k in z.files}
            head = P.head_at_step(st, m)
            f = us.judge_acoustic_frame(el, r["num_samples_per_sgw"], head, pl, limits,
                                        blanking_s=b if b is not None else float(limits["U2_blanking_s"]))
            frames.append(dict(f, physics_step=st, frame_start_ns=r["frame_start_ns"]))
        h = us.judge_acoustic_head(slot, frames, b)
        fs = np.diff(sorted(set(fs))) * 1e-9 if len(fs) > 1 else np.zeros(0)
        h["F1"] = dict(state="NOT JUDGED", reason="Acoustic CAL-F1 not judged in v0.2.0 (round 2 item 1, as B6)",
                       frames=len(rows), frames_in_turn=len(frames),
                       largest_frame_start_spacing_s=float(fs.max()) if len(fs) else None)
        if b is None:
            h["blanking_note"] = f"frames listed with {limits['U2_blanking_s']} s blanking pending U's B4 result"
        h["frame_rows"] = frames
        out[slot] = h
    return out


# ----------------------------------------------------------------------------------------------------- glue
_ORDER = {"FAIL": 3, "INCOMPLETE": 2.5, "NOT JUDGED": 2, "PASS": 1, "REPORTED": 0}   # INCOMPLETE: C24, T2


def _worst(states):
    states = [s for s in states if s]
    return max(states, key=lambda s: _ORDER.get(s, 2)) if states else "NOT JUDGED"


def _parts(d):
    """Per-slot results, or the one NOT JUDGED dict _guard returned for the whole part."""
    return [("all", d)] if isinstance(d.get("state"), str) else list(d.items())


def _guard(name, fn, *a):
    try:
        return fn(*a)
    except Exception as e:                                  # noqa: BLE001 - one part never stops the others
        return dict(state="NOT JUDGED", reason=f"{name}: {type(e).__name__}: {e}", traceback=traceback.format_exc())


def pole_list(poles) -> list:
    """room_inputs.room_targets gives {name: {axis_xy, z_range, ...}}; the parts take [{name, axis_xy, z_range}]."""
    if isinstance(poles, dict):
        return [dict(v, name=k) for k, v in poles.items()]
    return list(poles or [])


def run_all(run_dir, fin: dict, limits: dict | None, marks: dict | None = None, thin: bool = False,
            rehearsal: bool = False, p2_apply: bool = False, out_dir=None) -> dict:
    """-> {"checks": {name: {state, ...}}, "estimates": {...}}. Writes camera checksums first (C38), then estimates.
    `thin` is accepted for the runner's call; thinning itself runs after result.json (thin_after_result).
    `rehearsal` (--rehearsal): every estimates/*.json is written with no PASS / FAIL state (scrub_states); the returned
    checks keep them (the runner scrubs result.json itself).
    `p2_apply` (runner --p2-exclusion; C4a and C4b, rules section 20): the CAL-P2 screening is applied to the
    reference lidar (lidar_part). `out_dir` (offline regression check only, never a judged result): nothing is
    written into the run folder; the lidar estimate goes to <out_dir>/estimates, the camera estimates and ultrasonic
    parts (which write into the run folder) are not recomputed, CAL-F1 is computed for every camera and lidar."""
    run_dir = Path(run_dir)
    if not limits:
        return {"checks": {"sensors": dict(state="NOT JUDGED", reason="rules not approved (no limits file)")}}
    mismatch = (fin or {}).get("session_step_mismatch")
    if mismatch:
        return {"checks": {"sensors": dict(state="NOT JUDGED", reason=f"session and room physics-step counters differ "
                                                                     f"on {mismatch} grid steps: frame times unusable")}}
    P = Poses(run_dir)
    targets = json.loads(Path(fin["targets_path"]).read_text()) if fin.get("targets_path") else {}
    checks, est, checksums = {}, {}, {}
    for sid, meta in _streams(run_dir):
        if meta.get("type") == "camera" and out_dir is None:
            checksums[sid] = _guard("checksums", lambda s=sid: str(thinning.write_checksums(run_dir, s).name))
    for sid, meta in _streams(run_dir):
        t = meta.get("type")
        if t == "camera" and out_dir is not None:
            checks[f"CAL-C:{sid}"] = dict(state="NOT JUDGED", reason="not recomputed: --out-dir writes nothing into "
                                                                     "the run folder (regression check)")
            checks[f"CAL-F1:{sid}"] = _guard(f"F1 {sid}", camera_f1_part, run_dir, sid, meta, P, limits)
        elif t == "camera":
            r = _guard(f"camera {sid}", camera_part, run_dir, sid, meta, P, limits, targets, rehearsal)
            r["F1"] = _guard(f"F1 {sid}", camera_f1_part, run_dir, sid, meta, P, limits)   # independent of CAL-C
            est[sid] = r
            checks[f"CAL-C:{sid}"] = dict(state=r["state"], **{k: r[k] for k in ("P4", "C23") if k in r},
                                         C21=(r.get("authored") or {}).get("C21"), C22=(r.get("authored") or {}).get("C22"),
                                         reason=r.get("reason"))
            if "F1" in r:
                checks[f"CAL-F1:{sid}"] = r["F1"]
        elif t == "lidar" and not room_lidar_rule((meta.get("profile") or {}).get("name"),
                                                  meta.get("mount"))["available"]:
            # lead decision 2026-12-17 (B4): CAL-L / C24 only for the reference lidar (rules CAL-L: one reference
            # lidar, the roof OS1 128x1024, job C4b) on r01_lidar_slot; any other lidar stream: "no room rule" with the
            # reason of the one table the Studio shows (contract.room_lidar_rule); CAL-F1 still applies to every stream
            r = no_room_rule_part(run_dir, sid, meta, P, limits)
            est[sid] = r
            checks[f"CAL-L:{sid}"] = {k: r[k] for k in ("state", "rule", "reason", "profile", "mount")}
            if "F1" in r:
                checks[f"CAL-F1:{sid}"] = r["F1"]
        elif t == "lidar":
            r = _guard(f"lidar {sid}", lidar_part, run_dir, sid, meta, P, limits, targets, rehearsal,
                       (fin or {}).get("p2_targets"), None, p2_apply, out_dir)
            est[sid] = r
            checks[f"CAL-L:{sid}"] = dict(state=r["state"], **{k: r.get(k) for k in ("C24", "C25", "C26", "P2", "P3")},
                                         missing=r.get("missing"), not_used=r.get("not_used"),
                                         planes_in_fit=r.get("planes_in_fit"), status_text=r.get("status_text"),
                                         collapsed_scans=r.get("collapsed_scans"),
                                         reason=r.get("reason"))
            for k in ("excluded_by_rule", "not_computed"):       # only a session the screening did not let through
                if k in r:
                    checks[f"CAL-L:{sid}"][k] = r[k]
            if "F1" in r:
                checks[f"CAL-F1:{sid}"] = r["F1"]
    poles = pole_list(fin.get("poles"))
    cols = fin.get("pole_colliders") or {}
    if out_dir is not None:                                 # regression check: the ultrasonic parts write into run_dir
        return {"checks": checks, "estimates": _slim(est), "camera_checksums": checksums}
    if (run_dir / "calibration" / "ultrasonic_raycast").is_dir():
        rc = _guard("raycast", raycast_part, run_dir, P, limits, poles, cols)
        est["raycast"] = rc
        for slot, r in _parts(rc):
            checks[f"CAL-U1:{slot}"] = {k: r.get(k) for k in ("state", "C30", "C31", "reason")}
            if "F1" in r:
                checks[f"CAL-F1:raycast:{slot}"] = r["F1"]
    if (run_dir / "calibration" / "ultrasonic_acoustic").is_dir():
        ac = _guard("acoustic", acoustic_part, run_dir, P, limits, poles, fin.get("acoustic_blanking"))
        est["acoustic"] = {k: {kk: vv for kk, vv in v.items() if kk != "frame_rows"} if isinstance(v, dict) else v
                           for k, v in ac.items()}
        for slot, r in _parts(ac):
            checks[f"CAL-U2:{slot}"] = {k: r.get(k) for k in ("state", "reason", "judged_frames", "failed_frames",
                                                               "max_abs_error_B_m", "blanking_s")}
            if "F1" in r:
                checks[f"CAL-F1:acoustic:{slot}"] = r["F1"]
        _dump(run_dir / "estimates" / "acoustic.json", ac, rehearsal)
    if (run_dir / "calibration" / "ultrasonic_raycast").is_dir():
        _dump(run_dir / "estimates" / "raycast.json", est["raycast"], rehearsal)
        for slot in list(est["raycast"]):
            if isinstance(est["raycast"][slot], dict):
                est["raycast"][slot] = {k: v for k, v in est["raycast"][slot].items() if k != "frames"}
    return {"checks": checks, "estimates": _slim(est), "camera_checksums": checksums}


def _slim(est):
    """result.json keeps summaries; the per-frame data are in estimates/*.json."""
    out = {}
    for k, v in est.items():
        if isinstance(v, dict):
            out[k] = {kk: vv for kk, vv in v.items() if kk not in ("traceback",)}
    return out


def thin_after_result(run_dir) -> dict:
    """C38 after result.json: every camera stream with an estimator output is thinned (thinning.thin_stream verifies
    every frame against checksums.json first and refuses, deleting nothing, if anything is missing). The summary goes to
    <run_dir>/thinning.json and the manifest's calibration block; result.json is not changed (its hash is in the log)."""
    run_dir = Path(run_dir)
    res = run_dir / "result.json"
    out = {}
    for sid, meta in _streams(run_dir):
        if meta.get("type") != "camera":
            continue
        est = run_dir / "estimates" / f"camera_{sid}.json"
        try:
            out[sid] = thinning.thin_stream(run_dir, sid, est, res)
        except Exception as e:                              # noqa: BLE001
            out[sid] = dict(status="not thinned", reason=f"{type(e).__name__}: {e}")
    (run_dir / "thinning.json").write_text(json.dumps(out, indent=1))
    update_manifest(run_dir, lambda cal: cal.__setitem__("thinning", {k: v.get("status") for k, v in out.items()}))
    return out


def update_manifest(run_dir, change) -> bool:
    """Change manifest.json's "calibration" block in place, atomically (temp file + os.replace)."""
    import os
    man = Path(run_dir) / "manifest.json"
    if not man.is_file():
        return False
    m = json.loads(man.read_text())
    change(m.setdefault("calibration", {}))
    tmp = man.with_name(man.name + ".tmp")
    tmp.write_text(json.dumps(m, indent=1) + "\n")
    os.replace(tmp, man)
    return True


def copy_result(run_dir) -> str:
    """S's calibration_record.copy_result: result.json byte for byte into calibration/result.json, its sha256 into the
    manifest's calibration block (result_sha256)."""
    from mybots_runtime import calibration_record as CR
    sha = CR.copy_result(run_dir, Path(run_dir) / "result.json")
    update_manifest(run_dir, lambda cal: cal.__setitem__("result_sha256", sha))
    return sha


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--limits", required=True)
    ap.add_argument("--rehearsal", action="store_true", help="estimates/*.json without PASS / FAIL (C8 rehearsal)")
    ap.add_argument("--p2-exclusion", action="store_true",
                    help="apply the CAL-P2 screening (rules section 20; C4a and C4b)")
    ap.add_argument("--out-dir", default=None,
                    help="offline regression check: write the lidar estimate to <out-dir>/estimates, nothing into the "
                         "run folder (never a judged result)")
    a = ap.parse_args(argv)
    # review of 2026-12-22 (should-fix S3): a session the CAL-P2 screening was applied to holds its decision file. Run
    # by hand without --p2-exclusion on such a folder, the screening was skipped, C24 - C26 were computed and
    # estimates/lidar_<id>.json (of an excluded session: "not judged") was replaced. Refused; --out-dir writes
    # nothing into the run folder and stays allowed.
    screened = sorted(x.name for x in (Path(a.run_dir) / "estimates").glob("p2_screening_*.json"))
    if screened and not a.p2_exclusion and a.out_dir is None:
        raise SystemExit(f"refused: {a.run_dir} is a session the CAL-P2 screening was applied to ({screened[0]}); "
                         "without --p2-exclusion its lidar estimate would be computed unscreened and replace "
                         "estimates/lidar_<id>.json. Use --out-dir (nothing is written into the run folder).")
    import runner
    fin = json.loads((Path(a.run_dir) / "result.json").read_text()).get("files") or {}
    out = run_all(a.run_dir, fin, runner.load_limits(a.limits), rehearsal=a.rehearsal, p2_apply=a.p2_exclusion,
                  out_dir=a.out_dir)
    if a.rehearsal:                                    # D2: the printout carries no PASS / FAIL either
        out = scrub_states(json.loads(json.dumps(out, default=float)))
    print(json.dumps(out, indent=1, default=float)[:20000])


if __name__ == "__main__":
    main()
