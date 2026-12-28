"""M4 recording checks (system python: numpy + OpenCV + usd-core). Used by tests/sim/test_m4_route.py.

Every check reads a run directory produced NOW by the test (never committed evidence) plus surveyed ground truth from
the pinned campus release (calibration_targets_world.json, the garage wall geometry).
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path

import numpy as np

from mybots_runtime import frames
from mybots_runtime.recording import load_index, read_png
from mybots_runtime.sensors.models import project_points


def pose_compose(pose_map, ext):
    """map <- base_link (pose_map: x y z qw qx qy qz) <- sensor (extrinsic) => sensor pose in the map (t, q)."""
    t, q = frames.compose(tuple(pose_map[:3]), tuple(pose_map[3:]), tuple(ext["translation_m"]), tuple(ext["quaternion_wxyz"]))
    return np.array(t), q


def surveyed_tags(campus_checkout):
    d = json.loads((Path(campus_checkout) / "data/calibration_targets_world.json").read_text())
    return {t["id"]: np.array(t["corners"], float) for b in d["boards"] if b.get("family") == "tag36h11" for t in b.get("tags", [])}


def camera_landmark_errors(run_dir, campus_checkout, sensor_id="front_cam", max_frames=None):
    """Detect AprilTags (tag36h11) in every recorded frame and compare each detection's 4 corners with the surveyed
    corners projected through the RECORDED intrinsics, extrinsic and base_link pose. Corner correspondence is solved
    per tag as the best cyclic order (tag-corner numbering conventions differ), so only geometry is judged."""
    import cv2
    meta, idx = load_index(run_dir, sensor_id)
    K, ext = meta["intrinsics"]["K"], meta["extrinsic"]
    tags = surveyed_tags(campus_checkout)
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11))
    obs = []
    for r in idx[:max_frames]:
        img = read_png(Path(run_dir) / "sensors" / sensor_id / r["file"])
        corners, ids, _ = det.detectMarkers(cv2.cvtColor(img, cv2.COLOR_RGB2GRAY))
        if ids is None:
            continue
        t, q = pose_compose(r["pose_map"], ext)
        for c, i in zip(corners, ids.ravel()):
            if int(i) not in tags:
                continue
            uv = project_points(K, t, q, tags[int(i)])
            if np.isnan(uv).any():
                obs.append(dict(frame=r["i"], tag=int(i), err_px=float("inf")))
                continue
            d = c[0]
            best = min(np.linalg.norm(np.roll(uv, k, axis=0) - d, axis=1).mean() for k in range(4))
            best_rev = min(np.linalg.norm(np.roll(uv[::-1], k, axis=0) - d, axis=1).mean() for k in range(4))
            obs.append(dict(frame=r["i"], tag=int(i), err_px=float(min(best, best_rev)),
                            centre_err_px=float(np.linalg.norm(uv.mean(0) - d.mean(0))), size_px=float(np.ptp(d[:, 0]))))
    return obs


def lidar_id(run_dir):
    """The run's one lidar (its id depends on the rig: roof_lidar on the OR68, front_lidar in recordings of an earlier test vehicle)."""
    ids = [s["id"] for s in json.loads((Path(run_dir) / "rig.json").read_text())["sensors"] if s["type"] == "lidar" and s.get("enabled", True)]
    assert len(ids) == 1, f"one lidar expected: {ids}"
    return ids[0]


def lidar_points_map(run_dir, sensor_id=None, which=None, deskew=False):
    """Map points per scan: rigid with the scan's pose_map, or (deskew=True, GATES_V010 R5-stamps) each point with the
    pose of the grid step that rendered it (mybots_runtime.sensors.deskew)."""
    sensor_id = sensor_id or lidar_id(run_dir)
    meta, idx = load_index(run_dir, sensor_id)
    ext = meta["extrinsic"]
    for r in (idx if which is None else [idx[i] for i in which]):
        P = np.load(Path(run_dir) / "sensors" / sensor_id / r["file"])
        if deskew:
            from mybots_runtime.sensors.deskew import deskew_to_map
            yield r, deskew_to_map(P, r, ext, grid_hz=(meta.get("timing") or {}).get("grid_hz"), format_version=meta["format_version"])
            continue
        t, q = pose_compose(r["pose_map"], ext)
        R = np.array(frames.matrix(q))
        yield r, P[:, :3] @ R.T + t


def ground_corridor(run_dir, sensor_id=None, ahead_m=13.0):
    """Per scan: points in the corridor ahead of the vehicle (3..13 m forward, |lateral| < 2 m, in the vehicle frame),
    below 0.5 m in the map. On campus roads/floors (z = 0 .. 0.02 m) most of them must lie within 5 cm of z = 0; a
    flipped or backwards lidar puts no points there (the ground would be at +1.7 m or behind)."""
    out = []
    for r, Pm in lidar_points_map(run_dir, sensor_id):
        x, y = r["pose_map"][0], r["pose_map"][1]
        R = np.array(frames.matrix(r["pose_map"][3:]))
        V = (Pm - np.array(r["pose_map"][:3])) @ R                  # map -> vehicle frame
        sel = Pm[(V[:, 0] > 3) & (V[:, 0] < ahead_m) & (np.abs(V[:, 1]) < 2.0) & (Pm[:, 2] < 0.5)]
        out.append(dict(frame=r["i"], n=len(sel), median_z=float(np.median(sel[:, 2])) if len(sel) else None,
                        share_within_5cm=float((np.abs(sel[:, 2]) < 0.05).mean()) if len(sel) else 0.0))
    return out


def garage_south_wall_fit(run_dir, campus_checkout, sensor_id=None, first_scans=5, deskew=False):
    """The first scans (vehicle in the garage bay facing the door, -Y) must see the garage south wall's interior face
    (kick panels GI_Kick_S_W/S_E, surveyed in the campus USD) beside the door opening. A backwards lidar would see the
    north wall (y = 11.7 m) instead and find no points here."""
    from pxr import Usd, UsdGeom
    st = Usd.Stage.Open(str(Path(campus_checkout) / "usd/MyBots_Outdoor_Research_Facility.usda"))
    bc = UsdGeom.BBoxCache(0, ["default", "render"])
    # the surface the lidar sees: the garage interior kick panels (z 0..1.2 m) in front of the south wall
    kick = [bc.ComputeWorldBound(st.GetPrimAtPath(f"/World/GarageInterior/GI_Shell/{n}")).ComputeAlignedRange()
            for n in ("GI_Kick_S_W", "GI_Kick_S_E1", "GI_Kick_S_E2")]
    y_face = float(max(k.GetMax()[1] for k in kick))
    door_half = 3.0                                     # door opening 2.5 m + door rails / frame posts
    out = []
    for r, Pm in lidar_points_map(run_dir, sensor_id, which=range(first_scans), deskew=deskew):
        sel = Pm[(np.abs(Pm[:, 1] - y_face) < 0.15) & (np.abs(Pm[:, 0]) > door_half) & (np.abs(Pm[:, 0]) < 10.5)
                 & (Pm[:, 2] > 0.3) & (Pm[:, 2] < 1.15)]
        out.append(dict(frame=r["i"], n=len(sel), y_fit=float(np.median(sel[:, 1])) if len(sel) else None,
                        y_spread=float(np.percentile(np.abs(sel[:, 1] - np.median(sel[:, 1])), 95)) if len(sel) else None,
                        y_surveyed=y_face))
    return out


# P1 (owner approval 2026-12-15, docs/GATES_V020_CHANGES.md): "all garage scans in which the car faces the south wall
# (pose y > 0.4)". The bracket is the selection, used literally: every scan with pose_map y > 0.4 (inside the garage, the door
# is at y = 0). The heading is recorded for the report only; it selects nothing.
P1_MIN_Y = 0.4


def facing_south_angle_deg(pose_map):
    """Angle (degrees, 0..180) between the vehicle's horizontal forward direction and -Y; None if forward is vertical."""
    R = np.array(frames.matrix(pose_map[3:]))
    fx, fy = float(R[0, 0]), float(R[1, 0])             # column 0 = the rotated X (forward) axis in the map
    h = math.hypot(fx, fy)
    if h < 1e-9:
        return None
    return math.degrees(math.acos(max(-1.0, min(1.0, -fy / h))))


def garage_south_wall_fit_p1(run_dir, campus_checkout, sensor_id=None):
    """P1 (owner-approved 2026-12-15, docs/GATES_V020_CHANGES.md): the garage_south_wall_fit fit (same y_face from the
    kick panels, same slab, median) on DE-SKEWED points, over ALL scans with pose_map y > P1_MIN_Y instead of the first N.
    No scan is excluded here (collapsed / thinned exclusion stays in the test). Returns one dict per selected scan:
    frame, n, y_fit, y_spread, y_surveyed (as garage_south_wall_fit) plus t_ns, pose_y, facing_deg."""
    from pxr import Usd, UsdGeom
    sensor_id = sensor_id or lidar_id(run_dir)
    st = Usd.Stage.Open(str(Path(campus_checkout) / "usd/MyBots_Outdoor_Research_Facility.usda"))
    bc = UsdGeom.BBoxCache(0, ["default", "render"])
    kick = [bc.ComputeWorldBound(st.GetPrimAtPath(f"/World/GarageInterior/GI_Shell/{n}")).ComputeAlignedRange()
            for n in ("GI_Kick_S_W", "GI_Kick_S_E1", "GI_Kick_S_E2")]
    y_face = float(max(k.GetMax()[1] for k in kick))
    door_half = 3.0                                     # as garage_south_wall_fit
    _, idx = load_index(run_dir, sensor_id)
    which = [i for i, r in enumerate(idx) if r["pose_map"][1] > P1_MIN_Y]
    out = []
    for r, Pm in lidar_points_map(run_dir, sensor_id, which=which, deskew=True):
        sel = Pm[(np.abs(Pm[:, 1] - y_face) < 0.15) & (np.abs(Pm[:, 0]) > door_half) & (np.abs(Pm[:, 0]) < 10.5)
                 & (Pm[:, 2] > 0.3) & (Pm[:, 2] < 1.15)]
        out.append(dict(frame=r["i"], n=len(sel), y_fit=float(np.median(sel[:, 1])) if len(sel) else None,
                        y_spread=float(np.percentile(np.abs(sel[:, 1] - np.median(sel[:, 1])), 95)) if len(sel) else None,
                        y_surveyed=y_face, t_ns=r["t_ns"], pose_y=float(r["pose_map"][1]),
                        facing_deg=(lambda f: None if f is None else round(f, 3))(facing_south_angle_deg(r["pose_map"]))))
    return out


def straight_outdoor_scans(run_dir, ground):
    """Scans taken while driving straight (|yaw rate| < 0.02 rad/s for the surrounding 1 s, from events.jsonl) outside
    the garage (y < -1 m, the door is at y = 0): the corridor ahead is open road or hall floor there."""
    ev = [json.loads(l) for l in open(Path(run_dir) / "events.jsonl")]
    t = np.array([e["t_ns"] for e in ev]); yr = np.array([e["yaw_rate"] for e in ev])
    _, idx = load_index(run_dir, lidar_id(run_dir))
    keep = []
    for g, r in zip(ground, idx):
        w = np.abs(t - r["t_ns"]) <= 500_000_000
        if r["pose_map"][1] < -1.0 and w.any() and np.abs(yr[w]).max() < 0.02 and abs(r["pose_map"][2]) < 0.1:
            keep.append(g)
    return keep


def ground_heights(run_dir, sensor_id=None, ahead_m=13.0, band_m=0.15, min_points=300, step_m=0.05,
                   max_off_share=0.10):
    """Per scan: None when fewer than min_points corridor points (no fit), else dict(z, single_surface):
    z = median map z of the corridor points (3..ahead_m forward, |lateral| < 2 m) within +-band_m of z = 0;
    single_surface = at most max_off_share of those points lie more than step_m from z (P1, owner-approved 2026-11-22:
    a corridor straddling a curb has two levels and its median jumps between them run to run)."""
    out = []
    for r, Pm in lidar_points_map(run_dir, sensor_id):
        R = np.array(frames.matrix(r["pose_map"][3:]))
        V = (Pm - np.array(r["pose_map"][:3])) @ R
        sel = Pm[(V[:, 0] > 3) & (V[:, 0] < ahead_m) & (np.abs(V[:, 1]) < 2.0) & (np.abs(Pm[:, 2]) < band_m)]
        if len(sel) < min_points:
            out.append(None)
            continue
        z = float(np.median(sel[:, 2]))
        out.append(dict(z=z, single_surface=bool((np.abs(sel[:, 2] - z) > step_m).mean() <= max_off_share)))
    return out


def collapsed_scans(run_dir, sensor_id=None):
    """Indices of scans the runtime flagged collapsed (P2); raises if the flag is missing (runtime must write it)."""
    _, idx = load_index(run_dir, sensor_id or lidar_id(run_dir))
    assert all("collapsed" in r for r in idx), "recording lacks the per-scan 'collapsed' flag"
    return [i for i, r in enumerate(idx) if r["collapsed"]]


def severely_thinned_scans(run_dir, sensor_id=None):
    """Indices of severely thinned scans (GATES_V010 R5d-thinned; flagged by the runtime in scan_flags.json)."""
    _, idx = load_index(run_dir, sensor_id or lidar_id(run_dir))
    assert all("severely_thinned" in r for r in idx), "recording lacks the per-scan 'severely_thinned' flag"
    return [i for i, r in enumerate(idx) if r["severely_thinned"]]


def excluded_scans(run_dir, sensor_id=None):
    """Scans excluded from per-scan geometry assertions: collapsed (P2) and severely thinned (R5d-thinned)."""
    return set(collapsed_scans(run_dir, sensor_id)) | set(severely_thinned_scans(run_dir, sensor_id))


def density_counts(run_dir, sensor_id=None):
    """GATES_V010 R5-M4-guard: per scan (t_ns, points inside the grazing band, points outside) and the band. The mount
    height h is the lidar origin's height above the garage floor (z = 0) at the first scan."""
    from mybots_runtime.sensors import density as D
    sensor_id = sensor_id or lidar_id(run_dir)
    meta, idx = load_index(run_dir, sensor_id)
    t0, q0 = pose_compose(idx[0]["pose_map"], meta["extrinsic"])
    band = D.grazing_band_deg(float(t0[2]))
    out = []
    for r in idx:
        P = np.load(Path(run_dir) / "sensors" / sensor_id / r["file"], mmap_mode="r")
        out.append((r["t_ns"],) + D.split_counts(np.asarray(P[:, :3]), band))
    return band, out


def near_far_counts(run_dir, sensor_id=None):
    """GATES_V010 R5j-m4-split: per scan (t_ns, near-field points, far / grazing points)."""
    from mybots_runtime.sensors import density as D
    sensor_id = sensor_id or lidar_id(run_dir)
    _, idx = load_index(run_dir, sensor_id)
    out = []
    for r in idx:
        P = np.load(Path(run_dir) / "sensors" / sensor_id / r["file"], mmap_mode="r")
        out.append((r["t_ns"],) + D.near_far_counts(np.asarray(P[:, :3])))
    return out


def split_guard(counts_a, counts_b, exclude_t=()):
    """Judged near field (median relative difference <= 0.2 %, >= 95 % of pairs within 5 %) and the reported far field."""
    ma, mb = {t: (n, f) for t, n, f in counts_a}, {t: (n, f) for t, n, f in counts_b}
    common = [t for t in sorted(set(ma) & set(mb)) if t not in set(exclude_t)]
    A_ = np.array([ma[t] for t in common], float); B_ = np.array([mb[t] for t in common], float)
    rel_near = np.abs(A_[:, 0] - B_[:, 0]) / np.maximum(np.maximum(A_[:, 0], B_[:, 0]), 1)
    far_rel = (A_[:, 1] - B_[:, 1]) / np.maximum(B_[:, 1], 1)
    judged = dict(pairs=len(common), near_median_rel=round(float(np.median(rel_near)), 5),
                  near_share_within_5pct=round(float((rel_near <= 0.05).mean()), 4))
    judged["ok"] = judged["near_median_rel"] <= 0.002 and judged["near_share_within_5pct"] >= 0.95
    reported = dict(definition="GATES_V010 R5j-m4-split (reported only: RTX stochastic far-field / grazing returns)",
                    far_median_rel=round(float(np.median(far_rel)), 5), far_points_a=int(A_[:, 1].sum()), far_points_b=int(B_[:, 1].sum()))
    return judged, reported


# ------------------------------------------------------------------------------------- owner waiver W1 (2026-12-15)
# docs/GATES_V020_CHANGES.md "Waiver W1". Applies ONLY when the gate chain sets THINNING_WAIVER_ENV (the v0.2.0 run in
# workspace/v020/gates_e095c1b, restarted after M4 run 1). The thinning rule (R5d-thinned + R5h budget) is still
# evaluated unchanged and its FAIL is recorded; with the waiver the test goes on so every other check still runs.
# The waiver does not apply (the check fails as before) when any flagged scan holds more than 2 % fewer points than
# BOTH the median of its 10 neighbours (+-5, itself excluded) and the same scan (same t_ns) in the other run; a run
# without a partner run is judged on the neighbours alone. It also does not apply when the insufficient-data scans
# (R5g) alone already break the budget.
THINNING_WAIVER_ENV = "MYBOTS_THINNING_WAIVER_DIR"
WAIVED_LABEL = "FAIL (thinning rule), waived W1"
WAIVED = []                   # records of this process, read by tests/studio/check_studio_recording.py
WAIVER_MAX_SHORTFALL = 0.02
WAIVER_REASON = ("The thinning rule flags thin elevation bands caused by scene objects, not lost data. The flagged scans "
                 "182-185 have about 79,000 points each, and identical runs a and e pass.")


def thinning_evidence(run_dir, other_dir=None, sensor_id=None, indices=None) -> dict:
    """Point-count evidence for the severely thinned scans of a run (default: meta anomalies severely_thinned_indices)."""
    sid = sensor_id or lidar_id(run_dir)
    meta, rows = load_index(run_dir, sid)
    if indices is None:
        indices = meta.get("anomalies", {}).get("severely_thinned_indices", [])
    n = [int(r["n"]) for r in rows]
    other = {}
    if other_dir is not None and Path(other_dir).resolve() != Path(run_dir).resolve():
        _, orows = load_index(other_dir, sensor_id or lidar_id(other_dir))
        other = {r["t_ns"]: int(r["n"]) for r in orows}
    out = []
    for i in sorted(int(i) for i in indices):
        nb = [n[j] for j in range(max(0, i - 5), min(len(n), i + 6)) if j != i]
        med = float(np.median(nb)) if nb else None
        no = other.get(rows[i]["t_ns"])
        below_nb = med is not None and n[i] < (1 - WAIVER_MAX_SHORTFALL) * med
        below_other = no is None or n[i] < (1 - WAIVER_MAX_SHORTFALL) * no
        out.append(dict(scan=i, t_ns=rows[i]["t_ns"], n=n[i], neighbour_median=med,
                        vs_neighbours_pct=None if med is None else round((n[i] - med) / med * 100, 3),
                        other_run_n=no, vs_other_run_pct=None if no is None else round((n[i] - no) / no * 100, 3),
                        missing=bool(below_nb and below_other)))
    return dict(run=str(run_dir), other_run=None if not other else str(other_dir), scans=len(n), flagged=out,
                data_missing=[x["scan"] for x in out if x["missing"]])


def thinning_rule_or_waiver(ok, check, run_dir, other_dir=None, detail=None, sensor_id=None, flagged=None):
    """Replaces `assert ok` for the thinning rule. Without the waiver: the same assert. With it: record and go on, unless
    data is missing (see above) or the insufficient-data scans alone break the budget; then the assert fails.
    flagged: the scans of the failing check (a budget: its combined set, insufficient-data AND severely thinned);
    default the run's severely thinned scans. Every one of them gets the point-count evidence."""
    if ok:
        return None
    wdir = os.environ.get(THINNING_WAIVER_ENV)
    if not wdir:
        raise AssertionError(detail)
    from mybots_runtime.sensors import lidar_quality as Q
    sid = sensor_id or lidar_id(run_dir)
    meta, _ = load_index(run_dir, sid)
    an = meta.get("anomalies", {})
    ins = an.get("insufficient_data_indices", [])
    n = int(an.get("scans") or 0)
    ins_ok = Q.consecutive_ok(ins) and len(ins) <= Q.SEVERE_MAX_SHARE * max(n, 1)
    ev = thinning_evidence(run_dir, other_dir, sid, indices=flagged)
    applies = ins_ok and not ev["data_missing"]
    rec = dict(check=check, verdict=WAIVED_LABEL if applies else "FAIL (thinning rule R5d-thinned / R5h budget, unchanged), not waived",
               waiver="W1, owner 2026-12-15" if applies else "does NOT apply", reason=WAIVER_REASON,
               detail=detail, insufficient_data=ins, insufficient_data_alone_ok=ins_ok, evidence=ev)
    d = Path(wdir)
    d.mkdir(parents=True, exist_ok=True)
    f = d / f"{check}__{Path(run_dir).name}.json"
    rec["file"] = str(f)
    f.write_text(json.dumps(rec, indent=1, default=str) + "\n")
    print(f"THINNING RULE FAIL {check} run {Path(run_dir).name}: {detail} | waiver {rec['waiver']} | flagged",
          [(x["scan"], x["n"], x["vs_neighbours_pct"], x["vs_other_run_pct"]) for x in ev["flagged"]])
    if not applies:
        raise AssertionError(f"thinning rule FAIL, waiver W1 does not apply: data missing in scans {ev['data_missing']}, "
                             f"insufficient-data budget alone ok: {ins_ok}; {detail}")
    WAIVED.append(rec)
    return rec
