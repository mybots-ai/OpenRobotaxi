"""Lidar pose estimator (rules CAL-L, rows C24-C27; CAL-P2 screening; CAL-P3 information only). Pure numpy, no Kit.
Processing of recorded NVIDIA RTX lidar output only; no sensor is simulated, moved or offset.

Method (rules CAL-L, plan section 7):
  1. matId screening (CAL-P2, C2/C3 rows: "dominant" = at least 95 % of a target's returns; a wrong ID excludes the
     session): since D5 (2026-12-17) the room records GMO matId and objId per return (lidar_objid.py, the method of
     tools/gates/or68/matid_run.py and the campus objId branch); p2_report() groups the returns per CAL-P2 target by
     objId -> prim path (p2_targets(): prim path prefix of the target prim) and lists expected ID, dominant matId, its
     share, returns and would_exclude. Report only: rehearsal "rehearsal, not judged"; judged runs NOT JUDGED (the
     rule's exclusion and repeat over at most 3 sessions per lidar needs a session count across runs the runner does
     not keep; estimate.py). screen_matids() is the earlier per-target check, kept.
     [2026-12-22, user clarifications, rules section 20: the text above describes a run WITHOUT --p2-exclusion (the
     judged C4b re-run of 2026-12-21, C5, rehearsals). With --p2-exclusion (C4a and C4b, rules 20.8) the exclusion IS
     applied: p2_decision() decides it from the obj / matId counts alone for the 20 planes of C24 / C25 / C26
     (P2_C4A_TARGETS), estimate.p2_screen writes the decision to disk before the fit, and the C4a job counts the
     sessions (at most 3 per job).]
  2. De-skew with the recorded poses: every point is placed with the chassis pose of its own time
     (scan t_ns + t_offset_ns), interpolated from the per-physics-step PhysX read-back in poses.npz, with
     mybots_runtime.sensors.deskew._pose_lookup (the same interpolation deskew_to_map uses for format 3, deskew.py:35-48).
  3. Crop per surveyed plane (crop boxes below; a method parameter, never a limit), RANSAC plane fit (Fischler & Bolles,
     CACM 24(6), 1981; NOT CONFIRMED: not fetched) to drop returns that do not lie on one plane.
  4. Per-plane residual (C24): |median signed distance to the surveyed plane| at the DESIGN mount pose; the same number
     at the fitted pose is listed (lead decision 2026-12-16 (1): design pose judged, the stricter reading; as
     R2-G-lidar, which checks the design mount). C24 FAILS on any failing used plane, and every plane is listed with its
     points and median (lead decision (6)); it also FAILS without two non-parallel passing planes (R2-G-lidar mount
     pass, docs/GATES_V010.md:139). T2 (2026-12-17): a plane the rule expects (board outlines, hall liners, floor:
     rules CAL-L Method) that does not reach its floor MIN_POINTS (below; no new value) is MISSING, listed with its
     count, and C24 is INCOMPLETE (not passed) unless it already FAILS (c24_state).
     MISSING basis (C8 review item 2, 2026-12-17): the floors are PER-SCAN counts at their source:
     tools/gates/r2_planes.py:65-71 counts a scan for a wall only when wall_fit's crop of THAT scan holds
     >= WALL_MIN_POINTS (:70) and needs MIN_SCANS such scans (:88); the ground needs every scan's corridor
     >= GROUND_MIN_POINTS and at least MIN_SCANS scans (:93-95). estimate.py therefore streams EVERY point of the turn
     (full_crop_counts: one scan at a time, design mount pose). FLOOR COUNTING = USER DECISION 2026-12-17 (option 3,
     "per scan with R2's scan counts (walls >= floor in at least 5 scans; ground in every scan). Decided on principle,
     before seeing the comparison."; floors unchanged): a plane is MISSING unless (plane_missing, SCAN_RULE)
       - wall class (kind "wall", floor MIN_WALL_POINTS 3000: the two hall liners): at least MIN_SCANS 5 scans of the
         turn hold >= 3000 points in its crop (r2_planes.py:88);
       - ground-floor class (floor 300: kind "floor", the hall floor, and kind "board": camera-wall facets, floor
         ChArUco, lidar-camera board): EVERY non-collapsed scan of the turn holds >= 300 in its crop, and the turn
         has at least MIN_SCANS such scans (r2_planes.py:93-95). Boards: R2 has no boards; the code classes them "board" with the floor
         300 (MIN_BOARD_POINTS), the ground floor's value, so they take the ground-floor rule (task definition; the
         vertical lidar-camera board included: its class is the one the code gives it).
     Collapsed scans (P2, docs/CRITERION_PROPOSALS.md, APPROVED 2026-11-22: excluded from the geometry tests, listed
     by index; limit <= 0.5 % per run) are skipped exactly as R2 skips them (r2_planes.py:61,66, the same function
     m4_checks.collapsed_scans): left out of the counts and of the fit subsample, listed by index (collapsed_report;
     a share over P2's limit is reported, the approved P2 limit applies). Computation fix 2026-12-17, floors unchanged.
     (Replaces the round-4 choice "one scan at the floor is enough".) The fit runs on the 2 M-point subsample
     (estimate.py LIDAR_POINT_BUDGET); a plane present in the full recording whose subsample falls under the floor
     after crop or RANSAC is NOT USED (not judged, C24 INCOMPLETE as well). Each plane / missing entry carries
     full_count (most crop points in one scan), full_min (fewest), full_total, full_scans_at_floor, full_scans,
     subsample_count (crop points of the subsample, accumulated) and basis. Without full counts (fit_pose called on its
     own) the old subsample basis is kept and named.
     MISSING and NOT USED planes are EXCLUDED from the pose fit (user decision 2026-12-17: "MISSING planes: excluded
     from the pose fit (never fit on too few points), and C24 stays 'incomplete' for that run. A judged run with any
     MISSING plane is reported to me, never passed."): C25 / C26 use only the planes C24 judges (PASS or FAIL). C24
     with any MISSING plane carries status_text STATUS_MISSING "incomplete: MISSING planes — report to the user"
     (estimate.py drops it in rehearsal; runner.py puts it in a judged result's reason).
     C24 PLANE SET (RULE CHANGE, user decision 2026-12-17, made before any judged run; limits unchanged; rules section
     13): planes the geometric visibility check shows cannot reach their floor from the design mount are removed from
     C24 (REMOVED_BY_RULE, c24_plane_set: the two hall liners and, lead decision 2026-12-17 B1 (one standard: beams,
     first returns), the three floor ChArUco boards); they are not judged, not MISSING, not in the fit and are listed
     as "removed by rule: <geometric reason>".
  5. Point-to-plane least squares (Gauss-Newton, 6 DOF) for the lidar pose in base_link against every plane C24
     judges (PASS or FAIL: present per MISSING basis and enough subsample points after crop and RANSAC; a FAIL plane
     stays in, so an offset sensor is measured rather than left without planes; MISSING / NOT USED planes are out, user
     decision 2026-12-17), crop and RANSAC repeated once at the fitted pose on the same planes. With fewer than two
     non-parallel judged planes (the existing minimum, MIN_FIT_PLANES and _nonparallel) the pose fit is NOT POSSIBLE:
     no pose is fitted, C25 / C26 state FAIL (never PASS) with fit_possible false. Errors vs the design mount (lead decision (11), definitions kept):
     translation = fitted - design per base_link axis, <= max(1 cm, the profile's rangeAccuracyM) (C25; the value is
     read from the cached NVIDIA lidar USD the rig loads, estimate.py); rotation = roll, pitch, yaw (ZYX) of
     R_design^T R_fitted, each <= 0.1 deg (C26).
  6. Lambert contrast (CAL-P3): NOT JUDGED in v0.2.0 (C4 row); intensity IQRs on the two panels are listed only.
  7. Coarse stage (user order 2026-12-21, C5 point 14: "Fix the estimator before C5 so it can find the pose from a
     misaligned start (coarse search with wide crops, then the existing fine fit)."; method only: no crop, floor,
     limit or rule used for JUDGING is changed). fit_pose_coarse() = fit_pose() as before, plus:
       - coarse_search(): from the design pose, point-to-plane least squares (_gn's residual and Jacobian, one
         step at a time) on WIDE crops of the same surveyed planes: the band about each plane (boards; for the floor
         the z box about FLOOR_Z) is COARSE_BANDS_M 0.60 -> 0.40 -> 0.25 -> 0.15 m (the last one = PLANE_BAND_M),
         re-cropped at the current pose after every step, until a step moves the sensor by less than COARSE_STEP_M /
         COARSE_STEP_DEG (at most COARSE_MAX_ITERS steps per band); outlines, edge margin, x / y boxes and point
         floors as in the fine fit. No RANSAC (a misaligned board is not one plane over the turn: its points are
         smeared along the normal by the offset turning with the deck); other surfaces inside a wide crop are
         weighted down by a Tukey biweight per plane (_coarse_step: COARSE_TUKEY_C 4.685 robust scales, scale at
         least COARSE_SCALE_FLOOR_M = RANSAC_THRESHOLD_M). All PROPOSED method parameters, never limits. The search
         always runs and its pose is always recorded (out["coarse"]).
       - WHEN THE COARSE POSE IS USED (narrowed 2026-12-21 after review, LEAD DECISION, reported to the user): only
         when all three hold: (a) C24 at the DESIGN pose is not PASS (a plane FAIL, MISSING or NOT USED, or no two
         non-parallel passing planes), (b) the search converged, (c) the coarse pose is BEYOND THE C25 / C26 LIMITS
         from the design pose: |offset| on x, y or z above the C25 limit max(L_trans_floor_m, rangeAccuracyM), or
         roll, pitch or yaw above the C26 limit L_rot_deg (coarse_beyond_limits; the same limits and the same
         per-axis comparison C25 / C26 use, read not changed). In every other case the result is the object
         fit_pose() returns from the design pose, untouched (every key bit-identical to the code before the coarse
         stage), plus the key "coarse". That includes an aligned sensor with C24 INCOMPLETE (a plane MISSING or NOT
         USED for a reason other than misalignment): before the narrowing such a run was refitted from the coarse
         pose and its C25 / C26 numbers moved in the last digits (review finding F1).
         REMAINING CASE, stated plainly: a sensor misaligned by LESS than the limits on every axis (as the coarse
         search measures it) with C24 not PASS gets the old design-start fit, exactly as before 2026-12-21. Near
         the limit the choice of start follows the coarse pose (itself an estimate), not the truth.
       - WHAT IT CHANGES WHEN USED: only the START of the existing fine fit. C24 stays judged at the DESIGN pose,
         unchanged (states, medians, MISSING on the design-pose counts). The fine fit (crop, RANSAC, floors, _gn,
         one re-crop at the fitted pose, _gn) starts at the coarse pose instead of the design pose, on the planes
         that reach their floors AT THE COARSE POSE (the same floors and per-scan rule: full_crop_counts at the
         coarse pose when lidar_part supplies it, plane_missing; then the fit subsample after crop and RANSAC).
         C25 / C26 = fitted - design as before, against the same limits. The design-start result is kept in
         out["coarse"]["design_start"]. Because C24 is not PASS whenever the coarse pose is used, a result that
         uses it is never PASS (state = worst of C24, C25, C26).
       - COST: the search runs on every estimate (measured, docs/v020_sensors/LIDAR_COARSE_SEARCH.md section 5); the
         second count of every point and the second fit run only when the coarse pose is used.
       - READING TO CONFIRM (reported to the user, not decided here): the user decision of 2026-12-17 "MISSING
         planes: excluded from the pose fit (never fit on too few points)" is applied at the pose the fit starts
         from: a plane MISSING at the design pose only because the sensor is not there is fitted when it reaches
         its floor at the coarse pose. C24 keeps it MISSING.

Crop boxes and point floors (lead decision 2026-12-16: R2-G-lidar's committed values wherever they exist, cited; else
a PROPOSED method parameter, never a limit):
  - hall liners x = +-7.66 (tools/gates/r2_planes.py:30-31 `HALL_WALLS` face), band 0.15 m (tools/gates/lidar_geometry.py:29
    `BAND_M`, used by r2_planes.py:37 `wall_fit`), at least 3000 points per scan (r2_planes.py:26 `WALL_MIN_POINTS`,
    used per scan at :70).
    WEST liner: y in [-41.4, -37.2] and [-22.8, -18.6] ONLY (r2_planes.py:29-31: "y ranges clear of the radar backdrop
    (x = -7.56, y -37..-23) and the end walls"; an earlier version of this file cropped y [-37.2, -22.8], exactly the
    backdrop stretch: fixed, review F2), z 0.3-1.15 m (tools/gates/lidar_geometry.py:29 `Z_LO, Z_HI`).
    EAST liner (CROP CHANGE, user decision 2026-12-17 option 2 "crop the east liner to its visible part", made before
    any judged run, limits unchanged): y in [-33.45, -26.55], z 4.5-4.95 m (LINER_E_Y_RANGES, LINER_E_Z; crop
    correction 2026-12-17, lead decision B2, computation fix of the geometry input: was y [-33.6, -26.4], z 4.5-5.0,
    computed with the beam origin 0.0362 m above the mount). Computed from the
    composed campus v0.6.6 scene, not from recorded points: tools/v020/calibration/visibility.py `east-liner-crop`
    (geometric estimate, ours, not NVIDIA): face samples every 0.05 m on x = 7.66 whose straight segment to the OS1 beam
    origin AT the mount (r01_lidar_slot -0.1 / 0 / 2.06 m in base_link, MyBots-Isaac v0.2.0; the OS1 prim's own
    0.03622 m, OS1.usd `/OS1/sensor` xformOp:translate, is removed by lidar_prim.place) meets no hall render mesh
    other than the liner and no vehicle cell, and whose elevation lies within the profile's emitter elevations (-21.48 .. +20.93 deg), at EVERY deck yaw of the turn
    (1 deg steps, 360 samples); largest axis-aligned box of such cells with no other surface in front of the face
    within the band. Before (C8 run 1, 0 points in every scan): y [-41.4, -37.2] and [-22.8, -18.6], z 0.3-1.15, hidden
    from the roof OS1 by the MIDDLE (vertical) facets of the camera wall panels CalPanel_0 / CalPanel_5 (r 4.5 m, +-50
    deg, z 1.15-2.15 m; MyBots-Campus blender/build_calibration_hall.py:9, :28-29, :224-236) and the camera backdrop
    segments CalBackdrop_Cam_00..11 (r 5.7 m, z 0..3.7 m, :345-355), which cover the whole east liner below z 4.3 m;
  - hall floor z = 0.01 (r2_planes.py:27 `FLOOR_Z`), box of r2_planes.py:47-49 `ground_corridor`: z below 0.5 m, more
    than 3.4 m from the turntable centre (r2_planes.py:28 `TT_CENTRE, TT_EXCL_M`), |x| < 7.66 - 0.3,
    -41.7 + 0.3 < y < -18.3 - 0.3; at least 300 points per scan (r2_planes.py:27 `GROUND_MIN_POINTS`, per scan :93). Not taken from R2: its
    heading corridor (|lateral| < 2 m, 3-10 m ahead), which fits a static capture, not a full turn; and a lower z bound
    (R2 has none): z above FLOOR_Z - 0.15 (PROPOSED method parameter);
  - boards (camera-wall facets, floor ChArUco, lidar-camera board; R2 has no boards): points within 0.15 m of the plane
    (the R2 band) whose projection lies inside the surveyed outline shrunk by EDGE_MARGIN_M 0.05 m, at least
    MIN_BOARD_POINTS 300 per scan (both PROPOSED method parameters; per scan as the R2 floors, MISSING basis);
  - the Lambert reflectance panels are NOT used as planes (lead decision 2026-12-16 (5): the rules' CAL-L plane list is
    board outlines, hall liners and floor, read literally);
  - RANSAC (R2 has none; R2 uses the median of the band): threshold RANSAC_THRESHOLD_M 0.03 m, RANSAC_ITERS 200
    iterations, seed 0 (PROPOSED method parameters).
"""
from __future__ import annotations

import math

import numpy as np

PLANE_BAND_M = 0.15          # tools/gates/lidar_geometry.py:29 BAND_M (R2-G-lidar); method, not a limit
EDGE_MARGIN_M = 0.05         # outline shrink so board edges / holes do not enter (PROPOSED method parameter)
RANSAC_THRESHOLD_M = 0.03    # RANSAC inlier distance (PROPOSED method parameter; R2-G-lidar has no RANSAC)
RANSAC_ITERS = 200           # (PROPOSED method parameter)
MIN_WALL_POINTS = 3000       # tools/gates/r2_planes.py:26 WALL_MIN_POINTS
MIN_GROUND_POINTS = 300      # tools/gates/r2_planes.py:27 GROUND_MIN_POINTS
MIN_BOARD_POINTS = 300       # R2 has no boards: PROPOSED method parameter
MIN_SCANS = 5                # tools/gates/r2_planes.py:26 MIN_SCANS (walls: used at :88; ground: :94)
LINER_X = 7.66               # r2_planes.py:30-31 liner faces
LINER_Y_RANGES = ((-41.4, -37.2), (-22.8, -18.6))   # r2_planes.py:30-31, clear of the radar backdrop (:29)
LINER_Z = (0.3, 1.15)        # tools/gates/lidar_geometry.py:29 Z_LO, Z_HI
# East liner crop: CROP CHANGE (user decision 2026-12-17 option 2, before any judged run; no limit or floor changed):
# the part of the east liner face the roof OS1 sees over the whole turn, from the scene geometry
# (tools/v020/calibration/visibility.py east-liner-crop; geometric estimate, ours, not NVIDIA). See the docstring.
# CROP CORRECTION 2026-12-17 (lead decision B2: computation fix of the geometry input, before any judged run; the box is
# recomputed from the scene with the beam origin AT the mount, as lidar_prim.place puts it, before any count in it;
# no tuning to points). Was y (-33.6, -26.4), z (4.5, 5.0), computed with the origin 0.0362 m too high.
LINER_E_Y_RANGES = ((-33.45, -26.55),)
LINER_E_Z = (4.5, 4.95)
FLOOR_Z = 0.01               # r2_planes.py:27
FLOOR_Z_MAX = 0.5            # r2_planes.py:47 (Pm[:, 2] < 0.5)
FLOOR_X = (-7.66 + 0.3, 7.66 - 0.3)                 # r2_planes.py:49
FLOOR_Y = (-41.7 + 0.3, -18.3 - 0.3)                # r2_planes.py:49
TURNTABLE_EXCLUDE_M = 3.4    # r2_planes.py:28 TT_EXCL_M
MIN_POINTS = {"wall": MIN_WALL_POINTS, "floor": MIN_GROUND_POINTS, "board": MIN_BOARD_POINTS}
# Floor counting per class (user decision 2026-12-17, option 3; tools/gates/r2_planes.py:88 walls, :93-95 ground):
SCAN_RULE = {"wall": "min_scans", "floor": "every_scan", "board": "every_scan"}
MISSING_BASIS = ("full recording, per scan with R2's scan counts (user decision 2026-12-17, option 3): a wall (floor "
                 "3000) is MISSING unless at least MIN_SCANS 5 scans hold 3000 in its crop (R2's wall count); "
                 "a ground-floor plane (floor 300: floor and boards) is MISSING unless EVERY non-collapsed scan of the "
                 "turn (at least 5) holds 300 in its crop (R2's ground count); collapsed scans (P2) skipped as R2 does; "
                 "design mount pose")      # item 14 (writer F2): no file named that the package does not hold
# P2 (docs/CRITERION_PROPOSALS.md:59-68, APPROVED 2026-11-22): collapsed scans (runtime flag `collapsed`, read with
# tests/sim/m4_checks.py collapsed_scans, the function r2_planes.py:61 uses) are excluded from the geometry tests and
# listed by index; limit <= 0.5 % collapsed scans per run (CRITERION_PROPOSALS.md:65; tests/sim/test_m4_route.py:51
# LIDAR_COLLAPSED_MAX). Cited, not set here; exceeding it is reported (the approved P2 limit applies).
P2_COLLAPSED_MAX = 0.005
STATUS_MISSING = "incomplete: MISSING planes — report to the user"   # user decision 2026-12-17
MIN_FIT_PLANES = 2           # the existing fit minimum: two non-parallel planes (_nonparallel, 10 deg); not a limit
SUBSAMPLE_BASIS = ("fit subsample, accumulated over the turn after crop and RANSAC (no full-recording count given: "
                   "the pre-2026-12-17 basis)")
# Coarse stage (user order 2026-12-21, C5 point 14; docstring item 7). PROPOSED method parameters, never limits; they
# only choose the pose the existing fine fit starts from, and only when C24 at the design pose is not PASS and the
# coarse pose is beyond the C25 / C26 limits from the design pose (coarse_beyond_limits).
COARSE_BANDS_M = (0.60, 0.40, 0.25, PLANE_BAND_M)   # wide crop band per stage; the last stage is the fine fit's band
COARSE_MAX_ITERS = 10        # Gauss-Newton steps per band at most (each on a fresh crop at the current pose)
COARSE_STEP_M = 1e-3         # a band is done when one step moves the sensor by less than this ...
COARSE_STEP_DEG = 0.01       # ... and turns it by less than this
COARSE_TUKEY_C = 4.685       # Tukey biweight tuning constant (the usual 95 % efficiency value), in robust scales
COARSE_SCALE_FLOOR_M = RANSAC_THRESHOLD_M   # the robust scale is never taken below the fine fit's inlier distance
COARSE_SOURCE = ('user order 2026-12-21 (C5 point 14): "Fix the estimator before C5 so it can find the pose from a '
                 'misaligned start (coarse search with wide crops, then the existing fine fit)."')
COARSE_METHOD = ("point-to-plane least squares (the residual and Jacobian of _gn, one step at a time, Tukey biweight "
                 "per plane) from the design pose on wide crops of the C24 planes, band 0.60 -> 0.40 -> 0.25 -> 0.15 m, "
                 "re-cropped at the current pose after every step; outlines, edge margin, boxes and point floors of the "
                 "fine fit; no RANSAC")
COARSE_NOT_NEEDED = ("C24 is PASS at the design pose: the existing fit from the design pose is the result; the coarse "
                     "pose is recorded only")
COARSE_WITHIN_LIMITS = ("C24 is not PASS at the design pose, but the coarse pose is within the C25 / C26 limits of the "
                        "design pose on every axis: the existing fit from the design pose is the result, untouched; the "
                        "coarse pose is recorded only")
COARSE_FIT_BASIS = ("C24 is not PASS at the design pose and the coarse pose is beyond the C25 / C26 limits from it: the "
                    "existing fine fit (crop, RANSAC, floors, Gauss-Newton, one re-crop) starts at the coarse pose, on "
                    "the planes that reach their floors at the coarse pose; C24 itself stays judged at the design pose; "
                    "C25 / C26 = fitted - design")
COARSE_NOMINAL_NOTE = ("the nominal design mount, passed separately from the pose C24 / C25 / C26 are judged against in "
                       "this call (hidden-shift proof step 2 only): the coarse search starts here and offset_from_design_* "
                       "and against_limits are measured from here (user condition 2026-12-21); c24_at_design is the C24 "
                       "of this call, judged at the reference pose it was given")
COARSE_TRIGGER = ("the coarse pose is used only when C24 at the design pose is not PASS, the search converged, and its "
                  "pose is beyond the C25 limit (any of x, y, z) or the C26 limit (any of roll, pitch, yaw) from the "
                  "design pose; otherwise the design-start result is returned untouched (lead decision 2026-12-21, "
                  "review finding F1)")


# ----------------------------------------------------------------------------------------------------- geometry helpers
def quat_wxyz_to_matrix(q) -> np.ndarray:
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def matrix_to_quat_wxyz(R) -> list:
    R = np.asarray(R, float)
    t = np.trace(R)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = math.sqrt(1.0 + R[i, i] - R[j, j] - R[k, k]) * 2
        q = [0.0] * 4
        q[0] = (R[k, j] - R[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (R[j, i] + R[i, j]) / s
        q[1 + k] = (R[k, i] + R[i, k]) / s
    q = np.array(q)
    return list(q / np.linalg.norm(q) * (1 if q[0] >= 0 else -1))


def skew(v) -> np.ndarray:
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0.0]])


def exp_so3(w) -> np.ndarray:
    th = float(np.linalg.norm(w))
    if th < 1e-12:
        return np.eye(3) + skew(w)
    K = skew(np.asarray(w) / th)
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


def log_so3(R) -> np.ndarray:
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2))
    th = math.acos(c)
    if th < 1e-12:
        return np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / 2
    return th / (2 * math.sin(th)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def rpy_deg(R) -> np.ndarray:
    """Roll, pitch, yaw (deg; ZYX) of a rotation matrix: the per-axis rotation error of C26."""
    R = np.asarray(R, float)
    return np.degrees([math.atan2(R[2, 1], R[2, 2]), math.asin(max(-1.0, min(1.0, -R[2, 0]))),
                       math.atan2(R[1, 0], R[0, 0])])


# --------------------------------------------------------------------------------------- C24 plane set (rule change)
# RULE CHANGE, user decision 2026-12-17, made before any judged run; limits unchanged (rules section 13): "C24 planes
# below floor: remove them from C24's plane set, but only planes the geometric visibility check shows cannot reach the
# floor from the design mount." Removed planes are not judged, not MISSING and not in the pose fit; they are listed in
# the output as "removed by rule: <geometric reason>". planes_from_targets() keeps the full survey (visibility.py and
# the P2 report use it); c24_plane_set() applies the rule.
# ONE STANDARD (lead decision 2026-12-17 B1, as the user approved "an upper bound from the OS1 beam spacing ... if under
# 300, removed"): BEAMS, first returns, from the design mount with the beam origin AT the mount (visibility.py
# sensor_pose, computation fix B2). The OS1 profile allows maxReturns 2 (OS1_REV7_128ch10hz1024res.json:39), but C8
# run 1 shows 0 second returns in these crops (every 10th turn scan: 0 of 11 810 ChArUco-crop points, 0 of 78 385
# east-liner and 0 of 52 214 west-liner points share channel and firing time); second returns are not counted.
# Numbers below are cited from rules section 15 / VISIBILITY_CHECK.md (lead decision B3: a bound is called a bound, an
# expected count an expected count; never "at most" below a recorded value).
#   - liner_east / liner_west (wall, floor 3000 per scan, at least MIN_SCANS 5 scans): EXPECTED per-scan beam counts
#     with occlusion (visibility.py counts, every deck yaw in 1 deg steps): max 1330 (east, corrected crop) and 878
#     (west), below 3000 at every yaw; C8 run 1 recorded max 1332 / 875.
#   - calib_floor_charuco0 / 1 / 2 (board, floor 300 per scan, every scan): analytic UPPER BOUND 273 beams per scan at
#     any deck yaw (board_bound.py, occlusion ignored), below 300 in every scan; C8 run 1 recorded max 111 / 112 / 109.
_SECOND_RETURNS = ("second returns not counted: the OS1 profile allows maxReturns 2 (OS1_REV7_128ch10hz1024res.json:39) "
                   "but C8 run 1 shows 0 second returns in these crops (0 of {n} share channel and firing time, every 10th "
                   "turn scan)")
_LINER = ("geometric visibility check, beams (first returns), design mount, beam origin at the mount: EXPECTED per-scan "
          "count with occlusion (an expected count, not a bound) max {e} at any deck yaw (1 deg steps; "
          "VISIBILITY_CHECK.md table 1), below the wall floor 3000 at every yaw, so no scan is expected to reach it "
          "(C8 run 1 recorded max {r}); ")
_BOARD = ("geometric visibility check, beams (first returns), design mount, beam origin at the mount: analytic UPPER "
          "BOUND 273 beams per scan at any deck yaw (occlusion ignored; board_bound.py, VISIBILITY_CHECK.md section "
          "9), below the board floor 300 in every scan (C8 run 1 recorded max {r}); ")
REMOVED_BY_RULE = {
    "liner_east": _LINER.format(e=1330, r=1332) + _SECOND_RETURNS.format(n="78 385 points in this crop"),
    "liner_west": _LINER.format(e=878, r=875) + _SECOND_RETURNS.format(n="52 214 points in this crop"),
    "calib_floor_charuco0": _BOARD.format(r=111) + _SECOND_RETURNS.format(n="11 810 points in the three ChArUco crops"),
    "calib_floor_charuco1": _BOARD.format(r=112) + _SECOND_RETURNS.format(n="11 810 points in the three ChArUco crops"),
    "calib_floor_charuco2": _BOARD.format(r=109) + _SECOND_RETURNS.format(n="11 810 points in the three ChArUco crops"),
}
REMOVED_RULE_SOURCE = ("rule change, user decision 2026-12-17, made before any judged run; limits unchanged "
                       "(CALIBRATION_PASS_RULES_DRAFT.md sections 13 and 15; one standard, beams: lead decision "
                       "2026-12-17 B1)")


def c24_plane_set(planes, removed=None):
    """(planes C24 judges, [removed entries]) under the 2026-12-17 rule change: a plane named in REMOVED_BY_RULE is taken
    out of the set and listed with "removed by rule: <geometric reason>"."""
    rule = REMOVED_BY_RULE if removed is None else removed
    kept = [pl for pl in planes if pl["name"] not in rule]
    gone = [dict(name=pl["name"], kind=pl["kind"], state="REMOVED BY RULE", reason=f"removed by rule: {rule[pl['name']]}",
                 source=REMOVED_RULE_SOURCE) for pl in planes if pl["name"] in rule]
    return kept, gone


# ----------------------------------------------------------------------------------------------------- surveyed planes
def plane(name, normal, point, kind, outline=None, box=None) -> dict:
    n = np.asarray(normal, float)
    n = n / np.linalg.norm(n)
    return dict(name=name, n=n, d=float(n @ np.asarray(point, float)), kind=kind,
                outline=None if outline is None else np.asarray(outline, float), box=box)


def planes_from_targets(targets: dict) -> list:
    """The CAL-L planes: the boards of campus data/calibration_targets_world.json (not the reflectance panels, lead
    decision 2026-12-16 (5)) plus the hall liners and floor with R2-G-lidar's boxes."""
    out = []
    for b in targets.get("boards", []):
        out.append(plane(b["name"], b["normal"], np.mean(b["outline"], axis=0), "board", outline=b["outline"]))
    out.append(plane("liner_east", (1, 0, 0), (LINER_X, 0, 0), "wall", box=dict(y_ranges=LINER_E_Y_RANGES, z=LINER_E_Z)))
    out.append(plane("liner_west", (1, 0, 0), (-LINER_X, 0, 0), "wall", box=dict(y_ranges=LINER_Y_RANGES, z=LINER_Z)))
    tt = targets.get("turntable") or {}
    out.append(plane("floor", (0, 0, 1), (0, 0, FLOOR_Z), "floor",
                     box=dict(x=FLOOR_X, y=FLOOR_Y, z=(FLOOR_Z - PLANE_BAND_M, FLOOR_Z_MAX),
                              exclude_centre=tt.get("centre", (0, -30, 0))[:2], exclude_r=TURNTABLE_EXCLUDE_M)))
    return out


def _inside_outline(P, pl, margin):
    """Points (already near the plane) whose projection lies inside the convex outline shrunk by margin."""
    o = pl["outline"]
    n = pl["n"]
    c = o.mean(axis=0)
    inside = np.ones(len(P), bool)
    for i in range(len(o)):
        a, b = o[i], o[(i + 1) % len(o)]
        e = b - a
        inward = np.cross(n, e)
        inward /= np.linalg.norm(inward)
        if inward @ (c - a) < 0:
            inward = -inward
        inside &= (P - a) @ inward >= margin
    return inside


def crop(P, pl, band=PLANE_BAND_M, margin=EDGE_MARGIN_M) -> np.ndarray:
    """Mask of world points inside the plane's crop box (method, not a limit). The floor uses R2's z box instead of
    the band."""
    bx = pl.get("box") or {}
    m = np.ones(len(P), bool) if "z" in bx and pl["kind"] == "floor" else np.abs(P @ pl["n"] - pl["d"]) <= band
    if pl["outline"] is not None:
        m[m] = _inside_outline(P[m], pl, margin)
    for ax, k in ((0, "x"), (1, "y"), (2, "z")):
        if k in bx:
            m &= (P[:, ax] > bx[k][0]) & (P[:, ax] < bx[k][1])
    if "y_ranges" in bx:
        m &= np.any([(P[:, 1] > lo) & (P[:, 1] < hi) for lo, hi in bx["y_ranges"]], axis=0)
    if "exclude_centre" in bx:
        c = np.asarray(bx["exclude_centre"], float)
        m &= np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) > bx["exclude_r"]
    return m


def ransac_plane(P, threshold=RANSAC_THRESHOLD_M, iters=RANSAC_ITERS, seed=0):
    """RANSAC plane (Fischler & Bolles 1981): best 3-point plane by inlier count, refined by least squares (SVD) on its
    inliers. -> (normal, d, inlier mask)."""
    rng = np.random.default_rng(seed)
    best = None
    n_pts = len(P)
    if n_pts < 3:
        return None, None, np.zeros(n_pts, bool)
    for _ in range(iters):
        a, b, c = P[rng.choice(n_pts, 3, replace=False)]
        nn = np.cross(b - a, c - a)
        ln = np.linalg.norm(nn)
        if ln < 1e-9:
            continue
        nn /= ln
        inl = np.abs((P - a) @ nn) <= threshold
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None:
        return None, None, np.zeros(n_pts, bool)
    Q = P[best]
    c = Q.mean(axis=0)
    # full_matrices=False: only the 3 x 3 right factor is needed. The default (full_matrices=True) builds the N x N
    # left factor: C8 run 1 asked for 272938 x 272938 float64 = 555 GiB (MemoryError, CAL-L null). Computation fix.
    nn = np.linalg.svd(Q - c, full_matrices=False)[2][-1]
    inl = np.abs((P - c) @ nn) <= threshold
    return nn, float(nn @ c), inl


# ----------------------------------------------------------------------------------------------------- de-skew
def chassis_pose_lookup(t_s, chassis_pos, chassis_quat_xyzw):
    """Per-physics-step PhysX read-back (poses.npz) -> function(t_ns array) -> (R (N,3,3), p (N,3)), linear
    interpolation between steps as mybots_runtime.sensors.deskew._pose_lookup (normalised quaternion lerp)."""
    from mybots_runtime.sensors.deskew import _pose_lookup
    q = np.asarray(chassis_quat_xyzw, float)
    poses = [(float(t) * 1e9, [*p, qq[3], qq[0], qq[1], qq[2]]) for t, p, qq in zip(t_s, chassis_pos, q)]
    look = _pose_lookup(poses)
    t0, t1 = float(t_s[0]) * 1e9, float(t_s[-1]) * 1e9

    def at(t_ns):
        t_ns = np.asarray(t_ns, float)
        if t_ns.min() < t0 - 1e6 or t_ns.max() > t1 + 1e6:
            raise ValueError("point time outside the recorded per-step poses")
        u, inv = np.unique(np.round(t_ns, -4), return_inverse=True)     # 10 us groups, as deskew_to_map
        P = look(u)
        R = np.array([quat_wxyz_to_matrix(p[3:]) for p in P])
        return R[inv], P[inv, :3]
    return at


def sensor_points(scans):
    """[(row, points N x >= 5)] -> (sensor-frame xyz, absolute time ns) stacked."""
    xyz, t = [], []
    for row, pts in scans:
        a = np.asarray(pts, float)
        if not len(a):
            continue
        xyz.append(a[:, :3])
        t.append(row["t_ns"] + a[:, 4])
    if not xyz:
        return np.zeros((0, 3)), np.zeros(0)
    return np.concatenate(xyz), np.concatenate(t)


def to_world(p_s, Rc, tc, Re, te):
    return np.einsum("nij,nj->ni", Rc, p_s @ Re.T + te) + tc


def collapsed_report(collapsed, run_scans: int, turn_indices) -> dict:
    """P2 on one lidar stream: collapsed = the runtime's collapsed scan indices (m4_checks.collapsed_scans, as
    r2_planes.py:61), run_scans = scans in the run, turn_indices = the turn's scan indices. -> the indices (run and
    turn), the share per run against P2's limit (<= 0.5 % per run) and a note when it is exceeded (report only: the
    approved P2 limit applies; no state is changed here)."""
    bad = sorted(int(i) for i in collapsed)
    turn = set(int(i) for i in turn_indices)
    share = len(bad) / run_scans if run_scans else 0.0
    over = share > P2_COLLAPSED_MAX
    note = (f"collapsed scans {len(bad)} of {run_scans} ({100 * share:.2f} %) exceed P2's limit <= 0.5 % per run: "
            f"report; the approved P2 limit applies") if over else None     # bug 82: no file the package lacks
    return dict(indices=bad, indices_in_turn=[i for i in bad if i in turn], run_scans=int(run_scans),
                turn_scans=len(turn), share_run=share, limit_share=P2_COLLAPSED_MAX, over_limit=over, note=note,
                source="P2 (APPROVED 2026-11-22): collapsed scans excluded from the geometry tests and listed by "
                       "index, as R2 does")          # item 14, bug 82: no file named that the package does not hold


def full_crop_counts(scan_iter, poses, planes, design: dict, collapsed=()) -> dict:
    """Points in each plane's crop per scan, on EVERY point of the recording (MISSING_BASIS): scan_iter yields
    (index row, points N x >= 5 sensor frame) one scan at a time (memory: one scan); each scan is de-skewed with the
    recorded poses at the DESIGN mount pose (as C24). Collapsed scans (P2; row "i" in collapsed) are skipped exactly
    as R2 skips them (tools/gates/r2_planes.py:61,66 `if r["i"] in bad: continue`) and listed by index; "every scan"
    is then every non-collapsed scan. -> dict(planes={name: dict(full_count = most crop points in one scan, full_min =
    fewest, full_total, full_scans_at_floor, full_scans, min_points, scan_rule)}, scans (counted), points,
    collapsed_skipped, basis)."""
    bad = set(int(i) for i in collapsed)
    skipped = []
    look = chassis_pose_lookup(poses["t_s"], poses["chassis_pos"], poses["chassis_quat_xyzw"])
    Re0 = quat_wxyz_to_matrix(design["quaternion_wxyz"])
    te0 = np.asarray(design["translation_m"], float)
    out = {pl["name"]: dict(full_count=0, full_min=None, full_total=0, full_scans_at_floor=0, full_scans=0,
                            min_points=MIN_POINTS[pl["kind"]], scan_rule=SCAN_RULE[pl["kind"]]) for pl in planes}
    n_scans = n_points = 0
    for row, pts in scan_iter:
        if row.get("i") in bad:
            skipped.append(int(row["i"]))
            continue
        n_scans += 1
        p_s, t = sensor_points([(row, pts)])
        n_points += len(p_s)
        if len(p_s):
            Rc, tc = look(t)
            W = to_world(p_s, Rc, tc, Re0, te0)
        for pl in planes:
            c = out[pl["name"]]
            k = int(crop(W, pl).sum()) if len(p_s) else 0
            c["full_scans"] += 1
            c["full_total"] += k
            c["full_count"] = max(c["full_count"], k)
            c["full_min"] = k if c["full_min"] is None else min(c["full_min"], k)
            c["full_scans_at_floor"] += int(k >= c["min_points"])
    return dict(planes=out, scans=n_scans, points=n_points, collapsed_skipped=skipped, basis=MISSING_BASIS)


def plane_missing(kind: str, fc: dict):
    """Option 3 (user decision 2026-12-17) on one plane's full_crop_counts entry -> (missing?, reason or None).
    Wall class: >= MIN_SCANS scans at MIN_POINTS (r2_planes.py:88). Ground-floor class (floor, boards): every scan at
    MIN_POINTS and >= MIN_SCANS scans (r2_planes.py:93-95). The scans are the non-collapsed ones (full_crop_counts
    skips P2 collapsed scans as r2_planes.py:61,66)."""
    need = MIN_POINTS[kind]
    n, at = int(fc["full_scans"]), int(fc["full_scans_at_floor"])
    most, fewest = int(fc["full_count"]), fc.get("full_min")
    if SCAN_RULE[kind] == "min_scans":
        if at >= MIN_SCANS:
            return False, None
        return True, (f"{at} of {n} scans hold {need} points in the crop; a wall needs at least {MIN_SCANS} "
                      f"(most in one scan {most}, {fc['full_total']} in total)")
    if n >= MIN_SCANS and at == n:
        return False, None
    return True, (f"{n - at} of {n} scans under {need} points in the crop; a ground-floor plane needs every non-collapsed scan "
                  f"(at least {MIN_SCANS}) (fewest {fewest}, most {most} in one scan, {fc['full_total']} in total)")


# ----------------------------------------------------------------------------------------------------- the fit
def screen_matids(returns_by_target: dict, expected_ids: dict, share=0.95) -> dict:
    """CAL-P2: per target the dominant returned matId must equal the NVIDIA ID of its bound non-visual material, with at
    least `share` (95 %, frozen P2_dominant_share) of its returns. returns_by_target: {target: matId array}."""
    out, ok = {}, True
    for name, ids in returns_by_target.items():
        ids = np.asarray(ids)
        if not len(ids):
            out[name] = dict(ok=False, reason="no returns")
            ok = False
            continue
        vals, cnt = np.unique(ids, return_counts=True)
        k = int(np.argmax(cnt))
        dom, sh = int(vals[k]), float(cnt[k] / len(ids))
        good = dom == int(expected_ids[name]) and sh >= share
        ok &= good
        out[name] = dict(dominant_matid=dom, share=sh, expected=int(expected_ids[name]), ok=good)
    return dict(targets=out, session_ok=ok)


# ----------------------------------------------------------------------------------------------- CAL-P2 report (D5)
# Target prims in the room USD (campus v0.6.6 usd/MyBots_Outdoor_Research_Facility.usda composed with pxr, 2026-12-17;
# geometry from usd/layers/facility_geometry.usd): every target lies under /World/CalibrationHall:
#   camera-wall board calib_panel<N>_<F>  -> GeomSubset CalPanel_<N>/CalPanel_<N>/M_calib_panel<N>_<F> (one Mesh per
#                                           panel, one subset per facet L / M / U, each bound to M_calib_panel<N>_<F>)
#   floor ChArUco calib_floor_charuco<N>  -> GeomSubset CalFloorBoard_<N>/CalFloorBoard_<N>/M_calib_floor_charuco<N>
#   lidar-camera board                    -> GeomSubset CalLidarCameraBoard/CalLidarCameraBoard_001/
#                                           M_calib_lidar_camera_board
#   Lambert panel CalLambert_<p>          -> Xform CalLambert_<p>_Stand/CalLambert_<p>_Face (the face Mesh below it)
#   liner_east / liner_west               -> CalHall_Liner_E (x +7.66 .. +7.70) / CalHall_Liner_W (x -7.70 .. -7.66)
#   floor                                 -> CalHall_Floor
# The rule's list (CALIBRATION_PASS_RULES_DRAFT.md CAL-P2: "camera-wall boards used as planes, lidar-camera board,
# Lambert panels, hall liners and floor"); the floor ChArUco boards are listed too, as their own group "floor_board"
# labelled FLOOR_BOARD_LABEL "not in the rule's list; reported only" (CAL-L uses them as planes, planes_from_targets):
# their rows are reported but never enter the session's would_exclude (T5, 2026-12-17). A return belongs to a target when its objId's
# prim path is the target prim or below it. A return on a panel Mesh itself (objId without a per-subset entry,
# impl/utils.py:104-121) cannot be given to one facet: counted as `parent_only_returns` of each facet, not as returns.
P2_HALL = "/World/CalibrationHall"
FLOOR_BOARD_LABEL = "not in the rule's list; reported only"
NONVISUAL_JSON = "/opt/IsaacSim/kit/mdl/core/Nonvisual/nonvisual_materials.json"


# CAL-P2 targets since the user clarifications of 2026-12-22 (rules section 20.1; fourth message, point 1, relayed by
# the lead: "CAL-P2 targets = the 20 planes of C24/C25/C26 (18 camera-wall facets, lidar-camera board, floor)"). The 20
# names are written out here and must equal the C24 plane set (p2_targets(with_roles=True) raises otherwise): a later
# change of the C24 set cannot silently change what excludes a session.
P2_C4A_TARGETS = tuple(f"calib_panel{k}_{f}" for k in range(6) for f in "LMU") + ("calib_lidar_camera_board", "floor")
# report-only groups: a wrong ID is listed and raised, the session is never excluded (rules section 20.1)
P2_REPORT_ONLY_GROUPS = {
    "lambert_panel": "Lambert panel: no lidar rule judged in C4a / C4b uses it (user 2026-12-22, clarification 1)",
    "hall_liner": "hall liner: removed from C24 by rule on 2026-12-17 (rules section 13)",
    "floor_board": "floor ChArUco board: removed from C24 by rule on 2026-12-17 (rules section 13)",
}
P2_SCREENING_SCHEMA = "mybots.calibration.p2_screening/1"
P2_RULE = "CALIBRATION_PASS_RULES_DRAFT.md CAL-P2 + section 20 (user clarifications 2026-12-22)"
P2_EXCLUDED_REASON = ("CAL-P2: session excluded, wrong material ID on a target (rules CAL-P2, section 20); C24, C25 and "
                      "C26 are not computed and not judged")
P2_CANNOT_DECIDE_REASON = ("CAL-P2: the screening cannot decide for a target (rules section 20.1): the session is neither "
                           "passed nor excluded; stop and report")
NOT_JUDGED_VALUE = "not judged"
P2_DECISION_INPUTS = ("scan columns obj and matId", "index.jsonl scan times", "turn window marks of poses.npz",
                      "<sensor>_objects.json (index -> prim path)", "non-visual bindings recorded at room load",
                      "nonvisual_materials.json")


def p2_targets(targets: dict, with_roles: bool = False) -> list:
    """[{name, group, prefix, parent}] for the CAL-P2 targets of the targets file (names as calibration_targets_world).
    with_roles (the --p2-exclusion path, rules section 20.1): each entry also gets `role` ("target" for the 20 planes
    of C24 / C25 / C26, "report_only" for the rest) and `report_only_reason`; raises ValueError unless the names with
    role target, P2_C4A_TARGETS and the C24 plane set of this targets file are the same 20 names."""
    out = _p2_targets(targets)
    if not with_roles:
        return out
    for t in out:
        why = P2_REPORT_ONLY_GROUPS.get(t["group"])
        t["role"] = "report_only" if why else "target"
        if why:
            t["report_only_reason"] = why
            t["reported_only"] = True                      # p2_report: never enters the session's would_exclude
    named = sorted(t["name"] for t in out if t["role"] == "target")
    c24 = sorted(p["name"] for p in c24_plane_set(planes_from_targets(targets))[0])
    if not (named == sorted(P2_C4A_TARGETS) == c24):
        raise ValueError("CAL-P2 targets are not the 20 planes of C24 / C25 / C26 (rules section 20.1): targets file "
                         f"gives {len(named)} target(s), the C24 plane set {len(c24)}, the fixed list "
                         f"{len(P2_C4A_TARGETS)}; differing names {sorted(set(named) ^ set(P2_C4A_TARGETS) | set(c24) ^ set(P2_C4A_TARGETS))}")
    return out


def _p2_targets(targets: dict) -> list:
    import re
    out = []
    for b in targets.get("boards", []):
        n = b["name"]
        m = re.fullmatch(r"calib_panel(\d+)_([A-Z])", n)
        if m:
            mesh = f"{P2_HALL}/CalPanel_{m[1]}/CalPanel_{m[1]}"
            out.append(dict(name=n, group="camera_wall_board", prefix=f"{mesh}/M_{n}", parent=mesh))
            continue
        m = re.fullmatch(r"calib_floor_charuco(\d+)", n)
        if m:
            mesh = f"{P2_HALL}/CalFloorBoard_{m[1]}/CalFloorBoard_{m[1]}"
            out.append(dict(name=n, group="floor_board", prefix=f"{mesh}/M_{n}", parent=mesh, label=FLOOR_BOARD_LABEL,
                            reported_only=True))
            continue
        if n == "calib_lidar_camera_board":
            mesh = f"{P2_HALL}/CalLidarCameraBoard/CalLidarCameraBoard_001"
            out.append(dict(name=n, group="lidar_camera_board", prefix=f"{mesh}/M_{n}", parent=mesh))
    for p in targets.get("reflectance_panels", []):
        out.append(dict(name=p["name"], group="lambert_panel", prefix=f"{P2_HALL}/{p['name']}_Stand/{p['name']}_Face",
                        parent=None))
    out.append(dict(name="liner_east", group="hall_liner", prefix=f"{P2_HALL}/CalHall_Liner_E", parent=None))
    out.append(dict(name="liner_west", group="hall_liner", prefix=f"{P2_HALL}/CalHall_Liner_W", parent=None))
    out.append(dict(name="floor", group="hall_floor", prefix=f"{P2_HALL}/CalHall_Floor", parent=None))
    return out


def load_nonvisual_spec(path=NONVISUAL_JSON) -> dict:
    import json
    with open(path) as f:
        return json.load(f)


def expected_matid(binding: dict, spec: dict):
    """(NVIDIA ID or None, reason) of one bound non-visual material {base, coating, attributes}: base and coating
    numbers from nonvisual_materials.json (the rule's source, e.g. calibration_lambertian 47 at :51, steel 2 at :6),
    combined as NVIDIA's encoder does: base + (coating << 8) + (attributes << 11)
    (exts/isaacsim.core.experimental.materials/.../impl/non_visual_material.py:255-258). Attributes other than "none":
    None, because the JSON numbers them 0-4 while NVIDIA's encoder ORs the bit flags of its attribute.csv (1, 2, 4, 8);
    which one the renderer uses is UNKNOWN (no CAL-P2 target in campus v0.6.6 has attributes)."""
    if not binding.get("tagged") or binding.get("base") is None:
        return None, "no non-visual material bound"
    b = spec["nonvisualbase"].get(binding["base"])
    c = spec["nonvisualcoating"].get(binding.get("coating") or "none")
    if b is None or c is None:
        return None, f"token not in nonvisual_materials.json: base {binding['base']!r}, coating {binding.get('coating')!r}"
    if any(a != "none" for a in binding.get("attributes") or ["none"]):
        return None, f"attributes {binding['attributes']}: JSON enumeration and NVIDIA bit flags differ (UNKNOWN)"
    return int(b) + (int(c) << 8), ""


def _under(path, prefix) -> bool:
    return path is not None and (path == prefix or path.startswith(prefix + "/"))


def p2_report(counts: dict, objects: dict, targets: list, bindings: dict, spec: dict, share: float,
              unattributed: dict | None = None) -> dict:
    """CAL-P2 report for one lidar and one session (no verdict). counts: {(obj index, matId): returns} over the turn;
    objects: {obj index: prim path or None} (<id>_objects.json); targets: p2_targets(); bindings: {target name: [bound
    non-visual materials]} recorded on the run's stage (room load, usd_authoring.nonvisual_bindings_under); share: the
    frozen P2_dominant_share (95 %). Per target: expected_id, dominant_matid, dominant_share, returns, would_exclude =
    dominant != expected or share < `share`; None (listed in `not_decided`) when the expected ID is unknown or the
    target has no return in this session. Session would_exclude = any target True, except the reported-only targets
    (floor_board, FLOOR_BOARD_LABEL).
    unattributed (the --p2-exclusion path only; user 2026-12-22 evening, rules section 20.15 point 3): {target name:
    returns without an object ID or without a facet that unattributed_by_position() gave to that plane by position}.
    They are counted as WRONG: added to the target's denominator, never to a matId (`unattributed_returns`,
    `returns_counted` = returns + unattributed_returns). None (every other call): no key is added, every value is the
    one of the code before this parameter existed."""
    per, any_excl = {}, False
    for t in targets:
        ids = sorted({e for e in (expected_matid(b, spec)[0] for b in bindings.get(t["name"], [])) if e is not None})
        why = [expected_matid(b, spec)[1] for b in bindings.get(t["name"], []) if expected_matid(b, spec)[0] is None]
        hist, parent_only = {}, 0
        for (k, mat), n in counts.items():
            p = objects.get(int(k))
            if _under(p, t["prefix"]):
                hist[int(mat)] = hist.get(int(mat), 0) + int(n)
            elif t.get("parent") and p == t["parent"]:
                parent_only += int(n)
        tot = sum(hist.values())
        r = dict(group=t["group"], prim=t["prefix"], expected_id=ids[0] if len(ids) == 1 else None,
                 returns=tot, parent_only_returns=parent_only, matids={str(k): v for k, v in sorted(hist.items())})
        un = None if unattributed is None else int(unattributed.get(t["name"], 0))
        if un is not None:
            r.update(unattributed_returns=un, returns_counted=tot + un)
        if t.get("label"):
            r["label"] = t["label"]
        if len(ids) != 1:
            r["expected_note"] = (f"{len(ids)} expected IDs {ids}" if ids else "no expected ID") + (f"; {why}" if why else "")
        if tot:
            dom = max(hist, key=lambda k: (hist[k], -k))
            r.update(dominant_matid=dom, dominant_share=hist[dom] / (tot + (un or 0)))
        elif un:                                           # only unattributed returns: every one is WRONG
            r.update(dominant_matid=None, dominant_share=0.0)
        else:
            r.update(dominant_matid=None, dominant_share=None)
        if r["expected_id"] is None or not (tot + (un or 0)):
            r["would_exclude"] = None
            r["not_decided"] = "expected ID unknown" if r["expected_id"] is None else "no returns on this target"
        else:
            r["would_exclude"] = r["dominant_matid"] != r["expected_id"] or r["dominant_share"] < share
        if not t.get("reported_only"):                     # floor boards: reported only (T5)
            any_excl |= r["would_exclude"] is True
        per[t["name"]] = r
    return dict(targets=per, would_exclude=any_excl, share_limit=share,
                not_decided=[k for k, v in per.items() if v["would_exclude"] is None],
                reported_only=[t["name"] for t in targets if t.get("reported_only")])


def p2_decision(report: dict, roles: dict, sensor_id: str, share: float, max_sessions: int, problems=(),
                facts=None) -> dict:
    """The CAL-P2 screening decision of one session (rules section 20.7: decided from matId and objId only, written to
    disk before C24 - C26 are computed). Pure: `report` is p2_report()'s output (built from the (obj, matId) counts of
    the turn's scans, the objects table and the recorded bindings), `roles` {target name: "target" | "report_only"}
    with the reason for report-only ({name: (role, reason)}), `problems` a list of texts that make the screening
    impossible (columns or table missing, a fit scan outside the screened window), `facts` counts of the screened
    window (scans, returns). No parameter carries a point position, an intensity, a pose or a plane.
    decision: "cannot decide" (any problem, or one of the 20 targets has no return or no single expected ID; wins),
    else "excluded" (any target wrong: dominant matId is not the expected ID, or its share < `share`), else
    "not excluded". Report-only panels never change the decision; their wrong IDs are listed."""
    per = (report or {}).get("targets") or {}
    tg, ro, undecided, excl, ro_wrong = {}, {}, {}, [], []
    keys = ("group", "prim", "expected_id", "returns", "matids", "dominant_matid", "dominant_share")
    for name in sorted(roles):
        role, why = roles[name]
        r = per.get(name)
        if r is None:
            if role == "target":
                undecided[name] = "not in the report"
            continue
        row = {k: r.get(k) for k in keys}
        if "unattributed_returns" in r:                    # rules section 20.15 point 3: counted as WRONG
            row.update(unattributed_returns=r["unattributed_returns"], returns_counted=r["returns_counted"])
        known = r.get("expected_id") is not None and bool(r.get("returns_counted", r.get("returns")))
        row["wrong"] = (r["dominant_matid"] != r["expected_id"] or r["dominant_share"] < share) if known else None
        if role == "target":
            tg[name] = row
            if not known:
                undecided[name] = ("expected ID unknown" + (f" ({r['expected_note']})" if r.get("expected_note") else "")
                                   if r.get("expected_id") is None else "no returns on this target in the turn")
            elif row["wrong"]:
                excl.append(name)
        else:
            row["report_only_reason"] = why
            ro[name] = row
            if row["wrong"]:
                ro_wrong.append(name)
    for name in P2_C4A_TARGETS:
        if name not in tg and name not in undecided:
            undecided[name] = "not a target of this targets file"
    problems = [str(p) for p in problems]
    decision = "cannot decide" if (undecided or problems) else ("excluded" if excl else "not excluded")
    out = dict(schema=P2_SCREENING_SCHEMA, sensor_id=sensor_id, decision=decision, excluded=decision == "excluded",
               excluded_by=excl, report_only_wrong=ro_wrong, undecided=undecided, problems=problems,
               targets=tg, report_only=ro,
               share_limit={"value": share, "key": "P2_dominant_share (C2)"},
               max_sessions={"value": max_sessions, "key": "P2_max_sessions (C3), per C4a job (rules section 20.2)"},
               inputs=list(P2_DECISION_INPUTS), rule=P2_RULE)
    out.update(facts or {})
    return out


# Returns without an object ID or without a facet on a judged plane (user 2026-12-22 evening, rules section 20.15 point
# 3, verbatim: "Don't stop the queue for a count above 0. Assign them to the plane by position and count them as WRONG
# in the existing 95 % check (C2). Below 95 % = session excluded, as now. If they can't be assigned to a plane, list
# them. If the fit used any of them, stop and report. Always report the counts. C2's limit is unchanged.")
P2_UNATTRIBUTED_RULE = ("rules section 20.15 point 3 (user 2026-12-22 evening): a return without an object ID (scan "
                        "column obj < 0, an index not in the objects table, objId 0 or no prim path) or without a facet "
                        "(on the mesh of a target that has facet subsets) is given by position to every one of the 20 "
                        "planes whose crop holds it (crop() at the DESIGN mount pose, de-skewed with the recorded "
                        "poses: the assignment of the C24 counts and of the fit's first crop) and counted there as "
                        "WRONG in the C2 share; in no crop: listed, not counted")
P2_UNATTRIBUTED_KINDS = ("no_object", "no_facet")
P2_UNATTRIBUTED_INPUT = ("x, y, z and point time of the returns without an object ID or facet only, with poses.npz and "
                         "the design mount (their assignment to a plane by position; rules section 20.15 point 3)")
P2_FIT_USED_UNASSIGNED = ("CAL-P2: the pose fit could use returns without an object ID or facet that could not be "
                          "assigned to a plane (rules section 20.15 point 3: \"If the fit used any of them, stop and "
                          "report.\"): stop and report")


def assign_by_position(W, planes) -> np.ndarray:
    """(N, len(planes)) bool: world point k lies in the crop of plane j (crop(), the C24 / fit crop; method, not a
    limit). A point may lie in more than one crop; the fit uses it for each of them, so it is counted for each."""
    W = np.asarray(W, float).reshape(-1, 3)
    if not len(W) or not planes:
        return np.zeros((len(W), len(planes)), bool)
    return np.stack([crop(W, pl) for pl in planes], axis=1)


def fit_use_of_points(p_s, t_ns, poses, planes, res: dict, design: dict) -> dict:
    """Could the pose fit of `res` (fit_pose / fit_pose_coarse output) have used any of the points (sensor frame p_s,
    absolute times t_ns)? Checked conservatively on EVERY given point (the fit uses a random subsample of them and
    RANSAC drops more): a point counts as used when it lies in the crop of a plane of the fit at a pose the fit crops
    at: the design pose (planes_in_fit), the start pose of a coarse start (fit_start; such a result is never PASS),
    and the fitted pose (planes_fitted). -> dict(points, used, by_pose={pose: count}, planes={plane: count})."""
    p_s = np.asarray(p_s, float).reshape(-1, 3)
    out = dict(points=int(len(p_s)), used=0, by_pose={}, planes={}, rule=P2_UNATTRIBUTED_RULE)
    if not len(p_s) or "C24" not in (res or {}):
        return out
    by_name = {pl["name"]: pl for pl in planes}
    Rc, tc = chassis_pose_lookup(poses["t_s"], poses["chassis_pos"], poses["chassis_quat_xyzw"])(t_ns)
    checks = [("design", design, res.get("planes_in_fit") or [])]
    if isinstance(res.get("fit_start"), dict):
        checks.append(("fit_start", res["fit_start"], res.get("planes_in_fit") or []))
    if isinstance(res.get("fitted"), dict):
        checks.append(("fitted", res["fitted"], res.get("planes_fitted") or []))
    used = np.zeros(len(p_s), bool)
    for label, pose, names in checks:
        pls = [by_name[n] for n in names if n in by_name]
        W = to_world(p_s, Rc, tc, quat_wxyz_to_matrix(pose["quaternion_wxyz"]), np.asarray(pose["translation_m"], float))
        m = assign_by_position(W, pls)
        out["by_pose"][label] = int(m.any(axis=1).sum()) if m.size else 0
        for j, pl in enumerate(pls):
            k = int(m[:, j].sum())
            if k:
                out["planes"][pl["name"]] = out["planes"].get(pl["name"], 0) + k
        if m.size:
            used |= m.any(axis=1)
    out["used"] = int(used.sum())
    return out


def _gn(p_s, Rc, tc, groups, Re, te, iters=15):
    """Gauss-Newton on the extrinsic (Re, te) minimising sum (n_k . (Rc (Re p + te) + tc) - d_k)^2 over the points of
    every plane group [(idx, n, d)]. Rotation update Re <- exp(w) Re."""
    for _ in range(iters):
        J, r = [], []
        for idx, n, d in groups:
            q = p_s[idx] @ Re.T                                    # Re p
            pw = np.einsum("nij,nj->ni", Rc[idx], q + te) + tc[idx]
            r.append(pw @ n - d)
            a = np.einsum("nij,i->nj", Rc[idx], n)                 # n^T Rc
            Jw = np.cross(q, a)                                    # d/dw of n^T Rc (w x q) = (q x a) . w
            J.append(np.hstack([Jw, a]))
        J, r = np.vstack(J), np.concatenate(r)
        dx = np.linalg.lstsq(J, -r, rcond=None)[0]
        Re = exp_so3(dx[:3]) @ Re
        te = te + dx[3:]
        if np.linalg.norm(dx) < 1e-10:
            break
    return Re, te


class Missing(str):
    """A plane with fewer points than its floor (MIN_POINTS): the reason text, with the count, the floor and the stage
    ("crop" or "RANSAC") attached."""
    def __new__(cls, text, points, min_points, stage):
        obj = super().__new__(cls, text)
        obj.points, obj.min_points, obj.stage = int(points), int(min_points), stage
        return obj


def _plane_sets(W, planes):
    """Crop + RANSAC per plane on world points -> {name: inlier indices} (planes with too few points: a Missing reason
    str). Point floors per kind: MIN_POINTS (R2's 3000 wall / 300 ground, cited above; boards PROPOSED)."""
    out = {}
    for pl in planes:
        need = MIN_POINTS[pl["kind"]]
        idx = np.flatnonzero(crop(W, pl))
        if len(idx) < need:
            out[pl["name"]] = Missing(f"fewer than {need} points in the crop ({len(idx)})", len(idx), need, "crop")
            continue
        _, _, inl = ransac_plane(W[idx])
        idx = idx[inl]
        out[pl["name"]] = idx if len(idx) >= need else Missing(
            f"RANSAC kept {len(idx)} points (fewer than {need})", len(idx), need, "RANSAC")
    return out


C24_INCOMPLETE = "INCOMPLETE"


def c24_state(failed, mount_ok, missing, not_used=()) -> str:
    """C24 (T2, 2026-12-17): FAIL on a failing used plane or without two non-parallel passing planes (as before);
    otherwise INCOMPLETE (not passed) when any plane the rule expects (CAL-L: board outlines, hall liners, floor;
    planes_from_targets) is MISSING, i.e. has fewer points than its floor MIN_POINTS; PASS only with every expected
    plane present. A FAIL stays a FAIL with planes missing (incomplete flag and list beside it). not_used: planes present
    in the full recording but under the floor in the fit subsample (not judged): INCOMPLETE as well."""
    if failed or not mount_ok:
        return "FAIL"
    return C24_INCOMPLETE if (missing or not_used) else "PASS"


def _nonparallel(normals, min_angle_deg=10.0) -> bool:
    return any(abs(float(a @ b)) < math.cos(math.radians(min_angle_deg))
               for i, a in enumerate(normals) for b in normals[i + 1:])


def fit_pose(scans, poses, planes, design: dict, range_accuracy_m: float, limits: dict, full_counts=None,
             removed_by_rule=(), start=None, start_full_counts=None, _points=None) -> dict:
    """scans: [(index row, points N x >= 5 sensor frame)]; poses: dict(t_s, chassis_pos, chassis_quat_xyzw) from
    poses.npz; planes: planes_from_targets(); design: the mount (translation_m, quaternion_wxyz in base_link);
    limits: frozen values (L_plane_m, L_trans_floor_m, L_rot_deg). -> CAL-L checks C24-C26 and the fitted pose.
    C24 per used plane at the design pose, plus the mount condition (two non-parallel passing planes). The pose fit
    uses only the planes C24 judges (PASS or FAIL; crop and RANSAC at the design pose, then once more at the fitted
    pose); a FAIL plane stays in, so an offset sensor is measured rather than left without planes.
    full_counts: full_crop_counts() of the whole recording; MISSING is then decided on it (MISSING_BASIS, option 3,
    plane_missing), else on the subsample (SUBSAMPLE_BASIS). The fit uses only the planes C24 judges (PASS / FAIL):
    MISSING and NOT USED planes are excluded (user decision 2026-12-17).
    removed_by_rule: c24_plane_set()'s removed entries (planes taken out of C24 by the 2026-12-17 rule change; `planes`
    must not hold them): listed in the output only, never judged, never MISSING, never fitted.
    start (coarse stage, docstring item 7; None = the design pose, the path of every call before 2026-12-21): the pose
    {translation_m, quaternion_wxyz} the fine fit starts from. C24 is judged at the design pose either way; with a
    start the fit's planes are those that reach their floors at the start pose (start_full_counts = full_crop_counts
    at the start pose -> plane_missing; without it the subsample basis) and whose subsample holds the floor after
    crop and RANSAC there. _points: (p_s, t, Rc, tc) already computed by fit_pose_coarse for the same scans."""
    removed = [dict(r) for r in removed_by_rule]
    clash = {r["name"] for r in removed} & {pl["name"] for pl in planes}
    if clash:
        raise ValueError(f"planes removed by rule are still in the C24 plane set: {sorted(clash)}")
    p_s, t = sensor_points(scans) if _points is None else _points[:2]
    if not len(p_s):
        return dict(state="NOT JUDGED", reason="no lidar points", removed_by_rule=removed)
    if _points is None:
        Rc, tc = chassis_pose_lookup(poses["t_s"], poses["chassis_pos"], poses["chassis_quat_xyzw"])(t)
    else:
        Rc, tc = _points[2:]
    Re0 = quat_wxyz_to_matrix(design["quaternion_wxyz"])
    te0 = np.asarray(design["translation_m"], float)
    by_name = {pl["name"]: pl for pl in planes}
    lim_plane = float(limits["L_plane_m"])
    W0 = to_world(p_s, Rc, tc, Re0, te0)
    sets0 = _plane_sets(W0, planes)
    full = (full_counts or {}).get("planes") if full_counts else None
    basis = MISSING_BASIS if full is not None else SUBSAMPLE_BASIS
    per_plane = {}
    missing, not_used = [], []
    for name, idx in sets0.items():
        pl = by_name[name]
        need = MIN_POINTS[pl["kind"]]
        cnt = dict(subsample_count=int(crop(W0, pl).sum()), basis=basis)
        fc = full.get(name) if full is not None else None
        if fc is not None:
            cnt.update(full_count=int(fc["full_count"]), full_total=int(fc["full_total"]),
                       full_scans_at_floor=int(fc["full_scans_at_floor"]), full_scans=int(fc["full_scans"]))
            if fc.get("full_min") is not None:
                cnt["full_min"] = int(fc["full_min"])
            is_missing, why = plane_missing(pl["kind"], fc)
        else:
            is_missing = isinstance(idx, str)
        if is_missing:
            if fc is not None:
                reason = f"full recording, {SCAN_RULE[pl['kind']]}: {why}"
                m = dict(name=name, points=cnt["full_count"], min_points=need, stage="crop", **cnt)
            else:
                reason = str(idx)
                m = dict(name=name, points=idx.points, min_points=idx.min_points, stage=idx.stage, **cnt)
            per_plane[name] = dict(state="MISSING", reason=reason, points=m["points"], min_points=need,
                                   stage=m["stage"], kind=pl["kind"], used_in_fit=False, **cnt)
            missing.append(m)
            continue
        if isinstance(idx, str):                 # present in the full recording, too thin in the fit subsample
            reason = (f"present in the full recording ({cnt['full_scans_at_floor']} scans with >= {need} points in the "
                      f"crop) but the fit subsample is under the floor: {idx}; excluded from the pose fit")
            per_plane[name] = dict(state="NOT USED", reason=reason, points=idx.points, min_points=need,
                                   stage=idx.stage, kind=pl["kind"], used_in_fit=False, **cnt)
            not_used.append(dict(name=name, points=idx.points, min_points=need, stage=idx.stage, **cnt))
            continue
        med = float(np.median(W0[idx] @ pl["n"] - pl["d"]))
        per_plane[name] = dict(points=int(len(idx)), median_design_m=med, limit_m=lim_plane, kind=pl["kind"],
                               normal=pl["n"].tolist(), state="PASS" if abs(med) <= lim_plane else "FAIL",
                               used_in_fit=True, **cnt)
    passing = [n for n, v in per_plane.items() if v["state"] == "PASS"]
    failed = [n for n, v in per_plane.items() if v["state"] == "FAIL"]
    mount_ok = len(passing) >= 2 and _nonparallel([by_name[n]["n"] for n in passing])
    out = dict(planes=per_plane, planes_passed=len(passing), nonparallel_passing=mount_ok, missing=missing,
               not_used=not_used, missing_basis=basis, removed_by_rule=removed)
    reason = None if mount_ok else "fewer than two non-parallel passing planes (R2-G-lidar mount pass)"
    if (missing or not_used) and not reason:
        parts = []
        if missing:
            parts.append("planes MISSING (fewer points than MIN_POINTS): " + ", ".join(
                f"{m['name']} {m['points']} < {m['min_points']} ({m['stage']})" for m in missing))
        if not_used:
            parts.append("planes NOT USED (present, fit subsample under MIN_POINTS): " + ", ".join(
                f"{m['name']} {m['points']} < {m['min_points']} ({m['stage']})" for m in not_used))
        reason = "; ".join(parts)
    out["C24"] = dict(state=c24_state(failed, mount_ok, missing, not_used), failed=failed, reason=reason,
                      incomplete=bool(missing or not_used), missing=missing, not_used=not_used,
                      status_text=STATUS_MISSING if missing else None, scan_rule=dict(SCAN_RULE), min_scans=MIN_SCANS,
                      missing_basis=basis, planes_expected=len(planes), removed_by_rule=removed,
                      min_points=dict(MIN_POINTS), min_points_source="estimators/lidar.py MIN_POINTS (wall 3000 / "
                      "ground 300 per scan: R2's floors, used per scan; board 300 PROPOSED); "
                      "scan counts: walls >= MIN_SCANS 5 scans (as R2), floor and boards every non-collapsed scan (as R2; "
                      "P2 collapsed scans skipped as R2 does), user "
                      "decision 2026-12-17 option 3",                # item 14: no file the package does not hold
                      basis="median signed distance at the DESIGN mount pose, per used plane")
    # the planes C24 judges (PASS / FAIL); MISSING and NOT USED are never fitted (user decision 2026-12-17)
    usable = [n for n, v in per_plane.items() if v["state"] in ("PASS", "FAIL")]
    Re_s, te_s, judged_by = Re0.copy(), te0.copy(), "judged by C24"
    if start is not None:
        # coarse stage (docstring item 7): the same fine fit, started at `start`; its planes are the ones that reach
        # their floors AT THE START POSE (same floors, same per-scan rule). C24 above is not touched.
        Re_s = quat_wxyz_to_matrix(start["quaternion_wxyz"])
        te_s = np.asarray(start["translation_m"], float)
        sets0 = _plane_sets(to_world(p_s, Rc, tc, Re_s, te_s), planes)
        sfull = (start_full_counts or {}).get("planes") if start_full_counts else None
        usable, start_planes = [], {}
        for name in per_plane:
            fc = sfull.get(name) if sfull is not None else None
            gone, why = plane_missing(by_name[name]["kind"], fc) if fc is not None else (False, None)
            thin = isinstance(sets0[name], str)
            start_planes[name] = dict(in_fit=not (gone or thin),
                                      reason=(f"full recording at the start pose: {why}" if gone else
                                              f"fit subsample at the start pose: {sets0[name]}" if thin else None))
            if fc is not None:
                start_planes[name].update(full_count=int(fc["full_count"]), full_total=int(fc["full_total"]),
                                          full_scans_at_floor=int(fc["full_scans_at_floor"]),
                                          full_scans=int(fc["full_scans"]))
            if not (gone or thin):
                usable.append(name)
        for name, v in per_plane.items():
            v["used_in_fit"] = name in usable
        out["fit_start"] = dict(translation_m=te_s.tolist(), quaternion_wxyz=matrix_to_quat_wxyz(Re_s),
                                planes=start_planes, basis=MISSING_BASIS.replace("design mount pose", "start pose")
                                if sfull is not None else SUBSAMPLE_BASIS)
        judged_by = "at their floors at the start pose"
    out["planes_in_fit"] = sorted(usable)
    out["planes_excluded_from_fit"] = sorted(n for n in per_plane if n not in usable)
    if len(usable) < MIN_FIT_PLANES or not _nonparallel([by_name[n]["n"] for n in usable]):
        out["C25"] = out["C26"] = dict(
            state="FAIL", fit_possible=False,
            reason=(f"pose fit not possible: fewer than {MIN_FIT_PLANES} non-parallel planes {judged_by} "
                    f"({len(usable)}: {', '.join(sorted(usable)) or 'none'}; MISSING / NOT USED excluded); never PASS"))
        return out
    Re, te = _gn(p_s, Rc, tc, [(sets0[n], by_name[n]["n"], by_name[n]["d"]) for n in usable], Re_s, te_s)
    Wf = to_world(p_s, Rc, tc, Re, te)                       # once more: crop and RANSAC at the fitted pose
    judged_planes = [by_name[n] for n in usable]
    sets1 = {n: v for n, v in _plane_sets(Wf, judged_planes).items() if not isinstance(v, str)}
    if len(sets1) >= 2 and _nonparallel([by_name[n]["n"] for n in sets1]):
        Re, te = _gn(p_s, Rc, tc, [(v, by_name[n]["n"], by_name[n]["d"]) for n, v in sets1.items()], Re, te)
        Wf = to_world(p_s, Rc, tc, Re, te)
    for n, v in sets1.items():
        per_plane[n]["median_fitted_m"] = float(
            np.median(Wf[v] @ by_name[n]["n"] - by_name[n]["d"]))
    dt = te - te0
    dR = rpy_deg(Re0.T @ Re)
    lim_t = max(float(limits["L_trans_floor_m"]), float(range_accuracy_m))
    lim_r = float(limits["L_rot_deg"])
    out.update(planes_fitted=sorted(sets1),
               fitted=dict(translation_m=te.tolist(), quaternion_wxyz=matrix_to_quat_wxyz(Re)),
               design=dict(translation_m=te0.tolist(), quaternion_wxyz=list(design["quaternion_wxyz"])),
               translation_error_m=dt.tolist(), rotation_error_rpy_deg=dR.tolist(),
               C25=dict(state="PASS" if np.all(np.abs(dt) <= lim_t) else "FAIL", limit_m=lim_t, fit_possible=True,
                        limit_source="max(L_trans_floor_m, profile rangeAccuracyM)", value_m=float(np.abs(dt).max())),
               C26=dict(state="PASS" if np.all(np.abs(dR) <= lim_r) else "FAIL", limit_deg=lim_r, fit_possible=True,
                        value_deg=float(np.abs(dR).max())))
    return out


# ------------------------------------------------------------------------------------------------- coarse stage
def _coarse_crop(P, pl, band) -> np.ndarray:
    """crop() with a wide band (coarse stage only; never used for judging): boards and walls |distance to the surveyed
    plane| <= band; the floor, whose crop is R2's z box, a z box of +-band about FLOOR_Z. Outline, edge margin and the
    x / y boxes are those of crop()."""
    if pl["kind"] == "floor" and "z" in (pl.get("box") or {}):
        return crop(P, dict(pl, box=dict(pl["box"], z=(FLOOR_Z - band, FLOOR_Z + band))))
    return crop(P, pl, band=band)


def _coarse_step(p_s, Rc, tc, groups, Re, te):
    """One Gauss-Newton step of _gn's point-to-plane problem (same residual, same Jacobian, same update), with a
    Tukey biweight per point (iteratively re-weighted least squares; Beaton & Tukey, Technometrics 16(2), 1974; NOT
    CONFIRMED: not fetched): per plane, scale s = max(COARSE_SCALE_FLOOR_M, 1.4826 x median |residual|), weight
    (1 - (r / (COARSE_TUKEY_C s))^2)^2 inside COARSE_TUKEY_C s, 0 outside. A wide crop also holds other surfaces
    (boards standing in the floor's z box, a neighbouring facet): once the plane's own points are near it they set
    the scale and the others get weight 0; while the plane is far the scale is large and every point counts."""
    J, r = [], []
    for idx, n, d in groups:
        q = p_s[idx] @ Re.T
        res = (np.einsum("nij,nj->ni", Rc[idx], q + te) + tc[idx]) @ n - d
        a = np.einsum("nij,i->nj", Rc[idx], n)
        u = res / (COARSE_TUKEY_C * max(COARSE_SCALE_FLOOR_M, 1.4826 * float(np.median(np.abs(res)))))
        w = np.where(np.abs(u) < 1.0, 1.0 - u * u, 0.0)              # sqrt of the biweight (1 - u^2)^2
        J.append(np.hstack([np.cross(q, a), a]) * w[:, None])
        r.append(res * w)
    dx = np.linalg.lstsq(np.vstack(J), -np.concatenate(r), rcond=None)[0]
    return exp_so3(dx[:3]) @ Re, te + dx[3:]


def coarse_search(p_s, Rc, tc, planes, design: dict, bands=COARSE_BANDS_M, max_iters=COARSE_MAX_ITERS) -> dict:
    """Coarse pose of the lidar in base_link from a misaligned start (docstring item 7). p_s, Rc, tc: sensor-frame
    points and the chassis pose of each point's own time (as fit_pose). From the design pose: per band of `bands`
    (wide to PLANE_BAND_M), crop every plane at the current pose with that band, one Gauss-Newton step (_gn) on all
    crops that hold their point floor, repeat on a fresh crop until a step is below COARSE_STEP_M / COARSE_STEP_DEG.
    -> dict(found, reason, translation_m, quaternion_wxyz, offset_from_design_m / _rpy_deg, stages=[per band: steps,
    planes, points, converged]). found is False (pose None) when fewer than two non-parallel planes hold their floor
    in a crop or a band does not settle within max_iters steps. Recorded NVIDIA points only; nothing is simulated."""
    Re0 = quat_wxyz_to_matrix(design["quaternion_wxyz"])
    te0 = np.asarray(design["translation_m"], float)
    Re, te = Re0.copy(), te0.copy()
    stages = []
    out = dict(found=False, reason=None, translation_m=None, quaternion_wxyz=None, stages=stages,
               bands_m=[float(b) for b in bands], max_iters_per_band=int(max_iters), step_m=COARSE_STEP_M,
               step_deg=COARSE_STEP_DEG, tukey_c=COARSE_TUKEY_C, scale_floor_m=COARSE_SCALE_FLOOR_M,
               method=COARSE_METHOD, source=COARSE_SOURCE)
    for band in bands:
        st = dict(band_m=float(band), steps=0, converged=False)
        stages.append(st)
        for _ in range(max_iters):
            W = to_world(p_s, Rc, tc, Re, te)
            groups, names = [], []
            for pl in planes:
                idx = np.flatnonzero(_coarse_crop(W, pl, band))
                if len(idx) >= MIN_POINTS[pl["kind"]]:
                    groups.append((idx, pl["n"], pl["d"]))
                    names.append(pl["name"])
            st.update(planes=len(names), points=int(sum(len(g[0]) for g in groups)))
            if len(groups) < MIN_FIT_PLANES or not _nonparallel([g[1] for g in groups]):
                out["reason"] = (f"band {band:g} m, step {st['steps'] + 1}: fewer than {MIN_FIT_PLANES} non-parallel "
                                 f"planes hold their point floor in the wide crop ({len(names)}: "
                                 f"{', '.join(names) or 'none'})")
                return out
            Re1, te1 = _coarse_step(p_s, Rc, tc, groups, Re, te)
            d_m = float(np.linalg.norm(te1 - te))
            d_deg = float(np.degrees(np.linalg.norm(log_so3(Re.T @ Re1))))
            Re, te = Re1, te1
            st["steps"] += 1
            st.update(last_step_m=d_m, last_step_deg=d_deg)
            if d_m < COARSE_STEP_M and d_deg < COARSE_STEP_DEG:
                st["converged"] = True
                break
        if not st["converged"]:
            out["reason"] = f"band {band:g} m: not settled after {max_iters} steps (last step {d_m:.4g} m, {d_deg:.4g} deg)"
            return out
    out.update(found=True, translation_m=te.tolist(), quaternion_wxyz=matrix_to_quat_wxyz(Re),
               offset_from_design_m=(te - te0).tolist(), offset_from_design_rpy_deg=rpy_deg(Re0.T @ Re).tolist())
    return out


def _fit_summary(res: dict) -> dict:
    """The fit part of a fit_pose result (kept as coarse.design_start when the coarse pose is used)."""
    keys = ("planes_in_fit", "planes_excluded_from_fit", "planes_fitted", "fitted", "translation_error_m",
            "rotation_error_rpy_deg", "C25", "C26")
    return {k: res[k] for k in keys if k in res}


def coarse_beyond_limits(coarse: dict, range_accuracy_m: float, limits: dict) -> dict:
    """Is the coarse pose further from the design pose than C25 / C26 allow? The limits are the ones fit_pose() judges
    C25 / C26 against (read here, never changed): translation max(L_trans_floor_m, rangeAccuracyM) per axis, rotation
    L_rot_deg per axis (roll, pitch, yaw), and the comparison is theirs (beyond = strictly above on any axis).
    -> dict(beyond, limit_m, limit_deg, offset_max_m, offset_max_deg). This only chooses the START of the fit
    (docstring item 7); it judges nothing."""
    lim_t = max(float(limits["L_trans_floor_m"]), float(range_accuracy_m))
    lim_r = float(limits["L_rot_deg"])
    dt = np.abs(np.asarray(coarse["offset_from_design_m"], float))
    dr = np.abs(np.asarray(coarse["offset_from_design_rpy_deg"], float))
    return dict(beyond=bool(np.any(dt > lim_t) or np.any(dr > lim_r)), limit_m=lim_t, limit_deg=lim_r,
                offset_max_m=float(dt.max()), offset_max_deg=float(dr.max()))


def fit_pose_coarse(scans, poses, planes, design: dict, range_accuracy_m: float, limits: dict, full_counts=None,
                    removed_by_rule=(), full_counts_at=None, nominal=None) -> dict:
    """fit_pose() with the coarse stage (docstring item 7; user order 2026-12-21, C5 point 14).
    1. fit_pose() exactly as before (design-pose start).
    2. coarse_search() always runs and is recorded in out["coarse"] (pose, offset from the design, stages, used).
    3. Only when C24 at the design pose is not PASS, the search converged AND its pose is beyond the C25 / C26 limits
       from the design pose (coarse_beyond_limits; lead decision 2026-12-21 after review finding F1): fit_pose(start=
       coarse pose); C24 is the same design-pose C24; the fine fit starts at the coarse pose on the planes at their
       floors there (full_counts_at(pose) -> full_crop_counts of the whole recording at that pose, when given); the
       design-start fit is kept in out["coarse"]["design_start"]. Such a result is never PASS (C24 is not PASS).
    4. In every other case (C24 PASS; C24 not PASS with the coarse pose within the limits, e.g. an aligned sensor
       with a plane MISSING; no coarse pose; an exception) the object of step 1 is returned untouched, plus the key
       "coarse": every other key is bit-identical to fit_pose() alone.
    Not covered by the coarse start: a sensor misaligned by less than the limits (old design-start path).
    A failure inside the coarse stage never removes the design-start result: it is recorded (coarse.error).

    USER CONDITION 2026-12-21 ("Off by more than the limits" must be measured against the nominal design mount only.
    The estimator must never read the true pose or the injected shift."): the coarse search starts at, and
    coarse_beyond_limits measures from, the NOMINAL design mount. `design` is that pose in every room run
    (estimate.lidar_part: meta.json `extrinsic` = the vehicle release's mount, sensors/models.py sensor_extrinsic) and
    `nominal` stays None. Only the hidden-shift proof's step 2 judges against another reference (design + shift,
    handed in as `design` by tests/v020_calibration/hidden_shift_proof.py); it passes the recorded nominal mount as
    `nominal`, so the search and the limit comparison still use the nominal mount and never the reference of step 2
    (new key coarse.trigger_reference, written only then). This module takes poses only as arguments: it opens no
    file of a run folder and knows no shift, seed or proof result (tests/v020_calibration/test_lidar_nominal_only.py).
    With nominal None, or equal to design, every value is the one of the code before this parameter existed."""
    trig = design if nominal is None else nominal
    p_s, t = sensor_points(scans)
    pts = None
    if len(p_s):
        pts = (p_s, t, *chassis_pose_lookup(poses["t_s"], poses["chassis_pos"], poses["chassis_quat_xyzw"])(t))
    res = fit_pose(scans, poses, planes, design, range_accuracy_m, limits, full_counts=full_counts,
                   removed_by_rule=removed_by_rule, _points=pts)
    if pts is None or "C24" not in res:
        res["coarse"] = dict(searched=False, found=False, used=False, reason="no lidar points", source=COARSE_SOURCE)
        return res
    c24 = res["C24"]["state"]
    try:
        coarse = coarse_search(pts[0], pts[2], pts[3], planes, trig)
    except Exception as e:                                   # noqa: BLE001 - the design-start result must survive
        res["coarse"] = dict(searched=True, found=False, used=False, error=f"{type(e).__name__}: {e}",
                             reason="the coarse search raised; the design-start result stands", source=COARSE_SOURCE,
                             c24_at_design=c24)
        return res
    coarse.update(searched=True, used=False, c24_at_design=c24, trigger=COARSE_TRIGGER)
    if nominal is not None:
        coarse["trigger_reference"] = dict(
            translation_m=[float(v) for v in nominal["translation_m"]],
            quaternion_wxyz=[float(v) for v in nominal["quaternion_wxyz"]], note=COARSE_NOMINAL_NOTE)
    if coarse["found"]:
        coarse["against_limits"] = coarse_beyond_limits(coarse, range_accuracy_m, limits)
    if c24 == "PASS":
        coarse["reason"] = COARSE_NOT_NEEDED + (
            "" if coarse["found"] else f" (the coarse search found no pose: {coarse['reason']})")
    elif not coarse["found"]:
        coarse["reason"] = f"C24 is {c24} at the design pose, but the coarse search found no pose: {coarse['reason']}"
    elif not coarse["against_limits"]["beyond"]:
        coarse["reason"] = COARSE_WITHIN_LIMITS
    else:
        start = dict(translation_m=coarse["translation_m"], quaternion_wxyz=coarse["quaternion_wxyz"])
        try:
            sfull = full_counts_at(start) if full_counts_at is not None else None
            res2 = fit_pose(scans, poses, planes, design, range_accuracy_m, limits, full_counts=full_counts,
                            removed_by_rule=removed_by_rule, start=start, start_full_counts=sfull, _points=pts)
        except Exception as e:                               # noqa: BLE001 - as above
            coarse.update(error=f"{type(e).__name__}: {e}",
                          reason="the fit from the coarse pose raised; the design-start result stands")
            res["coarse"] = coarse
            return res
        coarse.update(used=True, reason=COARSE_FIT_BASIS, design_start=_fit_summary(res))
        if sfull is not None:
            coarse["start_full_counts"] = dict(scans=sfull["scans"], points=sfull["points"],
                                               collapsed_skipped=sfull["collapsed_skipped"])
        res = res2
    res["coarse"] = coarse
    return res


def lambert_contrast(intensity_10, intensity_80) -> dict:
    """CAL-P3 / C4: NOT JUDGED in v0.2.0; IQRs listed only."""
    def iqr(a):
        a = np.asarray(a, float)
        return [float(np.percentile(a, 25)), float(np.percentile(a, 75))] if len(a) else None
    return dict(state="NOT JUDGED", reason="C4: reflectance not judged in v0.2.0", iqr_10=iqr(intensity_10),
                iqr_80=iqr(intensity_80))
