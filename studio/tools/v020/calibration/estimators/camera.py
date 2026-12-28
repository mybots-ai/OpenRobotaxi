"""Camera extrinsic estimator (rules CAL-P4, CAL-C rows C21-C23). Processing of recorded NVIDIA RTX camera images only;
no rendering, no sensor moved or offset.

Scope (user decision 2026-12-16, APPROVAL_BATCH_1_ANSWERS.md): extrinsics ONLY. The intrinsics are the AUTHORED values
of the camera's profile, read from the recording's meta.json `intrinsics` block (pinhole: K; profile cameras:
`lens_model`). No intrinsic fit: cv2.calibrateCamera / cv2.fisheye.calibrate are never called.

Method (rules CAL-C, CAL-P4; OpenCV 4.14.0 signatures from the installed module's docstrings, CONFIRMED there only):
  - detection (detect): cv2.aruco ArucoDetector with DICT_APRILTAG_36h11 for the camera-wall grids (corner order
    top-left, top-right, bottom-right, bottom-left = OpenCV's marker corner order = the targets file's order, CAL-P4),
    DICT_5X5_250 markers 200-203 of the lidar-camera board, and cv2.aruco CharucoDetector (9 x 7 squares, 0.1 m /
    0.075 m, DICT_5X5_250, the board's marker id range) for the floor boards; ChArUco corner id i -> the board's
    `inner_corners[i]`: CONFIRMED (lead decision 2026-12-16 (2)) against the campus v0.6.6 generator, read only:
    tools/make_calib_targets.py:74-87 builds the board with cv2.aruco.CharucoBoard and writes `inner_corners_uv`
    row-major from the top-left (:79-82), blender/build_calibration_hall.py:108-111 maps them to world in that order;
    OpenCV 4.14.0 detection on the campus's own textures gives id i at inner_corners_uv[i] within 0.71 px (all 48
    corners of all 3 boards) and all 480 AprilTags with the corners in the layout order within 1.98 px
    (test_camera_estimator.py::test_campus_board_textures_match_the_corner_order_the_estimator_uses);
  - pose per frame with the authored intrinsics (frame_pose):
      pinhole / opencvPinhole: cv2.solvePnP (SOLVEPNP_SQPNP, then cv2.solvePnPRefineLM) with K = authored, zero
        distortion (every room profile authors zero, user decision 2026-12-16);
      opencvFisheye: cv2.fisheye.undistortPoints (authored K, D, no P -> normalized coordinates), then solvePnP with
        K = identity; corners at or beyond 90 deg off the axis are dropped and counted;
      fisheyePolynomial: Agent F's method (unproject with the authored f-theta polynomial, mybots projection.unproject,
        then solvePnP on the normalized rays; method NOT CONFIRMED);
  - each frame's world pose with the chassis pose of the frame's own time (per-step read-back in poses.npz) removed
    -> pose in base_link; the estimate = per-axis median over frames;
  - C21: median reprojection error (px) of all used corners, projected with the ESTIMATE (median base_link pose composed
    with each frame's chassis pose) and the authored model; the per-frame PnP reprojection median is listed. Which pose
    "the estimated pose" means is a reading of the rules: reported to the lead.
  - C22: estimate vs the design (meta.json `extrinsic`, base_link -> ROS optical frame), translation per base_link
    axis <= 1 cm, rotation per base_link axis (rotation vector of R_est R_design^T) <= 0.1 deg;
  - C23: the same detections with the wrong model (pinhole fx x 1.02, fy unchanged; fisheye as a pinhole of the same
    focal length), through the same PnP and projection: the control passes when the wrong model FAILS C21 or C22.
    fisheyePolynomial (owl, hawk): "the same focal length" is the centre focal length 1 / B of NVIDIA's f-theta
    polynomial theta = A + B r + C r^2 + ... (user decision 2026-12-19, option 1; plan section 9a-4 (a)), with the
    optical centre (fthetaCx, fthetaCy) of the recorded lens model (ftheta_centre_focal_px);
  - outliers of the normalized-ray models: fisheyePolynomial is tested in PIXELS through the authored model (plan
    section 9a-4 (e); before 2026-12-19 the threshold was 3 px / 1.0 = 3 rad and never triggered), the RANSAC
    threshold in normalized units is 3 px / (1 / B).
  - CAL-P4: at least P4_min_tags (5) distinct tags / ChArUco boards detected over the turn.
"""
from __future__ import annotations

import math

import numpy as np

MIN_POINTS_PER_FRAME = 8        # frames with fewer corners are not used for a pose (PROPOSED method parameter)
CHARUCO_SQUARES = (9, 7)        # CAL-P4 board spec (campus calibration_target_layout.json)


# ----------------------------------------------------------------------------------------------------- detection
def _cv2():
    import cv2
    return cv2


def world_tag_table(targets: dict) -> dict:
    """{(dictionary, id): 4 world corners} for the AprilTags and the lidar-camera markers; ChArUco boards separately."""
    tags, charuco = {}, []
    for b in targets.get("boards", []):
        if b.get("kind") == "apriltag_grid":
            for t in b["tags"]:
                tags[("apriltag_36h11", int(t["id"]))] = np.asarray(t["corners"], float)
        elif b.get("kind") == "lidar_camera_board":
            for t in b.get("markers", []):
                tags[("5x5_250", int(t["id"]))] = np.asarray(t["corners"], float)
        elif b.get("kind") == "charuco":
            charuco.append(b)
    return dict(tags=tags, charuco=charuco)


def detect(image, table: dict) -> dict:
    """One RGB image -> dict(points_world (N,3), points_px (N,2), labels [str]) of every detected corner with a
    surveyed world position."""
    cv2 = _cv2()
    gray = cv2.cvtColor(np.asarray(image, np.uint8), cv2.COLOR_RGB2GRAY)
    W, P, lab = [], [], []
    for dname, dict_id in (("apriltag_36h11", cv2.aruco.DICT_APRILTAG_36h11), ("5x5_250", cv2.aruco.DICT_5X5_250)):
        det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(dict_id), cv2.aruco.DetectorParameters())
        corners, ids, _ = det.detectMarkers(gray)
        if ids is None:
            continue
        for c, i in zip(corners, ids.ravel()):
            w = table["tags"].get((dname, int(i)))
            if w is None:
                continue
            W.extend(w)
            P.extend(np.asarray(c, float).reshape(4, 2))
            lab.extend([f"{dname}:{int(i)}:{k}" for k in range(4)])
    d55 = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)
    for b in table["charuco"]:
        lo, hi = b["marker_ids"]
        board = cv2.aruco.CharucoBoard(CHARUCO_SQUARES, float(b["square_m"]), float(b["marker_m"]), d55,
                                       np.arange(int(lo), int(hi) + 1))
        cc, ci, _, _ = cv2.aruco.CharucoDetector(board).detectBoard(gray)
        if ci is None or not len(ci):
            continue
        inner = np.asarray(b["inner_corners"], float)
        for c, i in zip(np.asarray(cc, float).reshape(-1, 2), np.asarray(ci).ravel()):
            W.append(inner[int(i)])
            P.append(c)
            lab.append(f"{b['name']}:{int(i)}")
    return dict(points_world=np.asarray(W, float).reshape(-1, 3), points_px=np.asarray(P, float).reshape(-1, 2),
                labels=lab)


def targets_seen(dets) -> set:
    """Distinct tags (AprilTag / marker ids) and ChArUco boards over all frames (CAL-P4 count)."""
    out = set()
    for d in dets:
        for l in d["labels"]:
            p = l.split(":")
            out.add(":".join(p[:2]) if p[0] in ("apriltag_36h11", "5x5_250") else p[0])
    return out


# ----------------------------------------------------------------------------------------------------- camera model
def opencv_dist(m: dict) -> np.ndarray:
    """The AUTHORED OpenCV-pinhole coefficients in OpenCV's distCoeffs order (k1, k2, p1, p2, k3, k4, k5, k6, s1, s2,
    s3, s4), from the lens model's k (k1..k6), p (p1, p2), s (s1..s4) as mybots projection._opencv_pinhole uses them."""
    k = (list(m.get("k", [])) + [0.0] * 6)[:6]
    pp = (list(m.get("p", [])) + [0.0] * 2)[:2]
    ss = (list(m.get("s", [])) + [0.0] * 4)[:4]
    return np.array([k[0], k[1], pp[0], pp[1], k[2], k[3], k[4], k[5], *ss], float)


def authored_model(intrinsics: dict) -> dict:
    """The recording's meta.json `intrinsics` -> the model used for PnP and projection (never fitted). Pinhole: K and
    no distortion (camera_build.intrinsics_meta: "none (pinhole)"; a pinhole block with other distortion text is
    refused). opencvPinhole: K (scaled from the nominal to the rendered size) and the AUTHORED coefficients
    (opencv_dist), passed to solvePnP / projectPoints (review F5; rules CAL-C, distCoeffs = authored)."""
    if intrinsics.get("K"):
        d = intrinsics.get("distortion", "none (pinhole)")
        if not str(d).startswith("none"):
            raise ValueError(f"pinhole intrinsics with distortion {d!r}: refused (no coefficients to pass)")
        K = np.asarray(intrinsics["K"], float).reshape(3, 3)
        return dict(model="pinhole", K=K, dist=np.zeros(5), fx=K[0, 0], fy=K[1, 1], cx=K[0, 2], cy=K[1, 2],
                    width=intrinsics.get("width"), height=intrinsics.get("height"))
    lm = dict(intrinsics["lens_model"])
    lm.setdefault("render_wh", [intrinsics.get("width"), intrinsics.get("height")])
    if lm["model"] == "opencvPinhole":
        nw, nh = lm.get("nominal_wh", lm["render_wh"])
        sx, sy = lm["render_wh"][0] / nw, lm["render_wh"][1] / nh
        lm["K"] = np.array([[lm["fx"] * sx, 0, lm["cx"] * sx], [0, lm["fy"] * sy, lm["cy"] * sy], [0, 0, 1.0]])
        lm["dist"] = opencv_dist(lm)
    return lm


def ftheta_centre_focal_px(model: dict) -> float:
    """fisheyePolynomial: the centre focal length 1 / B in RENDERED px per rad (d theta / d r at r = 0 is B).

    NVIDIA's polynomial (Isaac 6.1 omni.syntheticdata-0.6.17 scripts/helpers.py:572-576, `ftheta_distortion`):
    theta = poly_a + r (poly_b + r (poly_c + ...)), r in NOMINAL px from (fthetaCx, fthetaCy); our runtime uses the same
    form (mybots_runtime/sensors/projection.py:74-80). B = the recorded lens model's poly[1] (= fthetaPolyB). Nominal px
    -> rendered px with the one isotropic scale s = render width / nominal width (projection.nominal_to_render).
    User decision 2026-12-19 (option 1): C23 and the pose-fit thresholds use this f for owl and hawk."""
    poly = list(model["poly"]) + [0.0] * 6
    b = float(poly[1])
    if not (math.isfinite(b) and b > 0):
        raise ValueError(f"fisheyePolynomial with fthetaPolyB = {b!r}: no centre focal length 1 / B")
    nw = float(model.get("nominal_wh", model["render_wh"])[0])
    return float(model["render_wh"][0]) / nw / b


def wrong_model(model: dict) -> dict:
    """C23: pinhole fx x 1.02 (fy unchanged); fisheye models as a pinhole of the same focal length (fisheyePolynomial:
    f = 1 / B, ftheta_centre_focal_px, user decision 2026-12-19 option 1)."""
    if model["model"] in ("pinhole", "opencvPinhole"):
        K = np.array(model["K"] if "K" in model else [[model["fx"], 0, model["cx"]], [0, model["fy"], model["cy"]],
                                                      [0, 0, 1]], float)
        K[0, 0] *= 1.02
        return dict(model=model["model"], K=K, dist=model.get("dist", np.zeros(5)), fx=K[0, 0], fy=K[1, 1],
                    cx=K[0, 2], cy=K[1, 2], wrong="fx x 1.02")
    if model["model"] == "fisheyePolynomial":
        f = ftheta_centre_focal_px(model)
        (nw, nh), (w, h) = model.get("nominal_wh", model["render_wh"]), model["render_wh"]
        s = float(w) / float(nw)                     # projection.nominal_to_render: isotropic, about the centres
        cx, cy = w / 2 + s * (float(model["cx"]) - nw / 2), h / 2 + s * (float(model["cy"]) - nh / 2)
        K = np.array([[f, 0, cx], [0, f, cy], [0, 0, 1.0]])
        return dict(model="pinhole", K=K, fx=f, fy=f, cx=cx, cy=cy,
                    wrong="fisheyePolynomial as pinhole, f = 1 / B (centre focal length)")
    sx = model["render_wh"][0] / model.get("nominal_wh", model["render_wh"])[0]
    sy = model["render_wh"][1] / model.get("nominal_wh", model["render_wh"])[1]
    f = model.get("fx", model.get("f"))
    fy = model.get("fy", f)
    K = np.array([[f * sx, 0, model["cx"] * sx], [0, fy * sy, model["cy"] * sy], [0, 0, 1.0]])
    return dict(model="pinhole", K=K, fx=K[0, 0], fy=K[1, 1], cx=K[0, 2], cy=K[1, 2], wrong="fisheye as pinhole")


def px_per_normalized(model: dict) -> float:
    """px per normalized unit at the image centre, for the RANSAC threshold of the normalized-ray models: f = 1 / B
    for fisheyePolynomial (no `fx` / `f` in its lens model; before 2026-12-19 this fell back to 1.0, so 3 px became 3
    rad and the outlier test never triggered, plan section 9a-4); `fx` (else `f`) of the other fisheye models as
    before. A model with neither is refused (no silent 1.0)."""
    if model["model"] == "fisheyePolynomial":
        return ftheta_centre_focal_px(model)
    f = model.get("fx", model.get("f"))
    if f is None:
        raise ValueError(f"lens model {model['model']!r} has no focal length for the outlier threshold")
    return float(f)


def _normalize(model, px):
    """Pixels -> (normalized points (N,2), kept mask) for the identity-K PnP of the fisheye models."""
    cv2 = _cv2()
    from mybots_runtime.sensors import projection as PR
    if model["model"] in ("opencvFisheye", "fisheyeOpenCV", "fisheyeKannalaBrandtK3"):
        u, v = PR.render_to_nominal(px[:, 0], px[:, 1], model["nominal_wh"], model["render_wh"])
        K = np.array([[model["fx"], 0, model["cx"]], [0, model["fy"], model["cy"]], [0, 0, 1.0]])
        D = np.array((list(model.get("k", [])) + [0.0] * 4)[:4], float)
        n = cv2.fisheye.undistortPoints(np.column_stack([u, v]).reshape(-1, 1, 2), K, D).reshape(-1, 2)
        ok = np.all(np.isfinite(n), axis=1)
        return n, ok
    if model["model"] == "fisheyePolynomial":
        rays = PR.unproject(model, px)
        ok = np.all(np.isfinite(rays), axis=1) & (rays[:, 2] > 1e-6)
        n = np.where(ok[:, None], rays[:, :2] / np.where(ok, rays[:, 2], 1.0)[:, None], np.nan)
        return n, ok
    raise ValueError(f"lens model {model['model']!r} not supported by the room estimator")


def project(model, R_cw, t_cw, Pw):
    """World points through a camera (x_c = R_cw x_w + t_cw, optical frame) with the authored model -> px."""
    Pc = np.asarray(Pw, float).reshape(-1, 3) @ np.asarray(R_cw).T + np.asarray(t_cw)
    if not len(Pc):
        return np.zeros((0, 2))
    if model["model"] in ("pinhole", "opencvPinhole") and "K" in model:
        cv2 = _cv2()
        uv = cv2.projectPoints(Pc, np.zeros(3), np.zeros(3), np.asarray(model["K"], float),
                               np.asarray(model.get("dist", np.zeros(5)), float))[0].reshape(-1, 2)
        uv[Pc[:, 2] <= 1e-6] = np.nan
        return uv
    from mybots_runtime.sensors import projection as PR
    return PR.project(model, Pc)


RANSAC_REPROJ_PX = 3.0          # outlier test and solvePnPRansac threshold, px (PROPOSED method parameter: twice C21)


def _px_err(model, rvec, tvec, Pw, px):
    """Pixel distance of each corner reprojected through the AUTHORED model (NaN -> inf: outside the lens' FOV)."""
    cv2 = _cv2()
    e = np.linalg.norm(project(model, cv2.Rodrigues(rvec)[0], np.asarray(tvec).ravel(), Pw) - px, axis=1)
    return np.where(np.isfinite(e), e, np.inf)


def frame_pose(model, Pw, px):
    """PnP with the authored intrinsics -> (R_cw, t_cw, kept mask, outliers) or None. cv2.solvePnP (SQPNP, then
    solvePnPRefineLM) on all corners; where the frame has outliers (any corner reprojected more than RANSAC_REPROJ_PX
    off), cv2.solvePnPRansac (rules CAL-C: "cv2.solvePnPRansac where a frame has outliers"; lead decision 2026-12-16
    (10)) and the refinement on its inliers; at least MIN_POINTS_PER_FRAME (8) corners either way.

    fisheyePolynomial (plan section 9a-4 (e), user decision 2026-12-19 "pose-fit outlier fix"): the outlier test is
    made in PIXELS through the authored model (project -> projection.project), the RANSAC threshold in normalized units
    is RANSAC_REPROJ_PX / (1 / B), and RANSAC's inliers are re-classified in pixels from its pose (a corner far off the
    axis moves more in tan(theta) per px than one at the centre, so the normalized test alone would drop good edge
    corners). Pinhole / opencvPinhole and the opencvFisheye family: unchanged."""
    cv2 = _cv2()
    Pw = np.asarray(Pw, float)
    px = np.asarray(px, float)
    poly = model["model"] == "fisheyePolynomial"
    if "K" in model and model["model"] in ("pinhole", "opencvPinhole"):
        K, D, pts, keep = np.asarray(model["K"], float), np.asarray(model.get("dist", np.zeros(5)), float), px, \
            np.ones(len(px), bool)
        thr = RANSAC_REPROJ_PX
    else:
        pts, keep = _normalize(model, px)
        K, D = np.eye(3), np.zeros(5)
        thr = RANSAC_REPROJ_PX / px_per_normalized(model)                      # px -> normalized units
    if keep.sum() < MIN_POINTS_PER_FRAME:
        return None
    ok, rvec, tvec = cv2.solvePnP(Pw[keep], pts[keep], K, D, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        return None
    rvec, tvec = cv2.solvePnPRefineLM(Pw[keep], pts[keep], K, D, rvec, tvec)
    if poly:
        out_test = _px_err(model, rvec, tvec, Pw[keep], px[keep]) > RANSAC_REPROJ_PX
    else:
        err = np.linalg.norm(cv2.projectPoints(Pw[keep], rvec, tvec, K, D)[0].reshape(-1, 2) - pts[keep], axis=1)
        out_test = err > thr
    outliers = 0
    if np.any(out_test):
        ok, rvec, tvec, inl = cv2.solvePnPRansac(Pw[keep], pts[keep], K, D, reprojectionError=thr,
                                                 flags=cv2.SOLVEPNP_SQPNP)
        if not ok or inl is None or len(inl) < MIN_POINTS_PER_FRAME:
            return None
        idx = np.flatnonzero(keep)
        mask = np.zeros(len(px), bool)
        if poly:                                     # re-classify in pixels from RANSAC's pose (9a-4 (e))
            rvec, tvec = cv2.solvePnPRefineLM(Pw[idx[inl.ravel()]], pts[idx[inl.ravel()]], K, D, rvec, tvec)
            mask[idx[_px_err(model, rvec, tvec, Pw[keep], px[keep]) <= RANSAC_REPROJ_PX]] = True
            if mask.sum() < MIN_POINTS_PER_FRAME:
                return None
        else:
            mask[idx[inl.ravel()]] = True
        outliers = int(keep.sum() - mask.sum())
        keep = mask
        rvec, tvec = cv2.solvePnPRefineLM(Pw[keep], pts[keep], K, D, rvec, tvec)
    return cv2.Rodrigues(rvec)[0], tvec.ravel(), keep, outliers


# ----------------------------------------------------------------------------------------------------- the estimate
def _qmat(q_wxyz):
    w, x, y, z = (float(v) for v in q_wxyz)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _rotvec(R):
    cv2 = _cv2()
    return cv2.Rodrigues(np.asarray(R, float))[0].ravel()


def extrinsics(dets, chassis, model, design: dict, limits: dict) -> dict:
    """dets: per frame detect() outputs; chassis: per frame (R_wb (3,3), p_wb (3,)) from the per-step read-back at the
    frame's time; design: meta.json `extrinsic` (base_link -> optical, translation_m, quaternion_wxyz).
    -> C21 / C22 and the estimate."""
    R_bd = _qmat(design["quaternion_wxyz"])
    t_bd = np.asarray(design["translation_m"], float)
    used, per_frame_err, dropped, ransac_frames = [], [], 0, 0
    for d, (R_wb, p_wb) in zip(dets, chassis):
        if len(d["points_world"]) < MIN_POINTS_PER_FRAME:
            continue
        r = frame_pose(model, d["points_world"], d["points_px"])
        if r is None:
            continue
        R_cw, t_cw, keep, outl = r
        dropped += int((~keep).sum())
        ransac_frames += int(outl > 0)
        R_wc, t_wc = R_cw.T, -R_cw.T @ t_cw                           # optical frame in the world
        R_bo = R_wb.T @ R_wc
        t_bo = R_wb.T @ (t_wc - p_wb)
        e = np.linalg.norm(project(model, R_cw, t_cw, d["points_world"][keep]) - d["points_px"][keep], axis=1)
        per_frame_err.extend(e[np.isfinite(e)])
        used.append(dict(R_bo=R_bo, t_bo=t_bo, rot_err=_rotvec(R_bo @ R_bd.T), keep=keep, det=d, R_wb=R_wb, p_wb=p_wb))
    if not used:
        return dict(frames_used=0, C21=dict(state="NOT JUDGED", reason="no frame with a pose"),
                    C22=dict(state="NOT JUDGED", reason="no frame with a pose"))
    t_est = np.median([u["t_bo"] for u in used], axis=0)
    rv = np.median([u["rot_err"] for u in used], axis=0)               # per-axis median of the rotation error
    cv2 = _cv2()
    R_est = cv2.Rodrigues(rv.reshape(3, 1))[0] @ R_bd
    errs = []
    for u in used:                                                     # the estimate composed with each frame's chassis
        R_wc = u["R_wb"] @ R_est
        t_wc = u["R_wb"] @ t_est + u["p_wb"]
        R_cw, t_cw = R_wc.T, -R_wc.T @ t_wc
        k = u["keep"]
        e = np.linalg.norm(project(model, R_cw, t_cw, u["det"]["points_world"][k]) - u["det"]["points_px"][k], axis=1)
        errs.extend(e[np.isfinite(e)])
    med = float(np.median(errs)) if errs else float("nan")
    dt = t_est - t_bd
    drot = np.degrees(rv)
    lim_px, lim_t, lim_r = float(limits["C21_median_px"]), float(limits["C22_trans_m"]), float(limits["C22_rot_deg"])
    return dict(frames_used=len(used), corners_used=len(errs), corners_dropped=dropped, ransac_frames=ransac_frames,
                estimate=dict(translation_m=t_est.tolist(), rotation_error_base_link_deg=drot.tolist()),
                translation_error_m=dt.tolist(), per_frame_pnp_median_px=float(np.median(per_frame_err)),
                C21=dict(state="PASS" if med <= lim_px else "FAIL", median_px=med, limit_px=lim_px,
                         basis="estimate (median base_link pose) x each frame's chassis pose, authored model"),
                C22=dict(state="PASS" if np.all(np.abs(dt) <= lim_t) and np.all(np.abs(drot) <= lim_r) else "FAIL",
                         max_trans_m=float(np.abs(dt).max()), max_rot_deg=float(np.abs(drot).max()),
                         limit_m=lim_t, limit_deg=lim_r))


def judge(dets, chassis, model, design: dict, limits: dict) -> dict:
    """CAL-P4 + C21 / C22 with the authored model + C23 wrong-model control."""
    seen = targets_seen(dets)
    p4 = dict(state="PASS" if len(seen) >= int(limits["P4_min_tags"]) else "FAIL", targets_seen=len(seen),
              minimum=int(limits["P4_min_tags"]))
    out = dict(P4=p4, authored=extrinsics(dets, chassis, model, design, limits))
    if p4["state"] != "PASS":
        out["authored"]["C21"] = dict(out["authored"].get("C21", {}), state="NOT JUDGED", reason="CAL-P4 not met")
        out["authored"]["C22"] = dict(out["authored"].get("C22", {}), state="NOT JUDGED", reason="CAL-P4 not met")
        out["C23"] = dict(state="NOT JUDGED", reason="CAL-P4 not met")
        return out
    wm = wrong_model(model)
    w = extrinsics(dets, chassis, wm, design, limits)
    failed = w["C21"]["state"] == "FAIL" or w["C22"]["state"] == "FAIL"
    out["wrong_model"] = dict(model=wm["wrong"], C21=w["C21"], C22=w["C22"])
    out["C23"] = dict(state="PASS" if failed else "FAIL",
                      reason="wrong model fails C21 or C22" if failed else "wrong model passes C21 and C22")
    return out


def wrong_model_control(dets, chassis, model, design, limits):
    """C23 alone (judge() runs it with the rest)."""
    return judge(dets, chassis, model, design, limits).get("C23")
