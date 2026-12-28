"""Camera projection functions for the Isaac camera lens models (pure numpy; CAMERA_LENS_PLAN.md item 4).

Every function maps points in the camera's ROS optical frame (x right, y down, z forward, metres) to pixel
coordinates of the RENDERED image. Conventions follow the RTX renderer as documented by Isaac's own helpers
(omni.syntheticdata.helpers for fisheyePolynomial; omni.replicator.core camera_projection_utils for the OpenCV /
Kannala-Brandt / RadTanThinPrism models):

- the lens models work at a NOMINAL resolution (fthetaWidth x fthetaHeight, or the opencv `imageSize`) with the optical
  centre (cx, cy) in nominal pixels;
- the renderer maps nominal pixels to the render resolution with ONE isotropic scale s = render_width / nominal_width,
  about the image centres (`nominal_to_render`).

A camera model (the `lens_model` dict recorded in sensors/<id>/meta.json, see `model_from_profile`) is projected with
`project(model, pts_optical)`. Points behind the camera or outside the lens' field of view come back as NaN.
"""
from __future__ import annotations

import math
from typing import Dict, Sequence

import numpy as np

EPS = 1e-12
MODELS = ("pinhole", "fisheyePolynomial", "fisheyeKannalaBrandtK3", "fisheyeOpenCV", "fisheyeRadTanThinPrism",
          "fisheyeEquidistant", "fisheyeOrthographic", "fisheyeEquisolid", "opencvPinhole", "opencvFisheye")

# Fallback values of the NVIDIA OmniLensDistortion schemas (Isaac 6.1:
# /opt/IsaacSim/extscache/omni.usd.schema.omni_lens_distortion-1.0.0+00c488ae/usd_plugins/generatedSchema.usda,
# OmniLensDistortionOpenCvFisheyeAPI :223-266, OmniLensDistortionOpenCvPinholeAPI :268-). The renderer uses the schema
# fallback for an attribute the USD does not author, and profile_camera.optical_attributes copies AUTHORED values only,
# so a missing attribute must read as the schema fallback here (not as 0).
SCHEMA_FALLBACKS = {
    "opencvFisheye": dict(cx=1024.0, cy=512.0, fx=900.0, fy=800.0, imageSize=(2048, 1024),
                          k1=0.00245, k2=0.0, k3=0.0, k4=0.0),
    "opencvPinhole": dict(cx=1024.0, cy=512.0, fx=900.0, fy=800.0, imageSize=(2048, 1024),
                          k1=0.0, k2=0.0, k3=0.0, k4=0.0, k5=0.0, k6=0.0, p1=0.0, p2=0.0,
                          s1=0.0, s2=0.0, s3=0.0, s4=0.0),
}
SCHEMA_OF_MODEL = {"opencvFisheye": "OmniLensDistortionOpenCvFisheyeAPI", "opencvPinhole": "OmniLensDistortionOpenCvPinholeAPI"}


# ------------------------------------------------------------------------------------------------------- helpers
def nominal_to_render(u, v, nominal_wh: Sequence[float], render_wh: Sequence[float]):
    """Nominal-resolution pixels -> rendered-image pixels (isotropic scale by width, about the centres)."""
    W, H = float(nominal_wh[0]), float(nominal_wh[1])
    w, h = float(render_wh[0]), float(render_wh[1])
    s = w / W
    return w / 2 + s * (np.asarray(u) - W / 2), h / 2 + s * (np.asarray(v) - H / 2)


def render_to_nominal(u, v, nominal_wh, render_wh):
    W, H = float(nominal_wh[0]), float(nominal_wh[1])
    w, h = float(render_wh[0]), float(render_wh[1])
    s = w / W
    return W / 2 + (np.asarray(u) - w / 2) / s, H / 2 + (np.asarray(v) - h / 2) / s


def _angles(P):
    """(theta: angle to the optical axis, rho: distance from the axis, x, y, z) of optical-frame points."""
    P = np.asarray(P, dtype=np.float64).reshape(-1, 3)
    x, y, z = P[:, 0], P[:, 1], P[:, 2]
    rho = np.hypot(x, y)
    return np.arctan2(rho, z), rho, x, y, z


def _radial(x, y, rho, r_px, cx, cy):
    """Nominal pixels for a radial image distance r_px along the point's azimuth (y down)."""
    ux = np.where(rho > EPS, x / np.maximum(rho, EPS), 0.0)
    uy = np.where(rho > EPS, y / np.maximum(rho, EPS), 0.0)
    return cx + r_px * ux, cy + r_px * uy


# ------------------------------------------------------------------------------------------------------- f-theta
def ftheta_theta(poly: Sequence[float], r_px):
    """fisheyePolynomial: angle (rad) at nominal radial distance r (px): theta = A + B r + C r^2 + D r^3 + E r^4 + F r^5."""
    r = np.asarray(r_px, dtype=np.float64)
    out = np.zeros_like(r)
    for c in reversed(list(poly) + [0.0] * (6 - len(poly))):
        out = out * r + c
    return out


def _ftheta_dtheta(poly, r):
    p = list(poly) + [0.0] * (6 - len(poly))
    return p[1] + r * (2 * p[2] + r * (3 * p[3] + r * (4 * p[4] + r * 5 * p[5])))


def ftheta_radius(poly: Sequence[float], theta, r_max: float, iters: int = 30):
    """Inverse of ftheta_theta on [0, r_max] (Newton with bisection fallback; the polynomial is monotonic there)."""
    th = np.asarray(theta, dtype=np.float64)
    lo, hi = np.zeros_like(th), np.full_like(th, float(r_max))
    th_max = ftheta_theta(poly, r_max)
    r = np.clip(th / max(th_max, EPS) * r_max, 0, r_max)
    for _ in range(iters):
        f = ftheta_theta(poly, r) - th
        lo = np.where(f < 0, r, lo); hi = np.where(f >= 0, r, hi)
        d = _ftheta_dtheta(poly, r)
        rn = r - f / np.where(np.abs(d) > EPS, d, EPS)
        bad = (rn <= lo) | (rn >= hi) | ~np.isfinite(rn)
        r = np.where(bad, (lo + hi) / 2, rn)
    return r


# ------------------------------------------------------------------------------------------------------- models
def _pinhole(m, P):
    _, _, x, y, z = _angles(P)
    fx, fy, cx, cy = m["fx"], m["fy"], m["cx"], m["cy"]
    with np.errstate(divide="ignore", invalid="ignore"):
        u, v = fx * x / z + cx, fy * y / z + cy
    bad = z <= 1e-6
    return np.where(bad, np.nan, u), np.where(bad, np.nan, v)


def _fisheye_polynomial(m, P):
    th, rho, x, y, _ = _angles(P)
    W, H = m["nominal_wh"]
    poly = m["poly"]
    r_edge = W / 2.0                                       # syntheticdata: the solver's working range starts at the edge
    r_max = max(r_edge, math.hypot(W, H))                  # monotonic range used for the inverse
    r = ftheta_radius(poly, th, r_max)
    u, v = _radial(x, y, rho, r, m["cx"], m["cy"])
    out = th > math.radians(m.get("max_fov_deg", 360.0) / 2.0) + 1e-9
    return np.where(out, np.nan, u), np.where(out, np.nan, v)


def _kannala_brandt(m, P):
    """OpenCV fisheye (Kannala-Brandt): theta_d = theta (1 + k1 th^2 + k2 th^4 + k3 th^6 + k4 th^8).
    Same as NVIDIA's omni.replicator.core camera_projection_utils._distort_opencv_fisheye (theta = atan2(r, z), so points
    behind the camera project outward; NaN only beyond an authored max_fov_deg)."""
    th, rho, x, y, _ = _angles(P)
    k = list(m["k"]) + [0.0] * (4 - len(m["k"]))
    t2 = th * th
    thd = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))
    s = np.where(rho > EPS, thd / np.maximum(rho, EPS), 0.0)
    u, v = m["fx"] * x * s + m["cx"], m["fy"] * y * s + m["cy"]
    out = th > math.radians(m.get("max_fov_deg", 360.0) / 2.0) + 1e-9
    return np.where(out, np.nan, u), np.where(out, np.nan, v)


def _rad_tan_thin_prism(m, P):
    """FisheyeRadTanThinPrism (Fisheye624): evaluated in a y-up normalised frame as the renderer does, then flipped."""
    th, rho, x, yd, _ = _angles(P)
    y = -yd                                                # y up
    k = list(m["k"]) + [0.0] * (6 - len(m["k"]))
    p = list(m.get("p", [0, 0])); s = list(m.get("s", [0, 0, 0, 0]))
    thd = th.copy(); tp = th ** 3
    for i in range(6):
        thd = thd + k[i] * tp
        tp = tp * th * th
    inv = np.where(rho > EPS, 1.0 / np.maximum(rho, EPS), 0.0)
    xr, yr = thd * x * inv, thd * y * inv
    xr2, yr2 = xr * xr, yr * yr
    rd2 = xr2 + yr2; rd4 = rd2 * rd2
    uu = xr + (2 * xr2 + rd2) * p[0] + 2 * xr * yr * p[1] + s[0] * rd2 + s[1] * rd4
    vv = yr + (2 * yr2 + rd2) * p[1] + 2 * xr * yr * p[0] + s[2] * rd2 + s[3] * rd4
    f = m["f"]
    u, v = m["cx"] + f * uu, m["cy"] - f * vv
    out = th > math.radians(m.get("max_fov_deg", 360.0) / 2.0) + 1e-9
    return np.where(out, np.nan, u), np.where(out, np.nan, v)


def _opencv_pinhole(m, P):
    """OpenCV pinhole with rational radial k1..k6, tangential p1, p2 and thin prism s1..s4 (y down)."""
    _, _, x, y, z = _angles(P)
    k = list(m.get("k", [])) + [0.0] * (6 - len(m.get("k", [])))
    p = list(m.get("p", [0, 0])); s = list(m.get("s", [0, 0, 0, 0]))
    with np.errstate(divide="ignore", invalid="ignore"):
        a, b = x / z, y / z
    r2 = a * a + b * b; r4 = r2 * r2; r6 = r4 * r2
    rad = (1 + k[0] * r2 + k[1] * r4 + k[2] * r6) / (1 + k[3] * r2 + k[4] * r4 + k[5] * r6)
    uu = a * rad + 2 * p[0] * a * b + p[1] * (r2 + 2 * a * a) + s[0] * r2 + s[1] * r4
    vv = b * rad + p[0] * (r2 + 2 * b * b) + 2 * p[1] * a * b + s[2] * r2 + s[3] * r4
    u, v = m["fx"] * uu + m["cx"], m["fy"] * vv + m["cy"]
    bad = z <= 1e-6
    return np.where(bad, np.nan, u), np.where(bad, np.nan, v)


def _ideal_fisheye(m, P):
    """Ideal fisheye mappings with focal length f (nominal px): equidistant r = f th, orthographic r = f sin th,
    equisolid r = 2 f sin(th / 2)."""
    th, rho, x, y, _ = _angles(P)
    kind = m["model"]
    if kind == "fisheyeEquidistant":
        r = m["f"] * th
    elif kind == "fisheyeOrthographic":
        r = m["f"] * np.sin(np.minimum(th, math.pi / 2))
    else:
        r = 2 * m["f"] * np.sin(th / 2)
    u, v = _radial(x, y, rho, r, m["cx"], m["cy"])
    out = th > math.radians(m.get("max_fov_deg", 180.0) / 2.0) + 1e-9
    if kind == "fisheyeOrthographic":
        out = out | (th > math.pi / 2)
    return np.where(out, np.nan, u), np.where(out, np.nan, v)


_FN = {"pinhole": _pinhole, "fisheyePolynomial": _fisheye_polynomial, "fisheyeKannalaBrandtK3": _kannala_brandt,
       "fisheyeOpenCV": _kannala_brandt, "opencvFisheye": _kannala_brandt, "fisheyeRadTanThinPrism": _rad_tan_thin_prism, "opencvPinhole": _opencv_pinhole,
       "fisheyeEquidistant": _ideal_fisheye, "fisheyeOrthographic": _ideal_fisheye, "fisheyeEquisolid": _ideal_fisheye}


def project(model: Dict, pts_optical) -> np.ndarray:
    """(N, 3) optical-frame points -> (N, 2) rendered-image pixels (NaN: behind the camera / outside the lens FOV)."""
    fn = _FN.get(model["model"])
    if fn is None:
        raise ValueError(f"unknown camera model {model['model']!r} (one of {MODELS})")
    u, v = fn(model, pts_optical)
    if model["model"] != "pinhole":
        u, v = nominal_to_render(u, v, model["nominal_wh"], model["render_wh"])
    return np.stack([u, v], 1)


def project_map_points(model: Dict, T_map_cam_t, T_map_cam_q, pts_map) -> np.ndarray:
    """Map-frame points through a camera with optical-frame pose (t, q wxyz in the map)."""
    from mybots_runtime import frames
    R = np.array(frames.matrix(T_map_cam_q))
    pc = (np.asarray(pts_map, float) - np.asarray(T_map_cam_t, float)) @ R
    return project(model, pc)


# ------------------------------------------------------------------------------------------------------- metadata
def model_from_attributes(attrs: Dict, render_wh: Sequence[int]) -> Dict:
    """The lens model of a profile camera from its (composed) USD camera attributes - as authored, no fitting.

    `attrs` holds the camera prim's authored attributes (cameraProjectionType, fthetaWidth/Height/Cx/Cy/MaxFov,
    fthetaPoly[A-F], p0, p1, s0..s3, omni:lensdistortion:*). NVIDIA OmniLensDistortion schemas read: opencvPinhole and
    opencvFisheye (the two the Isaac 6.1 camera page names as natively rendered); attributes not authored take the
    schema fallback (SCHEMA_FALLBACKS, listed under `defaulted`). The returned dict is what sensors/<id>/meta.json records
    as `lens_model` and what `project` consumes."""
    a = dict(attrs)
    w, h = int(render_wh[0]), int(render_wh[1])
    schema_model = a.get("omni:lensdistortion:model")
    if schema_model in SCHEMA_FALLBACKS:
        pre, fb = f"omni:lensdistortion:{schema_model}:", SCHEMA_FALLBACKS[schema_model]
        g = lambda k: float(a.get(pre + k, fb[k]))  # noqa: E731
        W, H = a.get(pre + "imageSize") or fb["imageSize"]
        base = dict(model=schema_model, source=SCHEMA_OF_MODEL[schema_model], nominal_wh=[float(W), float(H)],
                    render_wh=[w, h], fx=g("fx"), fy=g("fy"), cx=g("cx"), cy=g("cy"),
                    defaulted=sorted(k for k in fb if pre + k not in a))   # schema fallbacks used (not authored)
        if schema_model == "opencvFisheye":
            # NVIDIA OpenCV fisheye: k1..k4 only, no FOV limit attribute in the schema (generatedSchema.usda :223-266);
            # Isaac Sim 6.1 renders it only inside a disc of radius imageSize.width / 2 about the principal point, the
            # corners one flat colour (NVIDIA isaac-sim/IsaacSim issue 838; measured 2026-12-25, a known limitation);
            # the projection is the Kannala-Brandt model of camera_projection_utils._distort_opencv_fisheye.
            return dict(base, k=[g("k1"), g("k2"), g("k3"), g("k4")])
        return dict(base, k=[g("k1"), g("k2"), g("k3"), g("k4"), g("k5"), g("k6")], p=[g("p1"), g("p2")],
                    s=[g("s1"), g("s2"), g("s3"), g("s4")])
    if schema_model not in (None, ""):
        raise ValueError(f"OmniLensDistortion model {schema_model!r} has no reader (render support in Isaac 6.1: UNKNOWN)")
    proj = a.get("cameraProjectionType", "pinhole")
    if proj in (None, "", "pinhole"):
        raise ValueError("a pinhole camera has no lens model: use its K")
    W, H = float(a["fthetaWidth"]), float(a["fthetaHeight"])
    poly = [float(a.get(f"fthetaPoly{c}", 0.0)) for c in "ABCDEF"]
    base = dict(model=proj, source="cameraProjectionType", nominal_wh=[W, H], render_wh=[w, h],
                cx=float(a["fthetaCx"]), cy=float(a["fthetaCy"]), max_fov_deg=float(a.get("fthetaMaxFov", 180.0)))
    if proj == "fisheyePolynomial":
        m = dict(base, poly=poly)
        if a.get("physicalDistortionModel"):
            m["physical_distortion"] = dict(model=a["physicalDistortionModel"],
                                            coefficients=[float(x) for x in a.get("physicalDistortionCoefficients", [])])
        return m
    if proj in ("fisheyeKannalaBrandtK3", "fisheyeOpenCV"):
        f = W / 2 if proj == "fisheyeKannalaBrandtK3" else None
        return dict(base, k=poly[:4], fx=f or float(a["openCVFx"]), fy=f or float(a["openCVFy"]))
    if proj == "fisheyeRadTanThinPrism":
        return dict(base, f=W / 2, k=poly[:6], p=[float(a.get("p0", 0)), float(a.get("p1", 0))],
                    s=[float(a.get(f"s{i}", 0)) for i in range(4)])
    if proj in ("fisheyeEquidistant", "fisheyeOrthographic", "fisheyeEquisolid"):
        # the focal length of the ideal mappings is not an authored attribute: see ideal_fisheye_focal
        return dict(base, f=None, authored_poly=poly, authored_p=[float(a.get("p0", 0)), float(a.get("p1", 0))])
    raise ValueError(f"unsupported cameraProjectionType {proj!r}")


# ------------------------------------------------------------------------------------------------------- inverse
def unproject(model: Dict, uv, iters: int = 60) -> np.ndarray:
    """Rendered-image pixels -> unit ray directions in the optical frame (radial inverse by bisection along the pixel's
    azimuth about the optical centre; tangential terms are small for these lenses). Pixels outside the lens' field of
    view are clamped to its edge (max_fov). For display (Studio FOV outlines), not for metrology."""
    uv = np.asarray(uv, dtype=np.float64).reshape(-1, 2)
    if model["model"] == "pinhole":
        x = (uv[:, 0] - model["cx"]) / model["fx"]; y = (uv[:, 1] - model["cy"]) / model["fy"]
        d = np.stack([x, y, np.ones_like(x)], 1)
        return d / np.linalg.norm(d, axis=1, keepdims=True)
    un, vn = render_to_nominal(uv[:, 0], uv[:, 1], model["nominal_wh"], model["render_wh"])
    dx, dy = un - model["cx"], vn - model["cy"]
    R, phi = np.hypot(dx, dy), np.arctan2(dy, dx)
    # opencvFisheye has no FOV limit attribute (generatedSchema.usda :223-266), so no angle limit here; note that Isaac
    # Sim 6.1 does not render the whole sensor: only a disc of radius imageSize.width / 2 about the principal point,
    # the corners one flat colour (NVIDIA isaac-sim/IsaacSim issue 838; a known limitation)
    th_max = math.radians(min(model.get("max_fov_deg", 359.0 if model["model"] == "opencvFisheye" else 178.0), 359.0) / 2.0)
    if model["model"] in ("opencvPinhole", "fisheyeOrthographic"):
        th_max = min(th_max, math.radians(89.0))
    fn = _FN[model["model"]]

    def radius(th):
        P_ = np.stack([np.sin(th) * np.cos(phi), np.sin(th) * np.sin(phi), np.cos(th)], 1)
        u, v = fn(dict(model, max_fov_deg=360.0), P_)
        return np.hypot(u - model["cx"], v - model["cy"])
    lo, hi = np.zeros_like(R), np.full_like(R, th_max)
    r_hi = radius(hi)
    for _ in range(iters):
        mid = (lo + hi) / 2
        r = radius(mid)
        go_up = r < R
        lo, hi = np.where(go_up, mid, lo), np.where(go_up, hi, mid)
    th = np.where(np.nan_to_num(r_hi, nan=np.inf) <= R, th_max, (lo + hi) / 2)
    return np.stack([np.sin(th) * np.cos(phi), np.sin(th) * np.sin(phi), np.cos(th)], 1)


def border_rays(model: Dict, n_per_side: int = 12) -> np.ndarray:
    """Unit rays (optical frame) through the rendered image border, clockwise from the top-left corner."""
    w, h = model["render_wh"] if "render_wh" in model else (2 * model["cx"], 2 * model["cy"])
    t = np.linspace(0, 1, n_per_side, endpoint=False)
    pts = np.concatenate([np.stack([t * w, 0 * t], 1), np.stack([w + 0 * t, t * h], 1),
                          np.stack([w - t * w, h + 0 * t], 1), np.stack([0 * t, h - t * h], 1)])
    return unproject(model, pts)


# ------------------------------------------------------------------------------------------------------- camera_info
def camera_info(model: Dict, fit_points: int = 400) -> Dict:
    """ROS sensor_msgs/CameraInfo-equivalent description of a camera model, in RENDERED pixels (for the future ROS
    adapter; no ROS code). Exact where ROS has the model, otherwise a documented fit with its error:
      pinhole       -> plumb_bob, D = 0                                         (exact)
      opencvPinhole -> plumb_bob [k1 k2 p1 p2 k3] or rational_polynomial [k1 k2 p1 p2 k3 k4 k5 k6]   (exact; thin-prism
                       s1..s4 have no ROS field: exact only when they are 0 - `exact` says so)
      fisheye*      -> equidistant [k1 k2 k3 k4] (OpenCV fisheye / Kannala-Brandt) FITTED to the lens over its field of
                       view; `fit_max_px` / `fit_rms_px` are the radial errors of the fit in rendered pixels.
    K is [fx 0 cx; 0 fy cy; 0 0 1] row-major; P = [K | 0]; R = I."""
    import numpy as np
    if model["model"] == "pinhole":
        fx, fy, cx, cy = model["fx"], model["fy"], model["cx"], model["cy"]
        w, h = model.get("render_wh", (2 * cx, 2 * cy))
        return _ci(w, h, fx, fy, cx, cy, "plumb_bob", [0.0] * 5, exact=True)
    s = model["render_wh"][0] / model["nominal_wh"][0]
    cx, cy = nominal_to_render(np.array([model["cx"]]), np.array([model["cy"]]), model["nominal_wh"], model["render_wh"])
    cx, cy = float(cx[0]), float(cy[0])
    w, h = model["render_wh"]
    if model["model"] == "opencvFisheye":
        # exact: ROS 'equidistant' is the OpenCV fisheye model with D = [k1 k2 k3 k4], as NVIDIA's own CameraInfo
        # (/opt/IsaacSim/exts/isaacsim.ros2.core/isaacsim/ros2/core/impl/camera_info_utils.py:80-102). NVIDIA scales
        # fx/cx by width and fy/cy by height there; the renderer mapping (camera_projection_utils._nominal_to_ndc) is
        # width-isotropic. The two agree when the render keeps the nominal aspect (lens_render_size does, unless the rig
        # sets a resolution); `aspect_kept` says which case this is.
        kept = abs(w / h - model["nominal_wh"][0] / model["nominal_wh"][1]) < 1e-6
        return _ci(w, h, model["fx"] * s, model["fy"] * s, cx, cy, "equidistant", list(model["k"]) + [0.0] * (4 - len(model["k"])),
                   exact=True, aspect_kept=kept)
    if model["model"] == "opencvPinhole":
        k, p, sp = list(model["k"]) + [0] * 6, list(model["p"]) + [0, 0], model.get("s", [0, 0, 0, 0])
        rational = any(abs(x) > 0 for x in k[3:6])
        D = [k[0], k[1], p[0], p[1], k[2]] + ([k[3], k[4], k[5]] if rational else [])
        return _ci(w, h, model["fx"] * s, model["fy"] * s, cx, cy, "rational_polynomial" if rational else "plumb_bob", D,
                   exact=not any(abs(x) > 0 for x in sp), note=None if not any(sp) else "thin-prism s1..s4 not representable")
    # fisheye: radial mapping r(theta) of the model (rendered px), fitted with OpenCV's fisheye polynomial
    th_max = math.radians(min(model.get("max_fov_deg", 180.0), 359.0) / 2.0)
    th = np.linspace(1e-3, th_max * 0.999, fit_points)
    r = np.hypot(*(project(dict(model, max_fov_deg=360.0), np.stack([np.sin(th), 0 * th, np.cos(th)], 1)).T
                   - np.array([[cx], [cy]])))
    ok = np.isfinite(r)
    th, r = th[ok], r[ok]
    # r = f (th + k1 th^3 + k2 th^5 + k3 th^7 + k4 th^9): linear least squares in (f, f k1 .. f k4)
    A = np.stack([th, th ** 3, th ** 5, th ** 7, th ** 9], 1)
    a, *_ = np.linalg.lstsq(A, r, rcond=None)
    f, kk = float(a[0]), a[1:] / a[0]
    res = r - A @ a
    return _ci(w, h, f, f, cx, cy, "equidistant", [float(x) for x in kk], exact=False,
               fit_max_px=round(float(np.abs(res).max()), 4), fit_rms_px=round(float(np.sqrt((res ** 2).mean())), 4),
               fit_range_deg=round(math.degrees(float(th[-1])), 2), note=f"{model['model']} has no ROS model: equidistant fit")


def _ci(w, h, fx, fy, cx, cy, dm, D, **extra):
    return dict(width=int(w), height=int(h), distortion_model=dm, D=[float(x) for x in D],
                K=[float(fx), 0.0, float(cx), 0.0, float(fy), float(cy), 0.0, 0.0, 1.0],
                R=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                P=[float(fx), 0.0, float(cx), 0.0, 0.0, float(fy), float(cy), 0.0, 0.0, 0.0, 1.0, 0.0], **extra)
