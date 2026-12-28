"""sensor_msgs/CameraInfo for a recorded camera, with a measured statement of how well it represents the recorded lens.

Rule (owner): never approximate silently. For every camera the CameraInfo model is compared numerically with the EXACT
recorded model (`mybots_runtime.sensors.projection.project`) on rays that cover the whole image; the result goes into
the camera's `lens_model` side topic and into `recording_info`. A CameraInfo whose error exceeds the limit is not
published at all.

ROS distortion models used: `plumb_bob` [k1 k2 p1 p2 k3], `rational_polynomial` [k1 k2 p1 p2 k3 k4 k5 k6],
`equidistant` [k1 k2 k3 k4] (Kannala-Brandt: r = f (th + k1 th^3 + k2 th^5 + k3 th^7 + k4 th^9)).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional

import numpy as np

from mybots_runtime.sensors import projection

from .reader import CameraModel


@dataclass(frozen=True)
class CameraInfoResult:
    fields: Optional[dict]          # width, height, distortion_model, d, k, r, p  (None: not published)
    exact: bool                     # the ROS model is the recorded model (error below EXACT_PX everywhere)
    error: dict                     # measured: max_px, rms_px, samples, half_angle_deg (range covered), method
    source: str                     # where the CameraInfo values come from
    not_published_reason: Optional[str] = None
    opencv_note: Optional[str] = None
    beyond_90: Optional[dict] = None    # image part OpenCV cannot project: {image_half_angle_deg, pixel_share, consequence}


EXACT_PX = 1e-6


def project_camera_info(ci: dict, pts_optical: np.ndarray) -> np.ndarray:
    """Pixels of optical-frame points under a CameraInfo's K and D (the adapter's own implementation of the three ROS
    models; the tests cross-check it against OpenCV)."""
    P = np.asarray(pts_optical, np.float64).reshape(-1, 3)
    x, y, z = P[:, 0], P[:, 1], P[:, 2]
    K, D, dm = ci["k"], list(ci["d"]), ci["distortion_model"]
    fx, fy, cx, cy = K[0], K[4], K[2], K[5]
    if dm == "equidistant":
        rho = np.hypot(x, y)
        th = np.arctan2(rho, z)
        k = D + [0.0] * (4 - len(D))
        t2 = th * th
        thd = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))))
        s = np.where(rho > 1e-12, thd / np.maximum(rho, 1e-12), 0.0)
        return np.stack([fx * x * s + cx, fy * y * s + cy], 1)
    if dm in ("plumb_bob", "rational_polynomial"):
        d = D + [0.0] * (8 - len(D))
        k1, k2, p1, p2, k3, k4, k5, k6 = d[:8]
        with np.errstate(divide="ignore", invalid="ignore"):
            a, b = x / z, y / z
        r2 = a * a + b * b
        rad = (1 + r2 * (k1 + r2 * (k2 + r2 * k3))) / (1 + r2 * (k4 + r2 * (k5 + r2 * k6)))
        u = fx * (a * rad + 2 * p1 * a * b + p2 * (r2 + 2 * a * a)) + cx
        v = fy * (b * rad + p1 * (r2 + 2 * b * b) + 2 * p2 * a * b) + cy
        bad = z <= 1e-9
        return np.stack([np.where(bad, np.nan, u), np.where(bad, np.nan, v)], 1)
    raise ValueError(f"unknown distortion model {dm!r}")


def _image_rays(cam: CameraModel, n_theta: int = 1500, n_phi: int = 720):
    """Unit rays (optical frame) on a polar grid about the optical axis that land inside the image under the exact
    model, with their exact pixels. The grid reaches the image corners."""
    m = cam.projection_model
    half = math.radians(min(m.get("max_fov_deg", 179.8), 359.0) / 2.0)
    if m["model"] in ("pinhole", "opencvPinhole", "fisheyeOrthographic"):
        half = min(half, math.radians(89.9))
    th = np.linspace(0.0, half, n_theta)
    ph = np.linspace(0.0, 2 * math.pi, n_phi, endpoint=False)
    TH, PH = np.meshgrid(th, ph, indexing="ij")
    rays = np.stack([np.sin(TH) * np.cos(PH), np.sin(TH) * np.sin(PH), np.cos(TH)], -1).reshape(-1, 3)
    uv = projection.project(m, rays)
    ok = np.isfinite(uv).all(1) & (uv[:, 0] >= 0) & (uv[:, 0] <= cam.width) & (uv[:, 1] >= 0) & (uv[:, 1] <= cam.height)
    return rays[ok], uv[ok], TH.reshape(-1)[ok]


def _pixel_share_beyond_90(cam: CameraModel, step: float = 8.0) -> float:
    """Share of the image's pixels (on a grid) whose ray is 90 deg or more from the optical axis."""
    uu, vv = np.meshgrid(np.arange(step / 2, cam.width, step), np.arange(step / 2, cam.height, step))
    rays = projection.unproject(cam.projection_model, np.stack([uu.ravel(), vv.ravel()], 1))
    return float((rays[:, 2] <= 0.0).mean())


def _fields(ci: dict) -> dict:
    return dict(width=int(ci["width"]), height=int(ci["height"]), distortion_model=str(ci["distortion_model"]),
                d=[float(v) for v in ci["D"]], k=[float(v) for v in ci["K"]], r=[float(v) for v in ci["R"]],
                p=[float(v) for v in ci["P"]])


def build(cam: CameraModel, max_error_px: float) -> CameraInfoResult:
    if cam.recorded_camera_info:
        ci, source = cam.recorded_camera_info, "recording (meta.json intrinsics.camera_info)"
    else:                                       # older recordings: the runtime's own conversion, applied at export
        ci, source = projection.camera_info(cam.projection_model), "mybots_runtime.sensors.projection.camera_info at export"
    f = _fields(ci)
    if (f["width"], f["height"]) != (cam.width, cam.height):
        raise ValueError(f"camera_info size {f['width']}x{f['height']} differs from the image {cam.width}x{cam.height}")
    rays, uv_exact, th = _image_rays(cam)
    e = np.linalg.norm(project_camera_info(f, rays) - uv_exact, axis=1)
    if not len(e) or not np.isfinite(e).all():
        err = dict(max_px=None, rms_px=None, samples=int(len(e)), method="rays on a polar grid over the image")
        return CameraInfoResult(None, False, err, source, "the CameraInfo model cannot project every ray of the image")
    half_deg = float(np.degrees(th.max()))
    # rounded to 1e-9 px: below that the digits are arithmetic noise that differs between numpy builds
    err = dict(max_px=round(float(e.max()), 9), rms_px=round(float(np.sqrt((e ** 2).mean())), 9), samples=int(len(e)),
               half_angle_deg=round(half_deg, 3),
               method="exact recorded model vs CameraInfo K, D on rays (1500 polar x 720 azimuth steps) that land in the image")
    exact = err["max_px"] <= EXACT_PX
    note = b90 = None
    if f["distortion_model"] == "equidistant" and half_deg >= 90.0:
        share = _pixel_share_beyond_90(cam)
        b90 = dict(image_half_angle_deg=round(half_deg, 3), pixel_share=round(share, 4),
                   consequence="OpenCV's fisheye functions, and ROS nodes built on them (image_proc, image_geometry), "
                               "project only rays below 90 deg from the optical axis: they fail on this share of the image")
        note = (f"the image reaches {half_deg:.1f} deg from the optical axis; OpenCV's fisheye functions (and ROS nodes "
                f"built on them) only project rays below 90 deg, and about {share:.0%} of the image's pixels look at or "
                f"beyond it. The stated error applies to the model r(theta) itself.")
    if err["max_px"] > max_error_px:
        return CameraInfoResult(None, False, err, source,
                                f"approximation error {err['max_px']:.4f} px exceeds the limit {max_error_px} px", note, b90)
    return CameraInfoResult(f, exact, err, source, None, note, b90)
