"""Pure sensor models: camera intrinsics, lidar point conversion, extrinsics from the vehicle mount data.

Conventions (docs/RECORDING_FORMAT.md, frames.py):
  - vehicle mount frame: +X boresight, +Z up (vehicle release FRAME_CONVENTIONS);
  - camera images and camera extrinsics: ROS optical frame (+Z forward, +X right, +Y down); the USD/RTX camera is
    rendered with Q_MOUNT_TO_USD_CAMERA so its image IS the optical-frame image (row 0 = top, +Y down);
  - lidar points: sensor frame = mount frame (+X forward, +Y left, +Z up).
"""
from __future__ import annotations

import math
from typing import Sequence

import numpy as np

from mybots_runtime import frames


# Provenance: OR (mybots-vehicle-runtime) @ e9efba96dacd3c4855065a6f8cf630f05957a7b7 : runtime/sensors/camera.py
#   focal_from_fov, camera_info_k  (reuse as-is)
def focal_from_fov(horizontal_aperture_m: float, fov_h_deg: float) -> float:
    """Pinhole focal length (m) for a target horizontal FOV: f = h_aperture / (2 * tan(fov_h/2))."""
    return float(horizontal_aperture_m) / (2.0 * math.tan(math.radians(fov_h_deg) / 2.0))


def camera_info_k(focal_length_m: float, horizontal_aperture_m: float, vertical_aperture_m: float,
                  width_px: int, height_px: int) -> list:
    """Row-major 3x3 intrinsic matrix K: fx = f/h_ap*w, fy = f/v_ap*h, cx = w/2, cy = h/2."""
    fx = float(focal_length_m) / float(horizontal_aperture_m) * int(width_px)
    fy = float(focal_length_m) / float(vertical_aperture_m) * int(height_px)
    return [fx, 0.0, width_px / 2.0, 0.0, fy, height_px / 2.0, 0.0, 0.0, 1.0]
# --- end of harvested block


H_APERTURE_M = 0.020955          # USD default horizontal aperture (20.955 mm); square pixels -> v = h * height / width


def pinhole_camera(hfov_deg: float, width: int, height: int) -> dict:
    """USD camera parameters + K for a square-pixel pinhole with the given horizontal FOV."""
    v_ap = H_APERTURE_M * height / width
    f = focal_from_fov(H_APERTURE_M, hfov_deg)
    return dict(focal_length_m=f, horizontal_aperture_m=H_APERTURE_M, vertical_aperture_m=v_ap,
                width=int(width), height=int(height), K=camera_info_k(f, H_APERTURE_M, v_ap, width, height))


def lidar_spherical_to_xyz(azimuth_deg, elevation_deg, range_m) -> np.ndarray:
    """RTX generic-model-output SPHERICAL elements (degrees, degrees, metres) -> (N, 3) xyz in the sensor frame."""
    az, el, r = (np.radians(np.asarray(azimuth_deg, np.float64)), np.radians(np.asarray(elevation_deg, np.float64)),
                 np.asarray(range_m, np.float64))
    ce = np.cos(el)
    return np.stack([r * ce * np.cos(az), r * ce * np.sin(az), r * np.sin(el)], 1).astype(np.float32)


def sensor_extrinsic(mount_t: Sequence[float], mount_q: Sequence[float], sensor_type: str) -> dict:
    """base_link -> sensor data frame: the vehicle release's design mount pose (never hard-coded, never shifted).
    camera: ROS optical frame; lidar: mount frame (+X forward, +Z up)."""
    q = frames.normalize(mount_q)
    t = [float(a) for a in mount_t]
    if sensor_type == "camera":
        q = frames.multiply(q, frames.Q_MOUNT_TO_ROS_OPTICAL)
    return dict(parent="base_link", translation_m=t, quaternion_wxyz=[float(v) for v in frames.normalize(q)],
                frame="ros_optical (+Z forward, +X right, +Y down)" if sensor_type == "camera" else "sensor (+X forward, +Y left, +Z up)")


def project_points(K, T_map_cam_t, T_map_cam_q, pts_map) -> np.ndarray:
    """Project map-frame points through a camera with optical-frame pose (t, q wxyz in map) and K -> (N, 2) pixels,
    NaN where the point is behind the camera."""
    R = np.array(frames.matrix(T_map_cam_q))                 # optical -> map
    pc = (np.asarray(pts_map, float) - np.asarray(T_map_cam_t, float)) @ R    # map -> optical (R^T x)
    fx, cx, fy, cy = K[0], K[2], K[4], K[5]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = fx * pc[:, 0] / pc[:, 2] + cx
        v = fy * pc[:, 1] / pc[:, 2] + cy
    bad = pc[:, 2] <= 0.05
    u[bad] = np.nan; v[bad] = np.nan
    return np.stack([u, v], 1)
