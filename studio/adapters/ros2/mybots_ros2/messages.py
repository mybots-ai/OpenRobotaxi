"""Message builders: typed reader objects -> ROS 2 message dicts (CDR-encoded by the bag writer)."""
from __future__ import annotations

from typing import Iterable, Optional, Sequence

import numpy as np

from mybots_runtime import frames

NS = 1_000_000_000
F32, F64, U32, U16, I32 = 7, 8, 6, 4, 5                     # sensor_msgs/PointField datatypes


def stamp(t_ns: int) -> dict:
    t_ns = int(t_ns)
    if t_ns < 0:
        raise ValueError("negative scene time")
    return dict(sec=t_ns // NS, nanosec=t_ns % NS)


def header(t_ns: int, frame_id: str) -> dict:
    return dict(stamp=stamp(t_ns), frame_id=frame_id)


def clock(t_ns: int) -> dict:
    return dict(clock=stamp(t_ns))


def string(text: str) -> dict:
    return dict(data=text)


def _quat(q_wxyz) -> dict:
    return dict(w=float(q_wxyz[0]), x=float(q_wxyz[1]), y=float(q_wxyz[2]), z=float(q_wxyz[3]))


def _vec(v) -> dict:
    return dict(x=float(v[0]), y=float(v[1]), z=float(v[2]))


def transform(t_ns: int, parent: str, child: str, xyz, q_wxyz) -> dict:
    return dict(header=header(t_ns, parent), child_frame_id=child, transform=dict(translation=_vec(xyz), rotation=_quat(q_wxyz)))


def tf_message(transforms: Iterable[dict]) -> dict:
    return dict(transforms=list(transforms))


def odometry(t_ns: int, parent: str, child: str, xyz, q_wxyz, v_long: Optional[float], yaw_rate: Optional[float]) -> dict:
    """GROUND TRUTH. Pose of `child` (base_link) in `parent` (map): the recorded pose (covariance 0 = exact). Twist (child frame): only the longitudinal speed and
    the yaw rate are recorded; the other components are 0. With no recorded twist at this time, twist covariance[0] is
    -1 (unknown) and the twist is 0."""
    known = v_long is not None and yaw_rate is not None
    cov = [0.0] * 36
    if not known:
        cov[0] = -1.0
    return dict(header=header(t_ns, parent), child_frame_id=child,
                pose=dict(pose=dict(position=_vec(xyz), orientation=_quat(q_wxyz)), covariance=[0.0] * 36),
                twist=dict(twist=dict(linear=_vec((v_long if known else 0.0, 0.0, 0.0)),
                                      angular=_vec((0.0, 0.0, yaw_rate if known else 0.0))), covariance=cov))


def image(t_ns: int, frame_id: str, rgb: np.ndarray) -> dict:
    h, w, c = rgb.shape
    if c != 3 or rgb.dtype != np.uint8:
        raise ValueError("expected an (H, W, 3) uint8 RGB image")
    return dict(header=header(t_ns, frame_id), height=h, width=w, encoding="rgb8", is_bigendian=0, step=w * 3,
                data=np.ascontiguousarray(rgb).tobytes())


def compressed_image(t_ns: int, frame_id: str, file_format: str, data: bytes) -> dict:
    return dict(header=header(t_ns, frame_id), format=file_format, data=data)


def camera_info(t_ns: int, frame_id: str, f: dict) -> dict:
    return dict(header=header(t_ns, frame_id), height=f["height"], width=f["width"], distortion_model=f["distortion_model"],
                d=f["d"], k=f["k"], r=f["r"], p=f["p"], binning_x=0, binning_y=0,
                roi=dict(x_offset=0, y_offset=0, height=0, width=0, do_rectify=False))


def _cloud(t_ns: int, frame_id: str, arr: np.ndarray, finite: bool) -> dict:
    fields, dt = [], arr.dtype
    for name in dt.names:
        base = dt.fields[name][0]
        fields.append(dict(name=name, offset=int(dt.fields[name][1]), count=1,
                           datatype={("f", 4): F32, ("f", 8): F64, ("u", 4): U32, ("u", 2): U16, ("i", 4): I32}[(base.kind, base.itemsize)]))
    return dict(header=header(t_ns, frame_id), height=1, width=int(arr.shape[0]), fields=fields, is_bigendian=False,
                point_step=dt.itemsize, row_step=dt.itemsize * int(arr.shape[0]), data=arr.tobytes(), is_dense=bool(finite))


def _time_field(t_offset_ns: np.ndarray) -> np.ndarray:
    """The recorded float32 offsets as uint32 nanoseconds. Refuses values that would not convert exactly."""
    t = np.asarray(t_offset_ns)
    if len(t) and (not np.isfinite(t).all() or (t < 0).any() or (t >= 2 ** 32).any() or (t != np.floor(t)).any()):
        raise ValueError("per-point time offsets are not non-negative integer nanoseconds below 2^32: not exported as uint32")
    return t.astype("<u4")


def point_cloud(scan_start_ns: int, frame_id: str, xyz: np.ndarray, intensity, t_offset_ns, ring=None, channel=None) -> dict:
    """Sensor-frame cloud. Fields: x, y, z float32 [m]; intensity float32 (when recorded); t uint32 [ns after
    header.stamp = scan start] (when recorded); ring uint16 (only when the reader provides one: no recording format
    does yet); channel int32 (recording format 2: RTX's channel id per point, as recorded; -1 = none)."""
    dt = [("x", "<f4"), ("y", "<f4"), ("z", "<f4")]
    if intensity is not None:
        dt.append(("intensity", "<f4"))
    if t_offset_ns is not None:
        dt.append(("t", "<u4"))
    if ring is not None:
        r = np.asarray(ring)
        if len(r) and (r.min() < 0 or r.max() > 65535 or (r != np.floor(r)).any()):
            raise ValueError("ring values are not integers in 0..65535: not exported as uint16")
        dt.append(("ring", "<u2"))
    if channel is not None:
        c = np.asarray(channel)
        if len(c) and ((c != np.floor(c)).any() or c.min() < -2**31 or c.max() > 2**31 - 1):
            raise ValueError("channel values are not int32 integers: not exported")
        dt.append(("channel", "<i4"))
    a = np.empty(xyz.shape[0], dtype=dt)
    a["x"], a["y"], a["z"] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    if intensity is not None:
        a["intensity"] = intensity
    if t_offset_ns is not None:
        a["t"] = _time_field(t_offset_ns)
    if ring is not None:
        a["ring"] = r
    if channel is not None:
        a["channel"] = c
    return _cloud(scan_start_ns, frame_id, a, np.isfinite(xyz).all())


def point_cloud_map(scan_start_ns: int, map_frame: str, xyz_map: np.ndarray, intensity, t_offset_ns) -> dict:
    """De-skewed cloud in the map frame. x, y, z are float64 (the de-skew output, unchanged)."""
    dt = [("x", "<f8"), ("y", "<f8"), ("z", "<f8")]
    if intensity is not None:
        dt.append(("intensity", "<f4"))
    dt.append(("t", "<u4"))
    a = np.empty(xyz_map.shape[0], dtype=dt)
    a["x"], a["y"], a["z"] = xyz_map[:, 0], xyz_map[:, 1], xyz_map[:, 2]
    if intensity is not None:
        a["intensity"] = intensity
    a["t"] = _time_field(t_offset_ns)
    return _cloud(scan_start_ns, map_frame, a, np.isfinite(xyz_map).all())


def camera_body_from_optical(q_base_optical: Sequence[float]):
    """Orientation of the camera BODY frame (+X forward, +Z up) in base_link, from the recorded optical-frame orientation."""
    return frames.normalize(frames.multiply(q_base_optical, frames.conjugate(frames.Q_MOUNT_TO_ROS_OPTICAL)))
