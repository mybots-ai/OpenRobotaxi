# Provenance: OS (mybots-workspace) @ 3acbaf201bfbffef727241e19baf6c5fd17e19da :
#   studio-kit/exts/mybots.studio/mybots/studio/sensor_pose.py  (reuse with rewrite: quat_from_euler_deg math kept;
#   frame conventions added after the audit's backwards/upside-down camera finding)
"""Rotation math and the frame conventions used everywhere in MyBots Studio.

Conventions (checked against the vehicle release, see tests/unit/test_frames_vehicle.py):

* **Mount frame** (every ``*_slot`` prim of the vehicle): +X = boresight (out of the body), +Y = left, +Z = up.
  REP-103 body convention. The vehicle's ``frames.json`` slot frames satisfy this for every mount.
* **USD camera** (``UsdGeom.Camera``, what RTX renders from): looks along local **-Z**, image up = local **+Y**.
  Camera prims that come with a vehicle asset (``<link>/Camera``) are USD cameras too: same convention.
* **ROS optical frame** (the vehicle's ``*_optical_frame`` Xforms, REP-103): +Z forward, +X right, +Y down.
  For ROS ``CameraInfo``/TF only.

**Never** create or parent a USD/RTX camera with the mount quaternion or the optical-frame transform as-is. The old
Studio used the mount (X-forward) quaternion as a USD camera orientation (USD cameras look along -Z) and then applied
an "optical correction" validated only by mean image brightness. Its camera frames came out backwards and upside
down. Always compose with :data:`Q_MOUNT_TO_USD_CAMERA`.

Quaternions are (w, x, y, z). ``multiply(a, b)`` applies b first, then a (Hamilton product).
"""
from __future__ import annotations

import math
from typing import Sequence, Tuple

Quat = Tuple[float, float, float, float]
Vec3 = Tuple[float, float, float]


def multiply(a: Sequence[float], b: Sequence[float]) -> Quat:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw)


def conjugate(q: Sequence[float]) -> Quat:
    w, x, y, z = q
    return (w, -x, -y, -z)


def normalize(q: Sequence[float]) -> Quat:
    n = math.sqrt(sum(v * v for v in q))
    return tuple(v / n for v in q)  # type: ignore[return-value]


def rotate(q: Sequence[float], v: Sequence[float]) -> Vec3:
    w, x, y, z = multiply(multiply(q, (0.0, *v)), conjugate(q))
    return (x, y, z)


def matrix(q: Sequence[float]):
    """3x3 rotation matrix (rows) of a unit quaternion; columns are the rotated basis axes."""
    w, x, y, z = q
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)))


def from_matrix(m) -> Quat:
    """Unit quaternion from a 3x3 rotation matrix (rows)."""
    t = m[0][0] + m[1][1] + m[2][2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = (0.25 * s, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s)
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        q = ((m[2][1] - m[1][2]) / s, 0.25 * s, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s)
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        q = ((m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, 0.25 * s, (m[1][2] + m[2][1]) / s)
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        q = ((m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, 0.25 * s)
    q = normalize(q)
    return q if q[0] >= 0 else tuple(-v for v in q)  # type: ignore[return-value]


def from_axes(x_axis: Sequence[float], y_axis: Sequence[float], z_axis: Sequence[float]) -> Quat:
    """Quaternion of the frame whose X/Y/Z axes (in the parent frame) are given."""
    return from_matrix(((x_axis[0], y_axis[0], z_axis[0]),
                        (x_axis[1], y_axis[1], z_axis[1]),
                        (x_axis[2], y_axis[2], z_axis[2])))


def quat_from_rpy_deg(rpy_deg: Sequence[float]) -> Quat:
    """ROS body-axes roll/pitch/yaw (X, Y, Z; degrees) -> quaternion; q = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    roll, pitch, yaw = (math.radians(a) for a in rpy_deg)
    qx = (math.cos(roll / 2), math.sin(roll / 2), 0.0, 0.0)
    qy = (math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0)
    qz = (math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2))
    return multiply(qz, multiply(qy, qx))


# A USD camera in the mount frame: camera -Z = mount +X (forward), camera +Y = mount +Z (up), camera +X = mount -Y.
Q_MOUNT_TO_USD_CAMERA: Quat = from_axes((0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (-1.0, 0.0, 0.0))
# A ROS optical frame in the mount frame: optical +Z = mount +X, optical +X = mount -Y, optical +Y = mount -Z.
Q_MOUNT_TO_ROS_OPTICAL: Quat = from_axes((0.0, -1.0, 0.0), (0.0, 0.0, -1.0), (1.0, 0.0, 0.0))


def sensor_orientation(mount_q: Sequence[float], rpy_deg: Sequence[float]) -> Quat:
    """Orientation (in the mount's parent frame) of the sensor *body* frame (X fwd, Z up) after the user's RPY."""
    return multiply(mount_q, quat_from_rpy_deg(rpy_deg))


def usd_camera_orientation(mount_q: Sequence[float], rpy_deg: Sequence[float] = (0.0, 0.0, 0.0)) -> Quat:
    """Orientation to author on a USD/RTX camera prim so that it looks along the (rotated) mount boresight, upright."""
    return multiply(sensor_orientation(mount_q, rpy_deg), Q_MOUNT_TO_USD_CAMERA)


def usd_camera_view(q_cam: Sequence[float]) -> Tuple[Vec3, Vec3]:
    """(viewing direction, image-up direction) of a USD camera prim with orientation ``q_cam``."""
    return rotate(q_cam, (0.0, 0.0, -1.0)), rotate(q_cam, (0.0, 1.0, 0.0))


def profile_root_orientation(mount_q: Sequence[float], rpy_deg: Sequence[float],
                             view_dir_in_root: Sequence[float], up_in_root: Sequence[float]) -> Quat:
    """Orientation for the *root* of a vendor camera profile (e.g. Hawk) so its optical prim looks along the boresight.

    ``view_dir_in_root``/``up_in_root`` come from the profile table (measured in the profile USD). The profile's own
    camera may not look along its root's -Z (vendor twins often use other conventions), so we solve for the root
    rotation R with R * view = boresight and R * up = sensor up.
    """
    vf = _unit(view_dir_in_root); vu = _unit(_orthogonalise(up_in_root, vf))
    vl = _cross(vu, vf)
    # Root frame -> 'view basis' (fwd, left, up) is a rotation; the sensor body frame is (X fwd, Y left, Z up).
    q_view_in_root = from_axes(vf, vl, vu)
    return multiply(sensor_orientation(mount_q, rpy_deg), conjugate(q_view_in_root))


def _unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _orthogonalise(v, ref):
    d = sum(a * b for a, b in zip(v, ref))
    return tuple(a - d * b for a, b in zip(v, ref))


def pose_difference(a: dict, b: dict) -> Tuple[float, float]:
    """(metres, degrees) between two {'translation_m', 'quaternion_wxyz'} poses."""
    q = multiply(conjugate(normalize(a["quaternion_wxyz"])), normalize(b["quaternion_wxyz"]))
    return math.dist(a["translation_m"], b["translation_m"]), math.degrees(2 * math.atan2(math.sqrt(sum(v * v for v in q[1:])), abs(q[0])))


def compose(parent_t, parent_q, child_t, child_q):
    """Pose composition: child expressed in parent -> in parent's parent."""
    rt = rotate(parent_q, child_t)
    return (parent_t[0] + rt[0], parent_t[1] + rt[1], parent_t[2] + rt[2]), normalize(multiply(parent_q, child_q))


IDENTITY_LOCAL: Tuple[Vec3, Quat] = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))


def mount_local_pose(sensor=None) -> Tuple[Vec3, Quat]:
    """Pose of the sensor body frame in its mount prim's frame: always the mount itself. Sensors sit at the design position
    and angle of their mount; rigs have no offset and no sensor angle (owner decision 2026-12-15). What every simulated
    sensor is placed at; sensors.models.sensor_extrinsic records the same pose in base_link (docs/LIDAR_ORIGIN.md)."""
    return IDENTITY_LOCAL


def sensor_pose(vehicle_t, vehicle_q, mount_t, mount_q):
    """World pose of the sensor body frame: world -> vehicle placement -> mount (the design pose)."""
    return compose(vehicle_t, vehicle_q, tuple(mount_t), normalize(mount_q))
