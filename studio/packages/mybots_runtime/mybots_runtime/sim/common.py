"""Helpers shared by the Drive session (sim/session.py) and internal tools: the vehicle prim path and the wheel link
names of the run stage, the USDA asset-path literal, pose maths (yaw/pitch/roll <-> quaternion w, x, y, z; a vector
rotated by a quaternion) and a git state probe. Moved here unchanged (same code, same values) on 2026-12-26 from an
internal test runner that is no longer part of the runtime."""
from __future__ import annotations

import math
import subprocess
from pathlib import Path

VEH = "/World/Vehicle"
WHEEL_LINKS = {"fl": "front_left_wheel_link", "fr": "front_right_wheel_link", "rl": "rear_left_wheel_link", "rr": "rear_right_wheel_link"}


def usd_asset(path) -> str:
    """USDA asset path literal; release checkouts are named <name>@<tag>, so '@' needs the @@@ form."""
    p = str(path)
    return f"@@@{p}@@@" if "@" in p else f"@{p}@"


def quat_from_ypr(yaw, pitch, roll):
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def ypr_from_quat(q):
    w, x, y, z = q
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    return yaw, pitch, roll


def rotate(q, v):
    w, x, y, z = q
    m = [[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]]
    return [sum(m[i][j] * v[j] for j in range(3)) for i in range(3)]


def git_info(path: Path) -> dict:
    g = lambda *a: subprocess.run(["git", "-C", str(path), *a], capture_output=True, text=True).stdout.strip()
    top = g("rev-parse", "--show-toplevel")
    return {"repo": top or None, "commit": g("rev-parse", "HEAD") or None, "branch": g("branch", "--show-current") or None,
            "dirty": bool(g("status", "--porcelain"))}
