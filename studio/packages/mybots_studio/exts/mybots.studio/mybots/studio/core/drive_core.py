"""Drive (pure): route map rendering, expected disk use, and reading a running / finished run directory.

Run with rig = the runtime CLI (mybots_runtime.cli_run -> sim.run_route -> Session, the M4-tested path) in a separate
process; the Studio only reads what that run writes: events.jsonl (pose, speed), sensors/<id>/index.jsonl + frames,
summary.json / manifest.json at the end, live/ chase images in Preview drive.
"""
from __future__ import annotations

import json
import math
import os
import re
import time
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np

# measured on the campus (M4 recordings, 2026-11-22): PNG 960x540 RGB ~0.70 MB per frame. Lidar: a recording stores
# each scan as float32 (N, 6) = 24 B per point (meta.json points.columns: x, y, z, intensity, t_offset_ns, channel;
# checked on run 20261225T043150: 1,981,832 B = 82,571 points x 24 B + the 128 B header). Review fix C1b (2026-12-25):
# it was 16 B, the 4 columns of recordings before 2026-11-24 (docs/RECORDING_FORMAT.md; 6 columns since format 2,
# 2026-11-26). Display only (expected_disk feeds only the Drive line).
PNG_BYTES_PER_PIXEL = 0.70e6 / (960 * 540)
LIDAR_BYTES_PER_POINT = 24
LIDAR_POINTS_FALLBACK = 40000
# Q18 (owner's answer, message 3: a run that is still making progress is never ended because it takes long; a frozen
# run must still be ended, with a clear message, also when the app was closed): a drive the app starts has no
# wall-clock limit. Its progress is the simulation loop's heartbeat (mybots_runtime.watchdog, every tick; a budget per
# phase), and the run's own supervisor (mybots_runtime.supervise, inside mybots-run: a process of its own that keeps
# running when the app is closed) ends a run whose heartbeat stops (watchdog.json, exit 75: Recordings "Ended: hung").
# mybots-run's default of 1800 s (30 minutes from the start, then killed: exit 124, no message) stays for the gates
# and the command line.
# Review B-1 (2026-12-27): the runtime's stage-load loop beats the watchdog after every update, also when loading does
# not move on, so a start-up that never finishes was never ended. Where a slow run cannot be told from a frozen one,
# Q18 sets 3 x the app's own estimate, at least 30 minutes for a drive; the app has no estimate of a drive's start-up,
# so a start-up that has not reached the simulation's first step after DRIVE_STARTUP_LIMIT_S is ended by the
# supervisor (watchdog.json "the start-up did not finish within 30 minutes", exit 75), and Stop's SIGTERM during the
# start-up ends the Isaac process too (mybots_runtime.supervise, startup_limit_s). After the start-up: no limit.
DRIVE_STARTUP_LIMIT_S = 1800
DRIVE_TIMEOUT_ARGS = ("--timeout", "0", "--startup-limit", str(DRIVE_STARTUP_LIMIT_S))


# ---------------------------------------------------------------------------------------------------- map
def render_map(routes: dict, selected: str, size=(880, 620), car_xy=None, car_yaw=None, trail=None):
    """Top-down campus map (lane bounds) with the routes; the selected one highlighted, start green; optional car."""
    from PIL import Image, ImageDraw
    W, H = size
    img = Image.new("RGB", size, (24, 26, 29))
    d = ImageDraw.Draw(img)
    pts = np.concatenate([np.array(r["points"]) for r in routes["routes"].values()])
    lo, hi = pts.min(0) - 20, pts.max(0) + 20
    k = min(W / (hi[0] - lo[0]), H / (hi[1] - lo[1]))
    ox, oy = (W - (hi[0] - lo[0]) * k) / 2, (H - (hi[1] - lo[1]) * k) / 2

    def P(p):
        return ox + (p[0] - lo[0]) * k, H - oy - (p[1] - lo[1]) * k
    for b in routes.get("lane_bounds", []):
        if len(b) > 1:
            d.line([P(q) for q in b], fill=(62, 66, 74), width=1)
    for n, r in routes["routes"].items():
        if n != selected:
            d.line([P(q) for q in r["points"]], fill=(90, 110, 140), width=2)
    if selected in routes["routes"]:
        r = routes["routes"][selected]["points"]
        d.line([P(q) for q in r], fill=(120, 170, 255), width=5)
        a = P(r[0]); d.ellipse([a[0] - 7, a[1] - 7, a[0] + 7, a[1] + 7], fill=(80, 200, 120))
        e = P(r[-1]); d.rectangle([e[0] - 6, e[1] - 6, e[0] + 6, e[1] + 6], outline=(235, 87, 87), width=3)
    if trail and len(trail) > 1:
        d.line([P(q) for q in trail], fill=(242, 190, 60), width=3)
    if car_xy is not None:
        c = P(car_xy); yaw = car_yaw or 0.0
        tri = [(c[0] + 12 * math.cos(-yaw), c[1] + 12 * math.sin(-yaw)),
               (c[0] + 7 * math.cos(-yaw + 2.5), c[1] + 7 * math.sin(-yaw + 2.5)),
               (c[0] + 7 * math.cos(-yaw - 2.5), c[1] + 7 * math.sin(-yaw - 2.5))]
        d.polygon(tri, fill=(255, 255, 255), outline=(0, 0, 0))
    return np.asarray(img)


def route_progress(points, xy) -> float:
    """Distance along the route (m) of the nearest centreline point to xy."""
    P = np.asarray(points, float)
    seg = np.r_[0.0, np.cumsum(np.hypot(*np.diff(P, axis=0).T))]
    i = int(np.argmin(np.hypot(P[:, 0] - xy[0], P[:, 1] - xy[1])))
    return float(seg[i])


# ---------------------------------------------------------------------------------------------------- disk
def camera_frame_size(sensor, profile, isaac_version: str):
    """(width, height) of the picture the runtime renders and records for a camera: lens.camera_as_simulated, the
    numbers of the Sensor settings specs line and of the Rig table. Fix round 2026-12-25 (user, section 2): the
    estimates took the rig's resolution or the profile's default (1280x720) also for the five lens cameras, which are
    rendered at their lens' own size without a rig resolution (Rig B drive 20261225T043150: Hawk 1920x1200, Visionary-T
    Mini 512x424 recorded; Owl 1920x1200, safeVisionary2 512x424, Sensing 120 deg 1920x1080). Without a profile: the
    rig's resolution, else None (the caller's fallback, as before)."""
    if profile is None:
        res = sensor.params.get("resolution")
        return (int(res[0]), int(res[1])) if res else None
    from .fov import as_simulated                          # lens.camera_as_simulated, remembered per camera
    sim = as_simulated(sensor, profile, isaac_version or "6.1.0")
    return int(sim["width"]), int(sim["height"])


def expected_disk(rig, profiles, route_length_m: float, cruise_mps: float = 4.0) -> dict:
    """Expected recording size (bytes) per sensor for a route: measured bytes per frame x rate x duration.

    Display fix B.c (2026-12-25): a rotating lidar (profile scan_type ROTARY) whose profile gives only its rings
    ("channels" <= 256) and no column count in its name ("<n>res", e.g. OS1_..._1024res) has no known points per scan in
    the profile data (e.g. HESAI XT32_SD10: 32 rings; recorded about 30 000 to 46 000 points per scan). It was counted
    as 32 points per scan (about 0.06 MB, shown "0 MB"). Its size is None ("size not known") and it is listed in
    ``unknown``; ``total`` is then the sum of the known sizes only (Q20: "up to about" those, the others not counted,
    said so by expected_unknown_head).
    Review fix C1 (2026-12-25): only a ROTARY ring count is "not known"; a SOLID_STATE profile's "channels" is its
    points per scan, also when it is 256 or fewer (the SICK LMS5xx 1-degree profiles: 190), and it is estimated as any
    other. C1b: 24 bytes per point (LIDAR_BYTES_PER_POINT). Used for the Drive screen's line only (no check reads it)."""
    duration = route_length_m / cruise_mps * 1.15 + 3.0
    per = {}
    for s in rig.sensors:
        if not s.enabled or s.type not in ("camera", "lidar"):
            continue
        p = profiles.get(s.profile.get("source", ""), s.type, s.profile.get("name", ""))
        rate = float(s.params.get("rate_hz", (p.rate_hz if p else None) or 10))
        if s.type == "camera":                             # the rendered size (fix round 2026-12-25, section 2)
            res = camera_frame_size(s, p, getattr(profiles, "isaac_version", "")) or [960, 540]
            frame = PNG_BYTES_PER_PIXEL * res[0] * res[1]
        else:
            pts = int((p.raw.get("channels") if p else None) or LIDAR_POINTS_FALLBACK)
            columns = re.search(r"(\d+)res$", s.profile.get("name", ""))
            rotary = p is not None and p.raw.get("scan_type") == "ROTARY"
            if pts <= 256 and columns:                     # rotating lidar: "channels" are rings, one point per ring and column (OS1 drive: 2.4 MB per scan)
                frame = LIDAR_BYTES_PER_POINT * pts * int(columns.group(1)) * 0.8
            elif pts <= 256 and rotary:                    # B.c / C1: ROTARY rings without a column count: points per scan not known
                frame = None
            else:                                          # "channels" = points per scan (SOLID_STATE)
                frame = LIDAR_BYTES_PER_POINT * min(pts, 400000) * 0.8
        per[s.id] = None if frame is None else frame * rate * duration
    known = [v for v in per.values() if v is not None]
    return dict(duration_s=round(duration, 1), per_sensor=per, total=sum(known),
                unknown=[k for k, v in per.items() if v is None])


def size_text(n) -> str:
    """One sensor's expected size on the Drive line (B.c): "size not known" for None, "under 1 MB" for a size that
    human_bytes would print as "0 MB" (a sensor that records data is never shown as 0 MB), else human_bytes."""
    if n is None:
        return "size not known"
    return "under 1 MB" if 0 < n < 0.5e6 else human_bytes(n)


def expected_head(est: dict) -> str:
    """The head of the Drive line. Q20 (owner's answer, message 3): the estimate is an upper bound (measured bytes per
    frame x rate x the route's time with 15 % added; e.g. the ZVISION MLXS: 303.7 MB expected, 126.3 MB recorded), so it
    is written "up to about" (was "expected ~"); the number is the one the disk check uses, unchanged."""
    if est.get("unknown"):
        return expected_unknown_head(est)
    return f"expected up to about {human_bytes(est['total'])} for ~{est['duration_s']:.0f} s: "


def expected_unknown_head(est: dict) -> str:
    """B.c: the head of the Drive line when a sensor's size is not known, saying which sensors its number leaves out.
    Q20: "up to about" the known sizes, the others not counted (was "expected at least ~": the known sizes are upper
    bounds, so their sum is no lower bound). Review fix C2 (2026-12-25): a known total under 0.5 MB (human_bytes would
    print "0 MB", e.g. a rig whose only recording sensor is such a lidar) is not worth a number: "expected size not
    known"."""
    ids = ', '.join(est['unknown'])
    if est["total"] < 0.5e6:
        return f"expected size not known for ~{est['duration_s']:.0f} s (size of {ids} not known): "
    return (f"expected up to about {human_bytes(est['total'])} for ~{est['duration_s']:.0f} s (size of {ids} not known, "
            f"not counted): ")


def human_bytes(n: float) -> str:
    return f"{n / 1e9:.2f} GB" if n >= 1e9 else f"{n / 1e6:.0f} MB"


# ---------------------------------------------------------------------------------------------------- run directory
def _last_line(path: Path) -> Optional[dict]:
    try:
        with open(path, "rb") as f:
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - 65536))
            lines = f.read().splitlines()
        for ln in reversed(lines):
            try:
                return json.loads(ln)
            except ValueError:
                continue
    except OSError:
        return None
    return None


def first_event(run_dir: Path) -> Optional[dict]:
    try:
        with open(Path(run_dir) / "events.jsonl") as f:
            return json.loads(f.readline())
    except (OSError, ValueError):
        return None


def read_run(run_dir, started_wall: float, now: Optional[float] = None, first_event_wall: Optional[float] = None) -> dict:
    """Snapshot of a run in progress (or finished): telemetry, RTF, per-sensor latest frame + age, summary."""
    run_dir = Path(run_dir)
    now = now or time.time()
    out = dict(events=None, rtf=None, sensors={}, summary=None, manifest=None, error=None, watchdog=None, live_image=None)
    ev = _last_line(run_dir / "events.jsonl")
    ev0 = first_event(run_dir)
    if ev is not None:
        out["events"] = ev
        if ev0 is not None:
            sim = (ev["t_ns"] - ev0["t_ns"]) / 1e9
            out["sim_s"] = round(sim, 2)
            if first_event_wall is not None and sim > 0:   # wall time since the first event was seen (+- one poll)
                out["rtf"] = round(sim / max(1e-3, now - first_event_wall), 3)
    sd = run_dir / "sensors"
    if sd.is_dir():
        for d in sorted(sd.iterdir()):
            files = sorted(e.name for e in os.scandir(d) if e.name[:6].isdigit())
            if not files:
                continue
            f = d / (files[-2] if len(files) > 1 else files[-1])   # the newest may still be being written
            try:
                age = now - (d / files[-1]).stat().st_mtime
            except OSError:
                age = None
            row = _last_line(d / "index.jsonl") or {}
            out["sensors"][d.name] = dict(file=str(f), frames=len(files), age_s=None if age is None else round(age, 2),
                                         n=row.get("n"), t_ns=row.get("t_ns"))
    for k, fn in (("summary", "summary.json"), ("manifest", "manifest.json"), ("watchdog", "watchdog.json")):
        p = run_dir / fn
        if p.is_file():
            try:
                out[k] = json.loads(p.read_text())
            except ValueError:
                pass
    if (run_dir / "error.txt").is_file():
        out["error"] = (run_dir / "error.txt").read_text(errors="replace")[-600:]
    live = sorted((run_dir / "live").glob("chase_*.png")) if (run_dir / "live").is_dir() else []
    if len(live) >= 3:
        out["live_image"] = str(live[-3])                   # the two newest may still be being written
    return out


def lidar_sector(profiles, profile_ref) -> Optional[tuple]:
    """(hfov_deg, centre_deg) of a lidar's horizontal field of view, from the profile table (user 2026-12-23: "Read the
    angle from the profile"): ``hfov_deg`` and the centre by the runtime's own rule
    (``mybots_runtime.sensors.lidar_azimuth.drawn_center_deg``, as the 3D view's zone, core/zones.lidar_values).
    `profile_ref`: a profile row object, or a recording's ``meta.json`` "profile" ({source, name}). None when unknown
    (the picture is then drawn as before). A solid-state lidar whose beams go all the way round (SICK LRS4000,
    multiScan: table 359.52-359.98, first to last beam) is a full circle, 360, with no gap edges (item 7b,
    ``sensor_panel.lidar_hfov_shown``)."""
    from mybots_runtime.sensors import lidar_azimuth
    from .sensor_panel import lidar_hfov_shown
    p = profile_ref
    if isinstance(p, dict):
        try:
            p = profiles.get(p.get("source", "isaac_rtx"), "lidar", p.get("name"))
        except Exception:                                   # noqa: BLE001   (a profile not in this table)
            return None
    try:
        hf = float(lidar_hfov_shown(p))
    except (TypeError, ValueError):
        return None
    if not math.isfinite(hf) or hf <= 0:
        return None
    return hf, float(lidar_azimuth.drawn_center_deg(getattr(p, "raw", None) or {}))


def topdown_origin(W: int, H: int, sector) -> tuple:
    """Pixel of the sensor in a top-down picture: the middle with a known field of view (all directions shown, user
    2026-12-23 "with the car in the middle"), else the bottom row (as before: points behind the sensor fall out)."""
    return (W / 2, H / 2) if sector is not None else (W / 2, H - 1)


def draw_sector_edges(img, origin, k: float, sector, value=(110, 110, 110)):
    """The two edge rays of a field of view narrower than a full turn (its gap stays visible; microScan3 275 deg,
    LMS5xx 190 deg); nothing for an all-round lidar. Sensor frame: +X up, +Y left; angles positive to the left."""
    from mybots_runtime.sensors import lidar_azimuth
    if sector is None or sector[0] >= lidar_azimuth.ALL_ROUND_DEG:
        return img
    H, W = img.shape[:2]
    hf, c = sector
    n = int(2 * max(W, H))
    for a in (math.radians(c - hf / 2.0), math.radians(c + hf / 2.0)):
        t = np.linspace(0, max(W, H), n)
        u = (origin[0] - t * math.sin(a)).astype(int)
        v = (origin[1] - t * math.cos(a)).astype(int)
        ok = (u >= 0) & (u < W) & (v >= 0) & (v < H)
        img[v[ok], u[ok]] = value
    return img


# The legend of lidar_topdown's colours (user 2026-12-24, picture 25): the colour is the height in the lidar's own
# frame, z = clip((height + 1 m) / 3 m, 0, 1): cyan (60/220/220) at 1 m or more below the lidar, salmon red
# (255/140/120) at 2 m or more above it, a blend in between. Screen fix 10 (2026-12-25): the legend said "blue" and
# "orange"; it now names the colours lidar_topdown draws (the drawing is unchanged).
LIDAR_HEIGHT_LEGEND = ("Point colour = height relative to the lidar: cyan = 1 m or more below it, salmon red = 2 m or "
                       "more above it, mixed colours in between.")


def lidar_topdown(points, size=(440, 300), half_m=30.0, sector=None):
    """Top-down picture of one lidar scan (sensor frame, +X up). `sector` (``lidar_sector``): the sensor in the
    middle, every direction drawn (a full circle for an all-round lidar, a fan with its real gap otherwise; the
    recording holds the points all around, the old picture dropped those behind the sensor); None: as before."""
    W, H = size
    img = np.full((H, W, 3), 18, np.uint8)
    P = np.asarray(points, float)
    cx, cy = topdown_origin(W, H, sector)
    k = (H / 2 if sector is not None else H) / half_m
    draw_sector_edges(img, (cx, cy), k, sector, (70, 70, 70))
    if len(P):
        u = (cx - P[:, 1] * k).astype(int); v = (cy - P[:, 0] * k).astype(int)
        ok = (u >= 0) & (u < W) & (v >= 0) & (v < H)
        z = np.clip((P[ok, 2] + 1.0) / 3.0, 0, 1)
        img[v[ok], u[ok]] = np.stack([60 + 195 * z, 220 - 80 * z, 120 + 100 * (1 - z)], 1).astype(np.uint8)
    if sector is not None:
        img[int(cy) - 3:int(cy) + 3, int(cx) - 3:int(cx) + 3] = 255
    else:
        img[H - 8:H - 2, W // 2 - 3:W // 2 + 3] = 255
    return img


def runtime_label(run, cal_run) -> str:
    """The status strip's runtime state ("Runtime: <this>") from the real run state (B4, user 2026-12-23: it said "Runtime: idle" during a
    drive and a calibration). The states are drive_view's and calibration_core.CalibrationMonitor's."""
    c = cal_run or {}
    if c.get("state") in ("releasing", "starting", "running", "stopping"):
        return f"calibration {c['state']}"
    r = run or {}
    if r.get("state") in ("releasing", "starting", "running"):
        what = "preview drive" if r.get("mode") == "preview" else "drive with rig"
        return f"{what} {r['state']}" + (f" ({r['route']})" if r.get("route") else "")
    return "idle"

