"""Camera lens models of the Isaac profiles (data/sensor_profiles/camera_lenses-isaac-<ver>.json; pure).

Owner decision 2026-11-22: never silently substitute. A camera profile is either simulated as the profile (its optical
camera is exactly a pinhole: the runtime's pinhole camera with the profile's FOV reproduces it) or simulated as a
pinhole because its lens model (fisheye / distortion) is not supported yet - then the Studio picker, the rig
validation (warning `lens_model_not_applied`) and the run manifest (`camera_lens_models`) say so.
"""
from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path
from typing import Optional

DATA = Path(__file__).resolve().parents[3].parent / "data" / "sensor_profiles"

PROFILE, SUBSTITUTE, GENERIC = "profile", "pinhole_substitute", "generic"
# v0.2.0, user decision 2026-12-16: the 3 Sensing fisheyeEquidistant profiles are rendered with NVIDIA's
# OmniLensDistortionOpenCvFisheyeAPI, zero distortion (sensors/sensing_fisheye.py)
NVIDIA_FISHEYE_K0 = "nvidia_opencv_fisheye_k0"


@lru_cache(maxsize=4)
def table(isaac_version: str = "6.1.0") -> dict:
    p = DATA / f"camera_lenses-isaac-{isaac_version}.json"
    return json.loads(p.read_text())["profiles"] if p.exists() else {}


def lens_of(profile_source: str, profile_name: str, isaac_version: str = "6.1.0") -> dict:
    """{'simulated_as': 'profile' | 'pinhole_substitute' | 'nvidia_opencv_fisheye_k0' | 'generic', 'model', 'note'}."""
    if profile_source != "isaac_rtx":
        return dict(simulated_as=GENERIC, model="pinhole (generic)", note="generic pinhole camera (rig parameters)")
    e = table(isaac_version).get(profile_name)
    if e is None:
        return dict(simulated_as=SUBSTITUTE, model="unknown", note="lens model unknown: simulated as a pinhole with the profile's FOV")
    return dict(simulated_as=e["simulated_as"], model=e["model"], note=e["note"])


def label(profile_source: str, profile_name: str, isaac_version: str = "6.1.0") -> Optional[str]:
    """Picker / rig tag: 'simulated as profile' or 'simulated as pinhole (lens model not yet supported)'."""
    l = lens_of(profile_source, profile_name, isaac_version)
    if l["simulated_as"] == PROFILE:
        return "simulated as profile"
    if l["simulated_as"] == SUBSTITUTE:
        return "simulated as pinhole (lens model not yet supported)"
    if l["simulated_as"] == NVIDIA_FISHEYE_K0:
        return "simulated with NVIDIA OpenCV fisheye, zero distortion"
    return None


def camera_intrinsics_choice(sensor, profile):
    """(width, height, hfov_deg) the runtime renders a camera with. Generic (custom) cameras: the rig's parameters.
    Isaac profiles: the profile's horizontal FOV (its optical camera; exact for 'profile' lenses, the substitute
    pinhole otherwise) at the rig's resolution or the profile's default."""
    res = sensor.params.get("resolution")
    if sensor.profile.get("source") == "isaac_rtx" and profile is not None:
        res = res or (profile.overridable.get("resolution") or {}).get("default") or [1280, 720]
        return int(res[0]), int(res[1]), float(profile.hfov_deg or 90.0)
    res = res or [960, 540]
    return int(res[0]), int(res[1]), float(sensor.params.get("hfov_deg", 90))


# ---- rendering the profile's own lens (CAMERA_LENS_PLAN.md item 2; owner decision 2026-11-23)
def renders_profile_lens(profile_source: str, profile_name: str, isaac_version: str = "6.1.0") -> bool:
    """True if the runtime renders this camera with the profile's own lens model (its optical prim's projection /
    distortion attributes). That is the case for lens profiles that passed their family's AprilTag check (lens table:
    simulated_as 'profile' with a `lens_validation` record). Exact pinhole profiles keep the pinhole path (identical
    image). v0.2.0 (user decision 2026-12-16): also the 3 Sensing equidistant profiles, converted to NVIDIA's
    OmniLensDistortionOpenCvFisheyeAPI with zero coefficients (sensors/sensing_fisheye.py; sim/camera_build.py).
    Nothing else switches a profile's own lens on (audit item 23, 2026-12-26: the lens check's environment variable
    was removed; the lens check tool chooses its one profile inside its own process)."""
    if profile_source != "isaac_rtx":
        return False
    from mybots_runtime.sensors import sensing_fisheye
    if sensing_fisheye.applies(profile_source, profile_name):
        return True
    e = table(isaac_version).get(profile_name) or {}
    return bool(e.get("simulated_as") == PROFILE and e.get("lens_validation"))


def lens_render_size(rig_resolution, nominal_wh, max_width: int = 1920):
    """Render size of a profile-lens camera: the rig's resolution, else the profile's nominal size (lens attributes'
    nominal resolution) scaled to at most max_width, aspect kept (even pixel counts)."""
    if rig_resolution:
        return int(rig_resolution[0]), int(rig_resolution[1])
    W, H = float(nominal_wh[0]), float(nominal_wh[1])
    s = min(1.0, max_width / W)
    return int(round(W * s / 2) * 2), int(round(H * s / 2) * 2)


def display_model(sensor, isaac_version: str = "6.1.0"):
    """The lens model the runtime renders this camera with (projection.model_from_attributes on the lens table's
    authored coefficients), or None when it renders a pinhole. Used by the Studio FOV outline (what you see is what is
    simulated)."""
    from mybots_runtime.sensors.projection import model_from_attributes
    src, name = sensor.profile.get("source", ""), sensor.profile.get("name", "")
    if sensor.type != "camera" or not renders_profile_lens(src, name, isaac_version):
        return None
    from mybots_runtime.sensors import sensing_fisheye
    e = table(isaac_version).get(name) or {}
    if sensing_fisheye.applies(src, name):                  # the converted camera, as camera_build authors it
        attrs = sensing_fisheye.display_attrs(name, isaac_version)
        if attrs is None:
            return None
    else:
        attrs = dict(e.get("coefficients") or {})
        if e.get("projection") and e["projection"] != "pinhole":
            attrs["cameraProjectionType"] = e["projection"]
    nominal = (attrs.get("omni:lensdistortion:opencvPinhole:imageSize") or attrs.get("omni:lensdistortion:opencvFisheye:imageSize")
               or [attrs.get("fthetaWidth"), attrs.get("fthetaHeight")])
    if None in nominal:
        return None
    m = model_from_attributes(attrs, lens_render_size(sensor.params.get("resolution"), nominal))
    if m.get("f", 0) is None:                               # ideal fisheye: focal rule from the lens validation
        f = (e.get("lens_validation") or {}).get("focal_px")
        if f is None:
            return None
        m["f"] = f
    return m


def camera_as_simulated(sensor, profile, isaac_version: str = "6.1.0") -> dict:
    """What the runtime renders for a camera: {model, width, height, hfov_deg, vfov_deg, max_off_axis_deg, lens}.
    Pinhole path: camera_intrinsics_choice. Profile lens: the lens' render size and the FOV through the optical centre
    (sum of the off-axis angles of the left/right and top/bottom image edges, so > 180 deg is shown as such)."""
    import math
    m = display_model(sensor, isaac_version)
    if m is None:
        w, h, hf = camera_intrinsics_choice(sensor, profile)
        vf = math.degrees(2 * math.atan(math.tan(math.radians(hf) / 2) * h / w))
        return dict(model="pinhole", width=w, height=h, hfov_deg=hf, vfov_deg=vf, max_off_axis_deg=None, lens=False)
    import numpy as np
    from mybots_runtime.sensors.projection import border_rays, nominal_to_render, unproject
    w, h = m["render_wh"]
    cu, cv = nominal_to_render(np.array([m["cx"]]), np.array([m["cy"]]), m["nominal_wh"], m["render_wh"])
    cu, cv = float(cu[0]), float(cv[0])
    off = lambda d: float(np.degrees(np.arccos(np.clip(d[2], -1, 1))))  # noqa: E731
    l, r = unproject(m, [[0.0, cv], [float(w), cv]])
    t, b = unproject(m, [[cu, 0.0], [cu, float(h)]])
    rays = border_rays(m, 16)
    return dict(model=m["model"], width=int(w), height=int(h), hfov_deg=off(l) + off(r), vfov_deg=off(t) + off(b),
                max_off_axis_deg=float(np.degrees(np.arccos(np.clip(rays[:, 2], -1, 1))).max()), lens=True)
