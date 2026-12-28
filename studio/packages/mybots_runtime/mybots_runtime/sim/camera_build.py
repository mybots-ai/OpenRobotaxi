"""ONE camera build path for the runtime recording (sim/session.py) and the Studio RTX preview / live view
(mybots.studio.rtx_output), so that what the Studio shows is what a run records (v0.2.0 preview fix; phase-1 items 22-24:
the preview always built the pinhole camera, the runtime renders validated profile lenses).

    plan = plan_camera(sensor, profile, isaac_version, asset_path)   # pure except the optical-prim read (pxr)
    author_camera(stage, prim_path, plan, t_local, q_local)          # pxr: the USD camera at the mount
    render product: (plan["width"], plan["height"])

The camera is always the NVIDIA RTX camera (UsdGeom.Camera rendered by RTX). Our code only chooses what is authored
on it, from two sources and nothing else:
- the pinhole path: camera_intrinsics_choice + models.pinhole_camera (generic cameras and exact-pinhole profiles);
- the profile-lens path (renders_profile_lens): the profile's own optical prim attributes and API schemas, copied from
  NVIDIA's USD (profile_camera.optical_attributes / author), rendered at lens_render_size.
- the Sensing equidistant path (sensors/sensing_fisheye.py, user decision 2026-12-16): the profile's optical prim
  converted to NVIDIA's OmniLensDistortionOpenCvFisheyeAPI with k1..k4 = 0.
"""
from __future__ import annotations

from typing import Callable, Optional

CLIP_NEAR_M = 0.05      # existing runtime value (session.py before v0.2.0); no published source: CAMERA_PROVENANCE.md
CLIP_FAR_DEFAULT_M = 500.0   # existing runtime default when the rig gives no range_m; no published source (same)


def nominal_size(lens_attrs: dict, default_wh):
    """Nominal (lens) resolution of a profile camera: the OmniLensDistortion imageSize of its model, else the legacy
    fthetaWidth/Height, else default_wh."""
    model = lens_attrs.get("omni:lensdistortion:model")
    for m in ([model] if model else []) + ["opencvPinhole", "opencvFisheye"]:
        s = lens_attrs.get(f"omni:lensdistortion:{m}:imageSize")
        if s:
            return [s[0], s[1]]
    return [lens_attrs.get("fthetaWidth", default_wh[0]), lens_attrs.get("fthetaHeight", default_wh[1])]


def _schema_model(schemas, lens_attrs):
    """The OmniLensDistortion model token: authored, else the fallback of the applied schema (generatedSchema.usda:
    OpenCvFisheyeAPI :227 'opencvFisheye', OpenCvPinholeAPI 'opencvPinhole')."""
    m = lens_attrs.get("omni:lensdistortion:model")
    if m:
        return m
    from mybots_runtime.sensors.projection import SCHEMA_OF_MODEL
    for model, schema in SCHEMA_OF_MODEL.items():
        if schema in (schemas or []):
            return model
    return None


def needs_profile_asset(profile_source: str, profile_name: str, isaac_version: str = "6.1.0") -> bool:
    """True if this camera is built from its profile USD (the offline-cache asset is then required)."""
    from mybots_runtime.sensors import sensing_fisheye
    from mybots_runtime.sensors.lens import renders_profile_lens
    return sensing_fisheye.applies(profile_source, profile_name) or \
        renders_profile_lens(profile_source, profile_name, isaac_version)


def profile_asset_path(sensor, profile, isaac_version: str = "6.1.0", what: str = "") -> Optional[str]:
    """The profile USD from the offline cache when this camera is built from it, else None. A missing or changed
    asset raises asset_cache.MissingAsset (launches never download; owner rule 2026-11-23). The Studio preview uses
    this; the runtime checks all assets up front (session._require_cached_assets) and passes the same path."""
    src, name = sensor.profile.get("source", ""), sensor.profile.get("name", "")
    if not needs_profile_asset(src, name, isaac_version) or profile is None or not profile.raw.get("asset"):
        return None
    from mybots_runtime import asset_cache
    return asset_cache.require(profile.raw["asset"], isaac_version, what=what or f"camera {sensor.id}")["path"]


def clip_far_m(sensor) -> float:
    return float(sensor.params.get("range_m", CLIP_FAR_DEFAULT_M))


def plan_camera(sensor, profile, isaac_version: str = "6.1.0", asset_path: Optional[str] = None,
                read_optical: Optional[Callable] = None) -> dict:
    """What the runtime authors and renders for a camera sensor:
    {path: 'pinhole' | 'profile_lens' | 'sensing_opencv_fisheye_k0', width, height, hfov_deg, pinhole (models.pinhole_camera),
     schemas, attrs (typed, for author_camera), lens_attrs (plain), lens_model (projection model + schemas) or None,
     sensing_derivation or None}.
    asset_path: the profile USD from the offline cache (required on the lens paths). read_optical: injectable reader
    (tests); default profile_camera.optical_attributes."""
    from mybots_runtime.sensors import sensing_fisheye
    from mybots_runtime.sensors.lens import camera_intrinsics_choice, lens_render_size, renders_profile_lens
    from mybots_runtime.sensors.lens import table as lens_table
    from mybots_runtime.sensors.models import pinhole_camera
    src, name = sensor.profile.get("source", ""), sensor.profile.get("name", "")
    w, h, hfov = camera_intrinsics_choice(sensor, profile)
    plan = dict(path="pinhole", width=int(w), height=int(h), hfov_deg=float(hfov), pinhole=pinhole_camera(hfov, w, h),
                schemas=[], attrs={}, lens_attrs=None, lens_model=None, sensing_derivation=None)
    sensing = sensing_fisheye.applies(src, name)
    if not (sensing or renders_profile_lens(src, name, isaac_version)):
        return plan
    if asset_path is None:
        raise ValueError(f"camera {sensor.id}: the profile lens needs the profile USD from the offline cache")
    from mybots_runtime.sensors.projection import model_from_attributes
    from mybots_runtime.sim import profile_camera as PC
    schemas, attrs = (read_optical or PC.optical_attributes)(asset_path, profile.raw["optical_prim"])
    if sensing:
        schemas, attrs, plan["sensing_derivation"] = sensing_fisheye.convert(schemas, attrs, name)
    lens_attrs = {k: PC.plain(v) for k, (_t, v) in attrs.items()}
    model = _schema_model(schemas, lens_attrs)
    if model and "omni:lensdistortion:model" not in lens_attrs:
        lens_attrs = dict(lens_attrs, **{"omni:lensdistortion:model": model})     # schema fallback token, made explicit
    w, h = lens_render_size(sensor.params.get("resolution"), nominal_size(lens_attrs, (w, h)))
    lens_model = None
    if lens_attrs.get("cameraProjectionType", "pinhole") != "pinhole" or model:
        lens_model = model_from_attributes(lens_attrs, (w, h))
        if lens_model.get("f", 0) is None:                 # ideal fisheye: the validated focal rule of the lens check
            val = (lens_table(isaac_version).get(name) or {}).get("lens_validation") or {}
            lens_model["f"] = val.get("focal_px")
            lens_model["focal_rule"] = val.get("model")
    plan.update(path="sensing_opencv_fisheye_k0" if sensing else "profile_lens", width=int(w), height=int(h),
                schemas=list(schemas), attrs=attrs, lens_attrs=lens_attrs, lens_model=dict(lens_model or {}, schemas=list(schemas)))
    return plan


def _typed(attrs: dict) -> dict:
    """Plain sequences (sensing_fisheye.convert's imageSize (W, H)) -> the USD value type of their type name: USD
    converts a Python tuple to GfVec2d and refuses it on an int2 attribute (seen in test_camera_build 2026-12-16)."""
    from pxr import Sdf
    out = {}
    for n, (tn, v) in attrs.items():
        if isinstance(v, (list, tuple)):
            vt = Sdf.ValueTypeNames.Find(tn)
            cls = vt.type.pythonClass
            if cls is not None:
                v = cls(v) if vt.isArray else cls(*v)       # arrays (float[]): VtArray(seq); vectors (int2): GfVec2i(*v)
        out[n] = (tn, v)
    return out


def author_camera(stage, prim_path: str, plan: dict, t_local, q_local, clip_far: float = CLIP_FAR_DEFAULT_M):
    """Define the RTX camera prim at the mount (rig pose relative to the mount, as every sensor) and author the plan."""
    from pxr import Gf, UsdGeom
    from mybots_runtime import frames
    c = UsdGeom.Camera.Define(stage, prim_path)
    q = frames.multiply(q_local, frames.Q_MOUNT_TO_USD_CAMERA)
    UsdGeom.Xformable(c).AddTranslateOp().Set(Gf.Vec3d(*t_local))
    UsdGeom.Xformable(c).AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(q[0], Gf.Vec3d(*q[1:])))
    if plan["path"] == "pinhole":
        cam = plan["pinhole"]
        c.CreateFocalLengthAttr(cam["focal_length_m"] * 1000.0)        # USD camera units: mm (tenths of scene units)
        c.CreateHorizontalApertureAttr(cam["horizontal_aperture_m"] * 1000.0)
        c.CreateVerticalApertureAttr(cam["vertical_aperture_m"] * 1000.0)
    else:
        from mybots_runtime.sim import profile_camera as PC
        PC.author(stage, prim_path, plan["schemas"], _typed(plan["attrs"]))
    c.CreateClippingRangeAttr(Gf.Vec2f(CLIP_NEAR_M, float(clip_far)))
    return c


def intrinsics_meta(plan: dict) -> dict:
    """The `intrinsics` block of sensors/<id>/meta.json for this plan (unchanged keys from session.py before v0.2.0)."""
    from mybots_runtime.sensors.projection import camera_info
    w, h = plan["width"], plan["height"]
    if plan["lens_model"] is None:
        K = plan["pinhole"]["K"]
        return dict(K=K, width=int(w), height=int(h), hfov_deg=plan["hfov_deg"], distortion="none (pinhole)",
                    camera_info=camera_info(dict(model="pinhole", fx=K[0], fy=K[4], cx=K[2], cy=K[5], render_wh=[w, h])))
    lm = plan["lens_model"]
    out = dict(K=None, width=int(w), height=int(h), distortion=lm.get("model", "profile camera"),
               lens_model=lm, profile_camera_attributes=plan["lens_attrs"],
               projection="mybots_runtime.sensors.projection.project(lens_model, points_optical)",
               camera_info=camera_info({k: v for k, v in lm.items() if k != "schemas"}))
    if plan.get("sensing_derivation"):
        out["sensing_opencv_fisheye_k0"] = plan["sensing_derivation"]
    return out


def authored_summary(stage, prim_path: str) -> dict:
    """{attribute name: value} authored on a camera prim except its pose (+ applied schemas): what a test compares
    between the preview and the recording camera."""
    p = stage.GetPrimAtPath(prim_path)
    out = {a.GetName(): a.Get() for a in p.GetAttributes()
           if a.HasAuthoredValue() and not a.GetName().startswith("xformOp")}
    out["__apiSchemas__"] = [str(s) for s in (p.GetMetadata("apiSchemas").GetAddedOrExplicitItems()
                                              if p.HasMetadata("apiSchemas") else [])]
    return out
