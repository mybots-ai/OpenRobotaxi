"""Sensing fisheyeEquidistant profiles -> NVIDIA OmniLensDistortionOpenCvFisheyeAPI with k1..k4 = 0.   ALWAYS ON.

User decision 2026-12-16 (FISHEYE approved): the 3 equidistant Sensing profiles (SG3S-H190XA, SG8S-H120YA, SG8S-H60SA)
are authored with NVIDIA's OmniLensDistortionOpenCvFisheyeAPI, zero distortion coefficients, no switch. The 3
orthographic ones (SG2-H60YA, SG2-H100F1A, SG5-H110SA) are removed from the product (no NVIDIA schema matches an
orthographic projection; tools/gates/r5/update_verification_table.py OWNER_RULES, config/supported_cameras.json).

Why (docs/v020_sensors/CAMERA_PROVENANCE.md, section "Sensing fisheye"):
- CONFIRMED (pxr read of the offline cache): the NVIDIA USDs of these three cameras author only cameraProjectionType =
  fisheyeEquidistant and no OmniLensDistortion schema. NVIDIA removed that projection type
  (/opt/IsaacSim/extscache/omni.replicator.core-1.13.36+110.3.0.lx64.r.cp312/docs/CHANGELOG.md:683, 1.11.21: "Remove
  deprecated camera models: (fisheyeOrthographic, fisheyeEquidistant, fisheyeEquisolid)";
  extsDeprecated/isaacsim.sensors.camera/isaacsim/sensors/camera/camera.py:1726-1728 "no longer supported"), and RTX in
  Isaac 6.1 renders them as a centred pinhole (our AprilTag check 2026-11-23, lens table `rtx_6_1_renders`).
- CONFIRMED: NVIDIA's replacement schema is OmniLensDistortionOpenCvFisheyeAPI (omni.usd.schema.omni_lens_distortion
  generatedSchema.usda:223-266; https://docs.isaacsim.omniverse.nvidia.com/6.1.0/sensors/isaacsim_sensors_camera.html
  names OpenCV fisheye as natively supported). With k1..k4 = 0 the OpenCV fisheye model is theta_d = theta, i.e.
  r = f * theta, the equidistant projection (OpenCV fisheye model,
  https://docs.opencv.org/4.x/db/d58/group__calib3d__fisheye.html; projection._kannala_brandt).

What is authored (every number from the profile's own NVIDIA USD, nothing invented):
- fx = fthetaWidth * focalLength / horizontalAperture, fy = fthetaHeight * focalLength / verticalAperture.
  SOURCE (CONFIRMED, same formula): NVIDIA's own legacy -> OpenCV fisheye conversion,
  /opt/IsaacSim/extsDeprecated/isaacsim.sensors.camera/isaacsim/sensors/camera/camera.py:1991-1992
  (Camera.set_kannala_brandt_properties: "fx = nominal_width * self.get_focal_length() / self.get_horizontal_aperture()",
  then set_opencv_fisheye_properties; file sha256 e99690c5a5f90cf49781ce96fa43a0e471642e5fd9ebfd0e0f0b869b6d0c059f).
  (isaacsim.ros2.core camera_info_utils.py:118-119 is only NVIDIA's pinhole fallback, not this conversion; not a
  source here - corrected 2026-12-16.) nominal_width/height = the profile's
  fthetaWidth/Height (its nominal resolution). Square pixels: 5.76 mm / 1920 px = 3.0 um = 4.608 / 1536;
  8.064 / 3840 = 2.1 um = 4.536 / 2160 (CONFIRMED arithmetic). That these are the real lenses' focal lengths: NOT
  CONFIRMED (no Sensing datasheet read).
- cx, cy = fthetaCx, fthetaCy (as set_kannala_brandt_properties: optical_centre_x/y -> cx/cy);
  imageSize = (fthetaWidth, fthetaHeight); k1..k4 = 0 (user decision 2026-12-16).
- The legacy projection attributes (cameraProjectionType, ftheta*, p0/p1, s0..s3) are NOT copied: with them the RTX
  result of mixing a removed projection type with an OmniLensDistortion schema is UNKNOWN.
Known differences, NOT CONFIRMED against the real lens: the schema has no FOV limit, so RTX renders the full width of
the sensor (SG3S: about 219 deg across 1920 px at f = 503.3 px, the profile's fthetaMaxFov is 190; SG8S-H120YA about
115 deg (fthetaMaxFov 120), SG8S-H60SA about 59 deg (fthetaMaxFov 60)). It does NOT render the whole sensor (corrected
2026-12-25): Isaac Sim 6.1 renders this schema only inside a disc of radius imageSize.width / 2 about the principal
point and fills the rest of the picture with one flat colour (NVIDIA isaac-sim/IsaacSim issue 838, open; measured for
SG8S-H120YA at 1920x1080: the four corners are empty, 5.6 % of the pixels; a known limitation). The NVIDIA
polynomial coefficients of these profiles
are not used (their meaning is UNKNOWN; every reading of them failed the 2026-11-23 lens check). The rendering is
judged per profile by the camera G2 re-run (R1, g2_cameras_v020) and the AprilTag turntable lens check (R2,
lens_check_or68) (CAMERA_PASS_RULES_DRAFT.md); STATUS below records each profile's result (metadata text only, written
to the recording's meta.json derivation; it changes nothing that is rendered).
"""
from __future__ import annotations

from typing import Dict, Tuple

PROFILES = ("SG3S-ISX031C-GMSL2F-H190XA", "SG8S-AR0820C-5300-G2A-H120YA", "SG8S-AR0820C-5300-G2A-H60SA")
SCHEMA = "OmniLensDistortionOpenCvFisheyeAPI"
PRE = "omni:lensdistortion:opencvFisheye:"
LEGACY = ("cameraProjectionType", "ftheta", "p0", "p1", "s0", "s1", "s2", "s3", "openCVFx", "openCVFy",
          "physicalDistortion")
NEEDED = ("focalLength", "horizontalAperture", "verticalAperture", "fthetaWidth", "fthetaHeight", "fthetaCx", "fthetaCy")
MODEL_NAME = "opencvFisheye, k1..k4 = 0 (NVIDIA OmniLensDistortionOpenCvFisheyeAPI from the profile's fisheyeEquidistant; user decision 2026-12-16)"
DECISION = "user decision 2026-12-16"
# Per-profile validation status (metadata text in the derivation; sources: workspace/v020/cam_jobs/g2_cameras/cameras.json
# sha256 8268a271...eb91, workspace/v020/cam_jobs/lens_check_or68/lens_check_or68.json sha256 40855a44...445c, user
# answers 2026-12-16, docs/v020_sensors/APPROVAL_BATCH_1_ANSWERS_4.md).
STATUS = {
    "SG8S-AR0820C-5300-G2A-H120YA": "validated 2026-12-16 on the OR68: g2_cameras_v020 PASS + lens_check_or68 (AprilTag "
                                    "turntable lens check, R2) PASS, median 1.175 px, max 2.817 px",
    "SG8S-AR0820C-5300-G2A-H60SA": "lens_check_or68 (AprilTag turntable lens check, R2) FAIL 2026-12-16 on the OR68: max "
                                   "4.524 px > 4.0 px; not in the product",
    "SG3S-ISX031C-GMSL2F-H190XA": "not validated for the product: out of v0.2.0 (D19, user answers 2026-12-16)",
}


def applies(profile_source: str, profile_name: str) -> bool:
    """True for the three Sensing equidistant cameras (user decision 2026-12-16; no switch)."""
    return profile_source == "isaac_rtx" and profile_name in PROFILES


def _legacy(name: str) -> bool:
    return any(name == p or name.startswith(p) for p in LEGACY)


def convert(schemas, attrs: Dict[str, Tuple[str, object]], profile_name: str):
    """(schemas, typed attrs {name: (type name, value)}) of the profile's optical prim -> (schemas, attrs, derivation)
    for OmniLensDistortionOpenCvFisheyeAPI with k1..k4 = 0. Raises if a needed value is not authored (no guessing).
    profile_name selects the derivation's status text (STATUS); the authored schemas and attrs do not depend on it."""
    missing = [n for n in NEEDED if n not in attrs]
    if missing:
        raise ValueError(f"Sensing equidistant -> OpenCV fisheye: not authored in the profile USD: {missing}")
    v = {n: float(attrs[n][1]) for n in NEEDED}
    fx = v["focalLength"] / v["horizontalAperture"] * v["fthetaWidth"]
    fy = v["focalLength"] / v["verticalAperture"] * v["fthetaHeight"]
    W, H = int(round(v["fthetaWidth"])), int(round(v["fthetaHeight"]))
    out = {n: tv for n, tv in attrs.items() if not _legacy(n)}
    out.update({"omni:lensdistortion:model": ("token", "opencvFisheye"),   # set explicitly, as NVIDIA's example does
                PRE + "cx": ("float", v["fthetaCx"]), PRE + "cy": ("float", v["fthetaCy"]),   # (camera_opencv_fisheye.py:103)
                PRE + "fx": ("float", fx), PRE + "fy": ("float", fy),
                PRE + "imageSize": ("int2", (W, H)),
                **{PRE + f"k{i}": ("float", 0.0) for i in range(1, 5)}})
    derivation = dict(decision=DECISION, status=STATUS.get(profile_name, "not validated on the GPU"),
                      fx="fthetaWidth * focalLength / horizontalAperture", fy="fthetaHeight * focalLength / verticalAperture",
                      formula_source="isaacsim.sensors.camera camera.py:1991-1992 (set_kannala_brandt_properties)",
                      cx_cy="fthetaCx, fthetaCy", imageSize="fthetaWidth x fthetaHeight", k="0, 0, 0, 0 (user decision 2026-12-16)",
                      inputs=v, dropped=sorted(n for n in attrs if _legacy(n)))
    return list(schemas) + ([SCHEMA] if SCHEMA not in schemas else []), out, derivation


def _table_attrs(profile_name: str, isaac_version: str):
    """The optical-prim values convert() needs, from the lens table (opencv_fisheye_k0.usd_inputs: pxr read of the
    NVIDIA USD, pinned by sha256 = the cache manifest's; coefficients: fthetaWidth/Height/Cx/Cy), or None."""
    from mybots_runtime.sensors import lens
    e = lens.table(isaac_version).get(profile_name) or {}
    u, c = (e.get("opencv_fisheye_k0") or {}).get("usd_inputs") or {}, e.get("coefficients") or {}
    attrs = {n: ("float", u[n] if n in u else c.get(n)) for n in NEEDED}
    return None if any(v is None for _t, v in attrs.values()) else attrs


def display_attrs(profile_name: str, isaac_version: str = "6.1.0"):
    """Plain {name: value} of the converted camera for the Studio FOV outline, or None. From the lens table, not the
    cached USD: no pxr or cache needed, and the outline does not depend on when the cache was filled (review
    2026-12-16). The runtime authors from the cached USD whose sha256 equals the one recorded in the table."""
    attrs = _table_attrs(profile_name, isaac_version)
    if attrs is None:
        return None
    _s, out, _d = convert([], attrs, profile_name)
    return {k: (list(v) if isinstance(v, tuple) else v) for k, (_t, v) in out.items()}
