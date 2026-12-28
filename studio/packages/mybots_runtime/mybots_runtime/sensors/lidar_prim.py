"""Configure the actual OmniLidar prim of an RTX lidar (round 5h fix).

`isaacsim.sensors.experimental.rtx.Lidar.create(path, config=..., variant=...)` creates `path` referencing the profile
asset. For SICK profiles the OmniLidar prim is a CHILD (`<path>/LiDAR`). `Lidar.create` authors `aux_output_level` /
`accumulate_outputs` on `path` and sets accumulateOutputs only if the prim already has the attribute. So before this
fix the SICK children ran with accumulateOutputs False and auxOutputType NONE (measured 2026-11-29), and our own
experiment wrote accumulateOutputs on the parent, where RTX ignores it.

Authored on the OmniLidar prim itself:
- accumulateOutputs = True (NVIDIA's full-scan accumulation; docs: "Scan accumulation controlled by
  omni:sensor:Core:accumulateOutputs on OmniLidar prim");
- auxOutputType = the requested level.
Returns what is set, for the manifest.

hide_own_body: the one documented part of NVIDIA's own sensor assets that simulation runs hide (user decision
2026-12-25, section 5: the HESAI XT32's own body mesh; data/sensor_simulation_exceptions.json, docs/SIM_FINDINGS.md
SF-12)."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

ATTRS = ("omni:sensor:tickRate", "omni:sensor:Core:scanRateBaseHz", "omni:sensor:Core:accumulateOutputs",
         "omni:sensor:Core:auxOutputType", "omni:sensor:Core:scanType")
EXCEPTIONS_FILE = Path(__file__).resolve().parents[4] / "data" / "sensor_simulation_exceptions.json"


def omni_lidar_prim(stage, path):
    from pxr import Usd
    root = stage.GetPrimAtPath(path)
    return next((q for q in Usd.PrimRange(root) if q.GetTypeName() == "OmniLidar"), root)


def configure(stage, path, aux_output_level: str = "EXTRA", accumulate: bool = True) -> dict:
    from pxr import Sdf
    p = omni_lidar_prim(stage, path)

    def put(name, typ, value):
        a = p.GetAttribute(name)
        if not a:
            a = p.CreateAttribute(name, typ)
        a.Set(value)
    put("omni:sensor:Core:accumulateOutputs", Sdf.ValueTypeNames.Bool, bool(accumulate))
    put("omni:sensor:Core:auxOutputType", Sdf.ValueTypeNames.Token, aux_output_level)
    return state(stage, path)


def emitter_offset(prim) -> dict:
    """The sensor model's own emitter offset from its prim (omni:sensor:Core:emitterState:*:vertOffsetM / horOffsetM), in
    metres along the prim's +Z. 'single' is False when the emitters differ: there is then no single beam origin, and the
    mean height is used. Measured on VLS_128 (66.11 mm for all 128 emitters): RTX points are relative to the raised origin."""
    vert, hor = [], []
    for a in prim.GetAttributes():
        n = a.GetName()
        if ":emitterState:" in n and n.endswith((":vertOffsetM", ":horOffsetM")):
            (vert if n.endswith("vertOffsetM") else hor).extend(float(v) for v in (a.Get() or []))
    spread = max(vert, default=0.0) - min(vert, default=0.0)
    return {"vertical_m": sum(vert) / len(vert) if vert else 0.0, "single": spread < 1e-4 and max(map(abs, hor), default=0.0) < 1e-4}


def beam_matrix(xform_cache, prim):
    """Local-to-world matrix (row vectors) of the point the beams start from: the OmniLidar prim plus its emitter offset."""
    from pxr import Gf
    return Gf.Matrix4d().SetTranslate(Gf.Vec3d(0, 0, emitter_offset(prim)["vertical_m"])) * xform_cache.GetLocalToWorldTransform(prim)


def place(stage, path, t_mount=(0.0, 0.0, 0.0), q_mount=(1.0, 0.0, 0.0, 0.0), beam_prim=None) -> dict:
    """Put the point the beams start from (the OmniLidar prim) at (t_mount, q_mount wxyz) in the parent (mount) frame.

    NVIDIA's assets may hold the OmniLidar prim away from their root, and the sensor model may raise its emitters above
    that prim; the root is moved by the inverse of that built-in pose. It is read from the composed stage and the result is checked, so a second call changes nothing. The ONLY
    place where a built-in lidar offset is corrected (docs/LIDAR_ORIGIN.md). Returns the built-in pose, for the record."""
    from pxr import Gf, UsdGeom
    root = stage.GetPrimAtPath(path)
    beam = stage.GetPrimAtPath(beam_prim) if beam_prim else omni_lidar_prim(stage, path)
    xf = UsdGeom.Xformable(root)
    if not xf or not UsdGeom.Xformable(beam):           # without Isaac's schemas the beam prim's transform reads as zero
        raise RuntimeError(f"{path}: cannot read the pose of the lidar's beam origin {beam.GetPath()}")
    xc = UsdGeom.XformCache(0)
    scale = Gf.Matrix4d().SetScale(Gf.Transform(xf.GetLocalTransformation()).GetScale())
    in_root = beam_matrix(xc, beam) * xc.GetLocalToWorldTransform(root).GetInverse() * scale    # row vectors
    target = Gf.Matrix4d().SetRotate(Gf.Quatd(float(q_mount[0]), Gf.Vec3d(*map(float, q_mount[1:]))))
    target.SetTranslateOnly(Gf.Vec3d(*map(float, t_mount)))
    built = in_root.RemoveScaleShear()
    xf.ClearXformOpOrder()
    xf.AddTransformOp(opSuffix="mybotsMount").Set(scale * built.GetInverse() * target)
    xc.Clear()
    got = (beam_matrix(xc, beam) * xc.GetLocalToWorldTransform(root.GetParent()).GetInverse()).RemoveScaleShear()
    err_t = (got.ExtractTranslation() - target.ExtractTranslation()).GetLength()
    err_r = (got.ExtractRotation() * target.ExtractRotation().GetInverse()).GetAngle()
    if err_t > 1e-4 or min(err_r, 360.0 - err_r) > 0.01:
        raise RuntimeError(f"{path}: beam origin placed {err_t * 1000:.3f} mm / {err_r:.4f} deg from the requested pose")
    rot = built.ExtractRotation()
    return {"builtin_translation_m": [round(float(v), 7) for v in built.ExtractTranslation()],
            "builtin_rotation_deg": round(float(min(rot.GetAngle(), 360.0 - rot.GetAngle())), 5),
            "builtin_rotation_axis": [round(float(v), 5) for v in rot.GetAxis()], "emitter_offset_m": round(emitter_offset(beam)["vertical_m"], 7), "single_origin": emitter_offset(beam)["single"], "corrected": True}


def state(stage, path) -> dict:
    p = omni_lidar_prim(stage, path)
    out = {"omni_lidar_prim": str(p.GetPath())}
    for a in ATTRS:
        at = p.GetAttribute(a)
        v = at.Get() if at else None
        out[a] = v if isinstance(v, (bool, int, float, str, type(None))) else str(v)
    return out


def simulation_exceptions(path=None) -> dict:
    """data/sensor_simulation_exceptions.json: parts of NVIDIA's own sensor assets that simulation runs hide."""
    return json.loads(Path(path or EXCEPTIONS_FILE).read_text())


def own_body_entry(profile, isaac_version: str, exceptions: dict = None):
    """The listed entry for this profile ({source, name}) in this Isaac Sim version, or None: nothing is hidden."""
    doc = simulation_exceptions() if exceptions is None else exceptions
    key = (isaac_version, (profile or {}).get("source"), (profile or {}).get("name"))
    return next((e for e in doc.get("hidden_prims", [])
                 if (e["isaac_sim"], e["profile"]["source"], e["profile"]["name"]) == key), None)


def _file_sha256(path: str):
    if not path or not Path(path).is_file():
        return None
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def hide_own_body(stage, path, profile, isaac_version: str, exceptions: dict = None):
    """Hide the lidar's own body mesh where data/sensor_simulation_exceptions.json lists it (only the HESAI XT32's
    XT_32_mesh in Isaac Sim 6.1.0: its window shell, 48.7 to 51.7 mm along the beams, loses 7 of the 32 channels).

    No entry for the profile: returns None and changes nothing. Otherwise exactly `<path>/<prim>` is made invisible
    (USD visibility, as the vehicle's window ring) and the record is returned, for meta.json rtx_prim.own_body_hidden
    and the manifest's sensor_simulation_exceptions. Refused with RuntimeError, before anything is changed, if that prim
    is missing or is not a Mesh, or if the file that defines it is not the listed asset (sha256). The sensor prim
    `path` and its OmniLidar prim are never touched."""
    e = own_body_entry(profile, isaac_version, exceptions)
    if e is None:
        return None
    from pxr import Sdf, UsdGeom
    name, want = e["prim"], e["asset"]["sha256"]
    if not Sdf.Path.IsValidIdentifier(name):
        raise RuntimeError(f"{path}: own body entry {name!r} is not the name of a child prim (data/sensor_simulation_exceptions.json)")
    target = f"{path}/{name}"
    what = f"{target} ({e['profile']['name']} own body, data/sensor_simulation_exceptions.json)"
    prim = stage.GetPrimAtPath(target)
    if not prim or not prim.IsValid():
        raise RuntimeError(f"{what}: missing")
    if not prim.IsA(UsdGeom.Mesh):
        raise RuntimeError(f"{what}: not a Mesh but {prim.GetTypeName() or 'a prim without type'!r}")
    files = sorted({s.layer.realPath for s in prim.GetPrimStack() if s.specifier == Sdf.SpecifierDef})
    shas = [_file_sha256(f) for f in files]
    if shas != [want]:
        raise RuntimeError(f"{what}: defined in {files} with sha256 {shas}, not in the listed asset {e['asset']['path']} "
                           f"with sha256 {want}")
    UsdGeom.Imageable(prim).MakeInvisible()
    return dict(prim=target, part=e["part"], reason=e["reason"], approved=e["approved"], evidence=e["evidence"],
                isaac_sim=e["isaac_sim"], profile=dict(e["profile"]), asset=e["asset"]["path"], asset_sha256=want,
                visibility="invisible")


def manifest_exceptions(metas: dict) -> list:
    """The manifest's sensor_simulation_exceptions: the hide_own_body record of every lidar ({sensor_id: meta}) that has
    one, with its sensor_id; [] when none (every rig without an XT32)."""
    return [dict(sensor_id=sid, **m["rtx_prim"]["own_body_hidden"]) for sid, m in sorted(metas.items())
            if m.get("type") == "lidar" and (m.get("rtx_prim") or {}).get("own_body_hidden")]
