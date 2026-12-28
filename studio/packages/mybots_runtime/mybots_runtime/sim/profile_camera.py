"""The profile's own camera at the mount (CAMERA_LENS_PLAN.md item 2). Kit / pxr only (runtime process).

Reads the profile USD from the offline cache (mybots_runtime.asset_cache; remote root as a recorded fallback), takes
the OPTICAL prim's composed, authored camera attributes and applied API schemas (projection type, f-theta polynomial,
OmniLensDistortion*, focal length, apertures, ...) and authors them on the camera prim at the vehicle mount. The
profile's housing geometry is not brought in (it would sit in front of the lens), and the mount pose / orientation
stay the runtime's own (vehicle release + rig RPY), as for every other sensor.
"""
from __future__ import annotations

SKIP = ("xformOp", "xformOpOrder", "clippingRange", "visibility", "purpose", "proxyPrim",
        "omni:sensor")                                     # sensor scheduling (tickRate): the runtime owns capture timing
SKIP_SCHEMAS = ("OmniSensorAPI",)                          # (a profile tickRate made Replicator steps time out)


def optical_attributes(usd_path: str, optical_prim: str):
    """(applied schemas, {name: (type name, value)}) of the profile's optical camera prim."""
    from pxr import Usd
    st = Usd.Stage.Open(usd_path, load=Usd.Stage.LoadAll)
    p = st.GetPrimAtPath(optical_prim)
    if not p or not p.IsValid():
        raise RuntimeError(f"optical prim {optical_prim} not found in {usd_path}")
    attrs = {}
    for a in p.GetAttributes():
        n = a.GetName()
        if any(n == s or n.startswith(s + ":") for s in SKIP) or not a.HasAuthoredValue():
            continue
        attrs[n] = (str(a.GetTypeName()), a.Get())
    return [str(s) for s in p.GetAppliedSchemas() if str(s) not in SKIP_SCHEMAS], attrs


def author(stage, prim_path: str, schemas, attrs):
    """Apply the schemas and author the attributes on our camera prim."""
    from pxr import Sdf
    p = stage.GetPrimAtPath(prim_path)
    for s in schemas:
        p.AddAppliedSchema(s)
    for n, (tn, v) in attrs.items():
        a = p.GetAttribute(n) or p.CreateAttribute(n, Sdf.ValueTypeNames.Find(tn))
        a.Set(v)


def plain(v):
    """JSON-able value (for meta.json)."""
    try:
        import json
        json.dumps(v)
        return v
    except TypeError:
        try:
            return [float(x) for x in v]
        except TypeError:
            return str(v)
