"""Guards for PhysX Vehicle assets (pure; works on any pxr Usd.Prim)."""
from __future__ import annotations

FLAT_KEY = "physxVehicle:referenceFrameIsCenterOfMass"


def vehicle_frame_problems(prim) -> list:
    """PhysX reads customData physxVehicle = {referenceFrameIsCenterOfMass = 0} as a NESTED dictionary. Written as the
    flat key "physxVehicle:referenceFrameIsCenterOfMass" it is silently ignored: wheel/suspension frames become relative
    to the centre of mass and no wheel touches the ground (wheel spike finding). Returns a list of problems ([] = ok)."""
    cd = prim.GetCustomData() or {}
    problems = []
    if FLAT_KEY in cd:
        problems.append(f"{prim.GetPath()}: customData has the flat key '{FLAT_KEY}' (ignored by PhysX); use the nested "
                        f"dictionary physxVehicle = {{ referenceFrameIsCenterOfMass = 0 }}")
    nested = cd.get("physxVehicle")
    if not isinstance(nested, dict) or nested.get("referenceFrameIsCenterOfMass") is not False:
        problems.append(f"{prim.GetPath()}: physxVehicle.referenceFrameIsCenterOfMass must be false (frames relative to base_link)")
    return problems


def hidden_part_problems(vehicle_prim, exceptions: dict) -> list:
    """The vehicle release may hide documented parts in simulation runs (simulation_exceptions.json, e.g. the OR68's lidar
    window ring). Every listed part must exist and be hidden, and no other part that can be drawn may be hidden."""
    from pxr import Usd, UsdGeom
    root, listed, problems = str(vehicle_prim.GetPath()), set(), []
    for item in (exceptions or {}).get("hidden_prims", []):
        path = root + item["prim"][len("/MyBots"):]
        listed.add(path)
        p = vehicle_prim.GetStage().GetPrimAtPath(path)
        if not p or UsdGeom.Imageable(p).ComputeVisibility() != UsdGeom.Tokens.invisible:
            problems.append(f"{path}: listed as hidden in simulation runs, but it is missing or visible")
    if exceptions:
        for p in Usd.PrimRange(vehicle_prim):
            if p.IsA(UsdGeom.Gprim) and str(p.GetPath()) not in listed and \
                    UsdGeom.Imageable(p).ComputePurpose() in (UsdGeom.Tokens.default_, UsdGeom.Tokens.render) and \
                    UsdGeom.Imageable(p).ComputeVisibility() == UsdGeom.Tokens.invisible:
                problems.append(f"{p.GetPath()}: hidden, but not a documented simulation exception")
    return problems
