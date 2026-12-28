"""Open the pinned garage + calibration-hall entry and stand the pinned vehicle (visual entry) at a spawn point.
Everything the Studio authors goes to the session layer: the release checkouts are never written."""
from __future__ import annotations

import json

import omni.kit.app
import omni.usd

VEHICLE_PRIM = "/World/Vehicle"


class SessionEdit:
    def __init__(self, stage):
        self.stage = stage

    def __enter__(self):
        from pxr import Usd
        self._ctx = Usd.EditContext(self.stage, self.stage.GetSessionLayer())
        self._ctx.__enter__()
        return self.stage

    def __exit__(self, *a):
        self._ctx.__exit__(*a)


async def frames(n: int = 1):
    app = omni.kit.app.get_app()
    for _ in range(n):
        await app.next_update_async()


async def wait_loaded(ctx, timeout_s: float = 180.0):
    import time as _t
    t0 = _t.time()
    while _t.time() - t0 < timeout_s:
        _, done, total = ctx.get_stage_loading_status()
        if done >= total and not ctx.get_stage_streaming_status():
            return True
        await frames(1)
    import carb
    carb.log_warn(f"[mybots.studio] stage still streaming after {timeout_s:.0f} s - continuing")
    return False


async def open_garage(pins, spawn_name: str = "garage_exit_lane"):
    """Returns (stage, vehicle_xyz, vehicle_yaw_deg)."""
    env, veh = pins.environment, pins.vehicle
    ctx = omni.usd.get_context()
    await ctx.open_stage_async(str(env.checkout / env.extra["studio_entry"]))   # the pinned entry itself (v0.6.4+)
    from .core.session_layer import keep_in_session_layer
    keep_in_session_layer(ctx.get_stage())                 # later writes into the edit target, also Kit's, stay there (Q14)
    await wait_loaded(ctx)
    stage = ctx.get_stage()
    keep_in_session_layer(stage)                           # and after loading (Q14)
    fixes = ensure_stage_metrics(stage)
    sp = json.loads((env.checkout / env.extra["spawn_points"]).read_text())["spawn_points"][spawn_name]
    xyz, yaw = tuple(float(v) for v in sp["xyz_m"]), float(sp["yaw_deg"])
    from pxr import Gf, UsdGeom
    with SessionEdit(stage):
        v = stage.DefinePrim(VEHICLE_PRIM, "Xform")
        v.GetReferences().AddReference(str(veh.entry_path))
        x = UsdGeom.Xformable(v)
        x.ClearXformOpOrder()
        x.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        x.AddRotateZOp().Set(yaw)
    await frames(10)
    await wait_loaded(ctx)
    return stage, xyz, yaw, fixes


def ensure_stage_metrics(stage):
    """Check only (no override): the pinned entry must declare 1 m / Z up (campus v0.6.4 'stage_metrics'). A wrong unit
    makes RTX lidars return no points, so any mismatch is reported in the Vehicle panel and the log."""
    import carb
    from pxr import UsdGeom
    problems = []
    if UsdGeom.GetStageMetersPerUnit(stage) != 1.0:
        problems.append(f"metersPerUnit {UsdGeom.GetStageMetersPerUnit(stage)} (expected 1.0)")
    if UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z:
        problems.append(f"upAxis {UsdGeom.GetStageUpAxis(stage)} (expected Z)")
    if problems:
        carb.log_error("[mybots.studio] pinned garage entry has wrong stage metrics: " + "; ".join(problems))
    return problems


def frame_camera(stage, eye, target):
    """Point the viewport camera (user can orbit / zoom from here)."""
    from omni.kit.viewport.utility import get_active_viewport
    from pxr import Gf, UsdGeom
    vp = get_active_viewport()
    cam = stage.GetPrimAtPath(vp.camera_path)
    with SessionEdit(stage):                               # both writes in the session layer (never saved)
        xc = UsdGeom.Xformable(cam)
        xc.ClearXformOpOrder()
        xc.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse())
        try:                                               # orbit around the car, not the old centre of interest
            cam.CreateAttribute("omni:kit:centerOfInterest", __import__("pxr").Sdf.ValueTypeNames.Vector3d).Set(
                Gf.Vec3d(0, 0, -(Gf.Vec3d(*eye) - Gf.Vec3d(*target)).GetLength()))
        except Exception:
            pass


async def swap_vehicle(stage, entry):
    """Replace the vehicle on the open stage (session layer only), at the same place."""
    from pxr import Sdf
    with SessionEdit(stage):
        stage.GetPrimAtPath(VEHICLE_PRIM).GetReferences().SetReferences([Sdf.Reference(str(entry))])
    await frames(10)
    await wait_loaded(omni.usd.get_context())


def place_vehicle(stage, xyz, yaw):
    """Move the vehicle (session layer) to a spawn pose."""
    from pxr import Gf, UsdGeom
    with SessionEdit(stage):
        x = UsdGeom.Xformable(stage.GetPrimAtPath(VEHICLE_PRIM))
        ops = {op.GetOpName(): op for op in x.GetOrderedXformOps()}
        ops["xformOp:translate"].Set(Gf.Vec3d(*xyz))
        ops["xformOp:rotateZ"].Set(float(yaw))


def load_spawns(pins):
    env = pins.environment
    return json.loads((env.checkout / env.extra["spawn_points"]).read_text())["spawn_points"]


BUILDING_PARTS = (("/World/Buildings", ("Garage_Wall_", "Garage_Roof")), ("/World/CalibrationHall", ("CalHall_Wall_", "CalHall_Roof")))


def building_boxes(stage):
    """(min, max) of the garage and of the hall, from their walls and roof. A building that the stage does not show gives no box."""
    from pxr import Gf, Usd, UsdGeom
    cache, out = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]), []
    for group, names in BUILDING_PARTS:
        g = stage.GetPrimAtPath(group)
        box = Gf.Range3d()
        for c in (g.GetChildren() if g else []):
            if c.GetName().startswith(names):
                box.UnionWith(cache.ComputeWorldBound(c).ComputeAlignedRange())
        if not box.IsEmpty():
            out.append((tuple(box.GetMin()), tuple(box.GetMax())))
    return out


class ViewClip:
    """Keeps the car visible while the user orbits outside the building: moves only the near plane of the viewport camera (core/view_clip.py)."""

    def __init__(self, viewport_api):
        self.api, self.stage_id, self.boxes, self.near = viewport_api, None, [], None

    def update(self, stage, car_xyz):
        from pxr import Gf, Usd, UsdGeom
        from .core import view_clip as VC
        cam = stage.GetPrimAtPath(self.api.camera_path)
        if not cam or not cam.IsA(UsdGeom.Camera):
            return
        if self.stage_id != id(stage):
            self.stage_id, self.boxes, self.near = id(stage), building_boxes(stage), None
        m = UsdGeom.Xformable(cam).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        near = VC.near_plane(m.ExtractTranslation(), m.TransformDir(Gf.Vec3d(0, 0, -1)), (car_xyz[0], car_xyz[1], car_xyz[2] + VC.CAR_CENTRE_Z_M), VC.CAR_RADIUS_M, self.boxes)
        if self.near is None or abs(near - self.near) > 0.02 or (near == VC.DEFAULT_NEAR_M) != (self.near == VC.DEFAULT_NEAR_M):
            self.near = near
            with SessionEdit(stage):
                UsdGeom.Camera(cam).GetClippingRangeAttr().Set(Gf.Vec2f(near, 1.0e6))
