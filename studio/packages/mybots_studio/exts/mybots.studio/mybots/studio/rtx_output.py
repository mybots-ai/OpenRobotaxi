"""'Show RTX output' for the selected sensor (on request): the real RTX sensor, created on the open garage stage the
same way the runtime creates it (mybots_runtime.sim.session._create_sensors: a prim under the mount, rig RPY as the
local orientation; cameras = the runtime's camera, built by the same code (mybots_runtime.sim.camera_build: pinhole,
validated profile lens, or the Sensing NVIDIA OpenCV fisheye - v0.2.0 preview fix); lidars = isaacsim.sensors.experimental.rtx.Lidar with
the profile's config/variant). One capture, then the sensor is released and its prim removed.

Lifecycle rule (spikes/m6_preview): a LidarSensor must be released BEFORE the next one is created.
The sensor prims are real sensors (not helpers); they are authored on the session layer and removed after the capture.
"""
from __future__ import annotations

import contextlib
import time

import numpy as np

from mybots_runtime import frames
from mybots_runtime.sensors.models import lidar_spherical_to_xyz

from .core.session_layer import keep_in_session_layer, replicator_into_edit_target
from .scene_setup import VEHICLE_PRIM, SessionEdit, frames as wait_frames

ROOT = "/World/MyBotsStudioRTX"


def _np(a):
    if a is None:
        return None
    return a.numpy() if hasattr(a, "numpy") else np.asarray(a)


_PLAY = dict(users=0, was=False)
_HIDDEN = {}                                               # prim path -> number of sensors that need it hidden


@contextlib.contextmanager
def timeline_playing():
    """RTX sensors deliver data only while the timeline plays (a camera in a fresh session: no frame at all without it)."""
    import omni.timeline
    import omni.usd
    tl = omni.timeline.get_timeline_interface()
    if _PLAY["users"] == 0:                                # captures and the live view can overlap: the last one pauses
        _PLAY["was"] = tl.is_playing()
    _PLAY["users"] += 1
    keep_in_session_layer(omni.usd.get_context().get_stage())   # physics writes into the edit target found at play (Q14)
    tl.play()
    try:
        yield
    finally:
        _PLAY["users"] -= 1
        if _PLAY["users"] == 0 and not _PLAY["was"]:
            tl.pause()


class RtxOutput:
    def __init__(self, stage, vehicle, profiles):
        self.stage, self.vehicle, self.profiles = stage, vehicle, profiles
        self._held = []                                     # nothing is held between captures (released before return)

    def mount_prim(self, mount: str) -> str:
        return VEHICLE_PRIM + self.vehicle.mounts[mount].usd_path[len("/MyBots"):]

    def _remove(self, path):
        with SessionEdit(self.stage):
            if self.stage.GetPrimAtPath(path):
                self.stage.RemovePrim(path)

    @contextlib.contextmanager
    def simulation_exceptions(self):
        """While a simulated sensor runs: the parts the vehicle release hides in simulation runs (OR68: the lidar window
        ring) are hidden, as in a run. The Vehicle screen shows them again afterwards."""
        from pxr import Sdf
        layer, paths = self.stage.GetSessionLayer(), []
        for item in self.vehicle.simulation_exceptions.get("hidden_prims", []):
            p = VEHICLE_PRIM + item["prim"][len("/MyBots"):]
            if self.stage.GetPrimAtPath(p):
                if not layer.GetAttributeAtPath(p + ".visibility"):
                    with SessionEdit(self.stage):
                        self.stage.GetPrimAtPath(p).CreateAttribute("visibility", Sdf.ValueTypeNames.Token).Set("invisible")
                _HIDDEN[p] = _HIDDEN.get(p, 0) + 1
                paths.append(p)
        try:
            yield
        finally:
            for p in paths:                                  # shown again only after the last sensor has ended
                _HIDDEN[p] -= 1
                if _HIDDEN[p] == 0 and self.stage.GetPrimAtPath(p):
                    with SessionEdit(self.stage):
                        self.stage.GetPrimAtPath(p).RemoveProperty("visibility")

    async def capture(self, sensor, timeout_s: float = 60.0) -> dict:
        """Returns {'type', 'points_sensor' (N,3) | 'rgb' (H,W,3), 'pose' (world 4x4 rows), 'seconds', 'prim'}."""
        import os
        if os.environ.get("MYBOTS_STUDIO_TEST_STALL_IN_CAPTURE") == "1":   # watchdog test hook: a hung main thread
            time.sleep(10 ** 6)
        if os.environ.get("MYBOTS_STUDIO_TEST_NATIVE_STALL_IN_CAPTURE") == "1":   # test hook: a native hang HOLDING the GIL
            import ctypes
            ctypes.PyDLL(None).sleep(10 ** 6)
        with self.simulation_exceptions():
            if sensor.type == "lidar":
                return await self._lidar(sensor, timeout_s)
            if sensor.type == "camera":
                return await self._camera(sensor, timeout_s)
        raise ValueError(f"RTX output for {sensor.type} is not available in this version")

    def camera_plan(self, s):
        """The runtime's camera build plan for sensor s (sim/camera_build.plan_camera, the code session.py records with):
        same lens, attributes, schemas and render size as the recording. The profile USD comes from the offline cache
        only (missing -> clear error, no download)."""
        from mybots_runtime.sim import camera_build
        prof = self.profiles.get(s.profile["source"], s.type, s.profile["name"])
        ver = self.profiles.isaac_version
        return camera_build.plan_camera(s, prof, ver, camera_build.profile_asset_path(s, prof, ver, what="RTX output " + s.id))

    def author_camera(self, s, path, plan):
        """Author the planned camera at the mount on the session layer (as the runtime does on its stage)."""
        from mybots_runtime.sim import camera_build
        t_local, q_local = frames.mount_local_pose(s)
        with SessionEdit(self.stage):
            camera_build.author_camera(self.stage, path, plan, t_local, q_local, camera_build.clip_far_m(s))

    def _world_matrix(self, path, lidar=False):
        """World pose of a sensor prim; for a lidar: of the point its beams start from (its points are relative to it)."""
        from pxr import UsdGeom
        from mybots_runtime.sensors import lidar_prim
        xc = UsdGeom.XformCache()
        m = lidar_prim.beam_matrix(xc, lidar_prim.omni_lidar_prim(self.stage, path)) if lidar else \
            xc.GetLocalToWorldTransform(self.stage.GetPrimAtPath(path))
        return [[m[i][j] for j in range(4)] for i in range(4)]

    async def _lidar(self, s, timeout_s):
        import omni.kit.app
        import omni.timeline
        omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.sensors.experimental.rtx", True)
        import isaacsim.sensors.experimental.rtx as xr
        from pxr import Gf, UsdGeom
        prof = self.profiles.get(s.profile["source"], s.type, s.profile["name"])
        path = f"{self.mount_prim(s.mount)}/{s.id}_studio_rtx"
        if prof is not None and prof.raw.get("asset"):         # offline cache only: missing -> clear error, no download
            from mybots_runtime import asset_cache
            asset_cache.require(prof.raw["asset"], self.profiles.isaac_version, what="RTX output " + s.id)
        self._remove(path)
        kw = dict(config=s.profile["name"], aux_output_level="EXTRA")
        if prof is not None and prof.raw.get("variant"):
            kw.update(config=prof.raw.get("config"), variant=prof.raw["variant"])
        t0 = time.time()
        with SessionEdit(self.stage):
            lid = xr.Lidar.create(path, **kw)
            from mybots_runtime.sensors import lidar_prim             # round-5h fix (as the runtime)
            lidar_prim.configure(self.stage, path, "EXTRA", accumulate=True)
            lidar_prim.place(self.stage, path, *frames.mount_local_pose(s))
            lidar_prim.hide_own_body(self.stage, path, s.profile, self.profiles.isaac_version)   # XT32 body, as the runtime
        with SessionEdit(self.stage), replicator_into_edit_target():   # its render product and render variables (Q14)
            sensor = xr.LidarSensor(lid, annotators=["generic-model-output"])
        play = timeline_playing()
        play.__enter__()
        best, diag = None, dict(reads=0, empty=0, complete=0)
        try:
            while time.time() - t0 < timeout_s:
                await wait_frames(1)
                data, _ = sensor.get_data("generic-model-output")
                if data is None:
                    continue
                diag["reads"] += 1
                gm = xr.parse_generic_model_output_data(data)
                n = int(getattr(gm, "numElements", 0) or 0)
                if gm.scanComplete:
                    diag["complete"] += 1
                if n == 0:
                    diag["empty"] += 1
                elif gm.scanComplete and (best is None or n >= best[0]):
                    best = (n, np.array(gm.x, copy=True)[:n], np.array(gm.y, copy=True)[:n], np.array(gm.z, copy=True)[:n])
                    if diag["complete"] >= 8:              # the first scans after creation can be partial (warm-up):
                        break                              # keep the fullest of 8 complete scans
                gm = data = None
        finally:
            play.__exit__(None, None, None)
            pose = self._world_matrix(path, lidar=True)
            sensor = lid = None                              # release BEFORE any other sensor is created (M6 rule)
            await wait_frames(2)
            self._remove(path)
        out = dict(type="lidar", seconds=round(time.time() - t0, 2), prim=path, pose=pose, diag=diag)
        if best is None:
            out.update(points_sensor=np.zeros((0, 3), np.float32))
        else:
            out.update(points_sensor=lidar_spherical_to_xyz(best[1], best[2], best[3]))
        return out

    async def _camera(self, s, timeout_s):
        import omni.kit.app
        omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("omni.replicator.core", True)
        import omni.replicator.core as rep
        plan = self.camera_plan(s)                              # exactly what the runtime records (camera_build)
        w, h = plan["width"], plan["height"]
        path = f"{self.mount_prim(s.mount)}/{s.id}_studio_rtx"
        self._remove(path)
        t0 = time.time()
        self.author_camera(s, path, plan)
        await wait_frames(2)
        with SessionEdit(self.stage), replicator_into_edit_target():   # its render product (Q14)
            rp = rep.create.render_product(path, (int(w), int(h)))
        ann = rep.AnnotatorRegistry.get_annotator("rgb")
        ann.attach([rp])
        rgb, good = None, 0
        play = timeline_playing()
        play.__enter__()
        try:
            while time.time() - t0 < timeout_s:
                await wait_frames(2)
                a = _np(ann.get_data())
                if a is not None and a.size and a.ndim == 3 and float(a[..., :3].mean()) > 2.0:
                    good += 1
                    rgb = a[..., :3].astype(np.uint8).copy()
                    if good >= 8:                           # a few frames: the renderer has converged
                        break
        finally:
            play.__exit__(None, None, None)
            try:
                ann.detach([rp])
            except Exception:
                pass
            try:
                rp.destroy()
            except Exception:
                pass
            pose = self._world_matrix(path)
            await wait_frames(2)
            self._remove(path)
        return dict(type="camera", rgb=rgb, seconds=round(time.time() - t0, 2), prim=path, pose=pose,
                    camera_build=plan["path"], render_wh=[int(w), int(h)])


def points_to_world(points_sensor, pose_rows):
    """Sensor-frame points -> world with the USD row-vector convention (p_world = [p, 1] @ M)."""
    P = np.asarray(points_sensor, float)
    if not len(P):
        return []
    M = np.asarray(pose_rows, float)
    W = np.concatenate([P, np.ones((len(P), 1))], 1) @ M
    return W[:, :3].tolist()


def topdown_image(points_sensor, size=(480, 270), half_m=None, rgb=None, sector=None, top_m=None):
    """Top-down scatter of a lidar scan (sensor frame, +X up), for the live view panel. The scale adapts to the scan
    (95th percentile of the horizontal range, 4..40 m) unless half_m is given; range rings every 2 / 5 / 10 m.
    `rgb` (u in 0..1 -> (r, g, b), the redesign passes ``ui/theme.distance_rgb``): colour by distance from the sensor
    over 0 .. `top_m` (the scan's ``core/view3d.scan_scale_m``, its 98th percentile distance, computed once per capture
    and given to the 3D view too; computed here from all points when not given), with the same distance-to-step
    mapping as the 3D points (``view3d.distance_u`` + ``view3d.lut_index``); farther points keep the last colour (user
    2026-12-24); without it (classic UI) the colour follows the height, as before. `sector`
    (``core/drive_core.lidar_sector``, from the profile): the sensor in the middle and every direction drawn, with the
    edges of a fan narrower than a full turn (user 2026-12-23); None: the sensor at the bottom row, as before."""
    from .core.drive_core import draw_sector_edges, topdown_origin
    W, H = size
    img = np.full((H, W, 3), 22, np.uint8)
    P = np.asarray(points_sensor, float)
    if half_m is None:
        half_m = float(np.clip(np.percentile(np.hypot(P[:, 0], P[:, 1]), 95) * 1.15, 4.0, 40.0)) if len(P) else 25.0
    cx, cy = topdown_origin(W, H, sector)
    k0 = (H / 2 if sector is not None else H) / half_m
    step = 2 if half_m <= 10 else (5 if half_m <= 25 else 10)
    yy, xx = np.mgrid[0:H, 0:W]
    rr = np.hypot((xx - cx) / k0, (cy - yy) / k0)
    for r in np.arange(step, half_m + 1e-6, step):
        img[np.abs(rr - r) < 0.5 / k0 * 1.5] = 48
    draw_sector_edges(img, (cx, cy), k0, sector, (90, 90, 90))
    if len(P):
        k = k0
        u = (cx - P[:, 1] * k).astype(int)
        v = (cy - P[:, 0] * k).astype(int)
        ok = (u >= 0) & (u < W) & (v >= 0) & (v < H)
        if rgb is not None:
            from .core import view3d as V
            dist = np.linalg.norm(P[:, :3], axis=1)
            top = top_m if top_m else (V.scan_scale_m(dist) or 1.0)
            n = 64
            lut = np.array([rgb(i / (n - 1)) for i in range(n)], dtype=np.uint8)
            img[v[ok], u[ok]] = lut[V.lut_index(V.distance_u(dist[ok], top), n)]
        else:
            z = np.clip((P[ok, 2] + 1.0) / 3.0, 0, 1)
            img[v[ok], u[ok]] = np.stack([60 + 195 * z, 220 - 80 * z, 120 + 100 * (1 - z)], 1).astype(np.uint8)
    if sector is not None:
        img[int(cy) - 3:int(cy) + 3, int(cx) - 3:int(cx) + 3] = 255
    else:
        img[H - 8:H - 2, W // 2 - 3:W // 2 + 3] = 255
    return img


class LiveView:
    """Coverage live view: ONE sensor kept alive at the car's position, started only on request, released on stop
    (before any other sensor is created). Camera: the frame; lidar: a top-down scan, both refreshed continuously."""

    def __init__(self, state, rtx: RtxOutput, watchdog=None):
        import omni.ui as ui
        self.state, self.rtx, self.watchdog = state, rtx, watchdog
        self.provider = ui.ByteImageProvider()
        self.last_image = None
        self._h = None
        self._task = None

    def _show(self, rgb):
        h, w = rgb.shape[:2]
        rgba = np.concatenate([rgb[..., :3], np.full((h, w, 1), 255, np.uint8)], axis=-1)
        self.provider.set_bytes_data(rgba.flatten().tolist(), [w, h])
        self.last_image = rgb

    def start(self, sensor_id):
        import omni.kit.async_engine
        if self._task is not None:
            self.stop()
        self._task = omni.kit.async_engine.run_coroutine(self._run(sensor_id))

    def stop(self):
        self._stop = True
        if self.state.live_view and self.state.live_view.get("state") in ("starting", "running"):
            self.state.set_live_view(dict(self.state.live_view, state="stopped"))

    async def wait_stopped(self, frames_max=300):
        """After stop(): the loop has ended and its sensor prim is gone (before the vehicle or stage changes)."""
        for _ in range(frames_max):
            if self._task is None:
                return
            await wait_frames(1)

    async def _run(self, sensor_id):
        import contextlib
        import time as _t
        st = self.state
        s = st.rig.sensor(sensor_id)
        self._stop = False
        self.last_image = None
        st.set_live_view(dict(sensor_id=sensor_id, state="starting"))
        phase = self.watchdog.phase(f"live view {sensor_id}: start", 45) if self.watchdog else contextlib.nullcontext()
        t0 = _t.time()
        try:
            with self.rtx.simulation_exceptions():
                if s.type == "camera":
                    await self._camera_loop(s, phase, t0)
                else:
                    await self._lidar_loop(s, phase, t0)
        except Exception as e:                              # noqa: BLE001
            st.set_live_view(dict(sensor_id=sensor_id, state="failed", error=str(e)))
        finally:
            self._task = None

    async def _camera_loop(self, s, phase, t0):
        import omni.kit.app
        import time as _t
        omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("omni.replicator.core", True)
        import omni.replicator.core as rep
        plan = self.rtx.camera_plan(s)                          # the runtime's camera (camera_build), as recorded
        w, h = plan["width"], plan["height"]
        path = f"{self.rtx.mount_prim(s.mount)}/{s.id}_studio_live"
        self.rtx._remove(path)
        with phase:
            self.rtx.author_camera(s, path, plan)
            await wait_frames(2)
            with SessionEdit(self.rtx.stage), replicator_into_edit_target():   # its render product (Q14)
                rp = rep.create.render_product(path, (int(w), int(h)))
            ann = rep.AnnotatorRegistry.get_annotator("rgb"); ann.attach([rp])
        n, first = 0, None
        play = timeline_playing()
        play.__enter__()
        try:
            while not self._stop:
                await wait_frames(3)
                a = _np(ann.get_data())
                if a is not None and a.size and a.ndim == 3 and float(a[..., :3].mean()) > 2.0:
                    n += 1
                    first = first or round(_t.time() - t0, 2)
                    self._show(a[..., :3].astype(np.uint8).copy())
                    if n == 1 or n % 10 == 0:
                        self.state.set_live_view(dict(sensor_id=s.id, state="running",
                                                      summary=f"{w}x{h} camera, first frame {first} s, {n} frames"))
        finally:
            play.__exit__(None, None, None)
            try:
                ann.detach([rp]); rp.destroy()
            except Exception:                               # noqa: BLE001
                pass
            await wait_frames(2)
            self.rtx._remove(path)

    async def _lidar_loop(self, s, phase, t0):
        import omni.kit.app
        import omni.timeline
        import time as _t
        omni.kit.app.get_app().get_extension_manager().set_extension_enabled_immediate("isaacsim.sensors.experimental.rtx", True)
        import isaacsim.sensors.experimental.rtx as xr
        from pxr import Gf, UsdGeom
        prof = self.rtx.profiles.get(s.profile["source"], s.type, s.profile["name"])
        path = f"{self.rtx.mount_prim(s.mount)}/{s.id}_studio_live"
        if prof is not None and prof.raw.get("asset"):         # offline cache only: missing -> clear error, no download
            from mybots_runtime import asset_cache
            asset_cache.require(prof.raw["asset"], self.rtx.profiles.isaac_version, what="live view " + s.id)
        self.rtx._remove(path)
        kw = dict(config=s.profile["name"], aux_output_level="EXTRA")
        if prof is not None and prof.raw.get("variant"):
            kw.update(config=prof.raw.get("config"), variant=prof.raw["variant"])
        with phase:
            with SessionEdit(self.rtx.stage):
                lid = xr.Lidar.create(path, **kw)
                from mybots_runtime.sensors import lidar_prim         # round-5h fix (as the runtime)
                lidar_prim.configure(self.rtx.stage, path, "EXTRA", accumulate=True)
                lidar_prim.place(self.rtx.stage, path, *frames.mount_local_pose(s))
                lidar_prim.hide_own_body(self.rtx.stage, path, s.profile, self.rtx.profiles.isaac_version)   # as the runtime
            with SessionEdit(self.rtx.stage), replicator_into_edit_target():   # render product and variables (Q14)
                sensor = xr.LidarSensor(lid, annotators=["generic-model-output"])
        play = timeline_playing()
        play.__enter__()
        scans, first = 0, None
        try:
            while not self._stop:
                await wait_frames(1)
                data, _ = sensor.get_data("generic-model-output")
                if data is None:
                    continue
                gm = xr.parse_generic_model_output_data(data)
                n = int(getattr(gm, "numElements", 0) or 0)
                if n and gm.scanComplete:
                    scans += 1
                    first = first or round(_t.time() - t0, 2)
                    pts = lidar_spherical_to_xyz(np.array(gm.x, copy=True)[:n], np.array(gm.y, copy=True)[:n], np.array(gm.z, copy=True)[:n])
                    self._show(topdown_image(pts))
                    if scans == 1 or scans % 10 == 0:
                        self.state.set_live_view(dict(sensor_id=s.id, state="running",
                                                      summary=f"top-down (rings every 2/5/10 m), {n:,} points, first scan {first} s, {scans} scans"))
                gm = data = None
        finally:
            play.__exit__(None, None, None)
            sensor = lid = None                              # released BEFORE any other sensor (M6 rule)
            await wait_frames(2)
            self.rtx._remove(path)
