"""Smooth, interruptible viewport camera moves (docs/ui/UI_REDESIGN_PROTOTYPE.md section 4): selecting a mount, a view
button or F moves the camera over 250 ms (ease-out, ``core/ui_state.CameraMove``); with animations off it jumps.

- omni.ui has no animation engine (nothing in
  ``/opt/IsaacSim/extscache/omni.ui-3.3.1+00c488ae.lx64.r.cp312/omni/ui/_ui.pyi``), so the app update stream drives
  the move (``omni.kit.app.get_app().get_update_event_stream()``, ``/opt/IsaacSim/kit/kernel/py/omni/kit/app/_app.pyi:165``),
  subscribed only while a move runs.
- Each tick writes the camera through ``scene_setup.frame_camera`` (the Studio's session-layer write: the transform
  and ``omni:kit:centerOfInterest``, both inside ``SessionEdit`` since the review fix of 2026-12-17; before, the centre
  of interest went to the stage's current edit target). NVIDIA's
  ``ViewportCameraState.set_position_world`` is not used per frame: each call is an undoable command
  (``omni.kit.viewport.utility-2.1.0+00c488ae/omni/kit/viewport/utility/camera_state.py:132,143``).
- **Interrupt:** while a move runs, the keyboard and the mouse are watched (``carb.input``
  ``subscribe_to_keyboard_events`` / ``subscribe_to_mouse_events``, ``/opt/IsaacSim/kit/kernel/py/carb/input.pyi:513-517``;
  the Studio already reads the keyboard this way, ``S/drive_view.py``). Any key press, mouse button press or wheel
  stops the move where it is (``core/ui_state.CANCEL_INPUTS``); plain mouse movement does not. The events are never
  consumed (the callbacks return True), so the click or key still does what it does.
"""
from __future__ import annotations

from typing import Callable, Optional, Tuple

from ..core.ui_state import CameraMove
from . import theme

Vec = Tuple[float, float, float]
MAX_DT = 0.1


def read_camera(stage) -> Optional[Tuple[Vec, Vec, float]]:
    """(eye, target, horizontal FOV in degrees) of the active viewport camera, or None. The target is the camera's
    centre of interest (``omni:kit:centerOfInterest``, which ``frame_camera`` writes); without it, 5 m ahead."""
    try:
        from omni.kit.viewport.utility import get_active_viewport
        from pxr import Gf, Usd, UsdGeom
        vp = get_active_viewport()
        cam = stage.GetPrimAtPath(vp.camera_path)
        if not cam:
            return None
        m = UsdGeom.Xformable(cam).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        eye = m.ExtractTranslation()
        coi = cam.GetAttribute("omni:kit:centerOfInterest")
        local = coi.Get() if coi and coi.HasAuthoredValue() else Gf.Vec3d(0, 0, -5)
        tgt = m.Transform(Gf.Vec3d(*local))
        hfov = float(UsdGeom.Camera(cam).GetCamera().GetFieldOfView(Gf.Camera.FOVHorizontal))
        return (tuple(eye), tuple(tgt), hfov)
    except Exception:                                       # noqa: BLE001  (no camera yet: the caller jumps)
        return None


class CameraMover:
    def __init__(self, get_stage: Callable, animations: Callable[[], bool], log: Callable[[str], None] = lambda m: None,
                 write: Optional[Callable] = None):
        self._stage, self._animations, self._log = get_stage, animations, log
        self._write = write
        self.move: Optional[CameraMove] = None
        self._upd = None
        self._inputs = []                                   # (input, device, sub id, kind)
        self._gen = 0                                       # a deferred stop of an old move never stops a new one

    @property
    def moving(self) -> bool:
        return self.move is not None and not self.move.done

    def _apply(self, eye, target):
        if self._write is not None:
            self._write(eye, target)
            return
        from ..scene_setup import frame_camera
        frame_camera(self._stage(), eye, target)

    def move_to(self, eye: Vec, target: Vec, why: str = ""):
        """Start a move to (eye, target); a move already running is replaced from where it is."""
        stage = self._stage()
        if stage is None:
            return
        cur = read_camera(stage)
        self.stop()
        self._gen += 1
        if cur is None:
            self._apply(eye, target)
            return
        self.move = CameraMove(cur[0], cur[1], eye, target, theme.MOTION["slow"], enabled=bool(self._animations()))
        if self.move.done:                                  # animations off: jump
            self._apply(*self.move.pose)
            self.move = None
            return
        self._subscribe()
        if why:
            self._log(f"[mybots.studio] camera move: {why}")

    def cancel(self, reason: str = "cancelled"):
        if self.moving:
            self.move.cancel()
            self._log(f"[mybots.studio] camera move stopped ({reason})")
        self.stop()

    def stop(self):
        self._upd = None
        self._unsubscribe_inputs()
        self.move = None

    # ---- update stream
    def _subscribe(self):
        import omni.kit.app
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._upd = stream.create_subscription_to_pop(self._tick, name="mybots.studio.camera_move")
        self._subscribe_inputs()

    def _tick(self, e):
        mv = self.move
        if mv is None or mv.done:
            self._finish()
            return
        try:
            dt = float(e.payload["dt"])
        except Exception:                                   # noqa: BLE001
            dt = 1.0 / 60.0
        eye, tgt = mv.step(min(MAX_DT, max(0.0, dt)))
        try:
            self._apply(eye, tgt)
        except Exception as ex:                             # noqa: BLE001  (a view aid must not stop the Studio)
            self._log(f"[mybots.studio] camera move failed: {ex}")
            mv.cancel()
        if mv.done:
            self._finish()

    def _finish(self):
        self.move = None
        self._stop_later()

    def _stop_later(self):
        """Drop the subscriptions one frame later (not inside their own callback), unless a new move started."""
        from ..views import defer
        gen = self._gen
        defer(lambda: self.stop() if gen == self._gen and self.move is None else None)

    # ---- any key, mouse button or wheel stops the move
    def _subscribe_inputs(self):
        if self._inputs:
            return
        try:
            import carb.input
            import omni.appwindow
            aw = omni.appwindow.get_default_app_window()
            inp = carb.input.acquire_input_interface()
            kb, mouse = aw.get_keyboard(), aw.get_mouse()
            self._inputs.append((inp, kb, inp.subscribe_to_keyboard_events(kb, self._on_input), "keyboard"))
            self._inputs.append((inp, mouse, inp.subscribe_to_mouse_events(mouse, self._on_input), "mouse"))
        except Exception as e:                              # noqa: BLE001  (the move still ends by itself in 250 ms)
            self._log(f"[mybots.studio] camera move: input watch unavailable ({e})")

    def _on_input(self, e, *_):
        mv = self.move
        if mv is not None and mv.on_input(str(e.type).split(".")[-1]):
            self._log("[mybots.studio] camera move stopped by user input")
            self.move = None
            self._stop_later()
        return True                                          # never consume the event

    def _unsubscribe_inputs(self):
        for inp, dev, sub, kind in self._inputs:
            try:
                if kind == "keyboard":
                    inp.unsubscribe_to_keyboard_events(dev, sub)
                else:
                    inp.unsubscribe_to_mouse_events(dev, sub)
            except Exception:                               # noqa: BLE001
                pass
        self._inputs = []

    def destroy(self):
        self.stop()
