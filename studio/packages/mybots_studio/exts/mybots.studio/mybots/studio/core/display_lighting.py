"""Display lighting (studio lights for clean reflections on the car) and its single guard.

The display lighting is DISPLAY ONLY: two soft rect lights authored in the stage's SESSION layer under
``/MyBots_DisplayLight`` (never saved, so it cannot reach a run or calibration process, which are separate processes:
``S/drive_view.py`` runs ``mybots_runtime.cli_run`` with ``subprocess.Popen``). NVIDIA's viewport lighting menu is not
used, because it hides the stage's own lights (omni.kit.viewport.menubar.lighting-107.3.2/.../actions.py:194-240).
The pinned garage lighting is never changed.

THE GUARD: ``DisplayLighting.guard_off(reason)`` (or the keyed ``hold_while``) switches the lighting OFF before any
work that produces sensor data in the Studio process or starts a recording run, and keeps it off until the last hold is
released; then the user's wish is restored. While a hold is active ``set_enabled(True)`` is refused (the wish is kept).
Every switch is logged: ``[display-lighting] OFF for <reason> (was on|was off)`` and
``[display-lighting] restored ON|OFF after <reason>``.

Paths that take a hold (docs/ui/UI_REDESIGN_PROTOTYPE.md section 7; checked by tests/unit/test_ui_display_lighting.py):
run start (every Run / Preview / Re-run and the Kit scripts: ``extension.release_for_run``, released in
``restore_after_run``), Show RTX output (``extension._rtx``), the Coverage live view (``extension._sync_display_lighting``
on the "live" event that LiveView emits before it creates its sensor), and - underneath all of them - EVERY in-process
sensor capture: ``ext.rtx`` is a ``GuardedRtx`` (below), so ``ext.rtx.capture(...)`` and the live view's
``ext.rtx.simulation_exceptions()`` (entered before its sensor is created) hold the lighting OFF for as long as the
sensor exists, also when a Kit script (gate G2 tools/gates/studio_lidar_smoke.py, tests/studio/test_helpers_invisible.py)
calls ``ext.rtx.capture`` directly with the user's remembered ON. Future calibration or judged-run screens must take a
hold with ``guard_off("calibration")`` / ``guard_off("judged run")`` before they start anything.

Pure logic plus pxr authoring (usd-core): unit-tested offline on an in-memory stage.
"""
from __future__ import annotations

import contextlib
import math
from typing import Callable, Dict, List, Optional, Sequence

RIG_PRIM = "/MyBots_DisplayLight"
LOG_PREFIX = "[display-lighting]"


class Hold:
    def __init__(self, owner: "DisplayLighting", reason: str):
        self._owner, self.reason, self.released = owner, reason, False

    def release(self):
        if not self.released:
            self.released = True
            self._owner._release(self)


class DisplayLighting:
    """State machine of the display lighting. ``author(on)`` puts the lights on the stage or removes them; ``log``
    receives one line per switch."""

    LOG_KEEP = 500                                 # log_lines kept (newest)

    def __init__(self, author: Callable[[bool], None], log: Callable[[str], None],
                 log_error: Optional[Callable[[str], None]] = None, wish: bool = False,
                 probe: Optional[Callable[[], bool]] = None):
        self._author = author
        self._log_out, self._log_error_out = log, (log_error or log)
        self._probe = probe                        # () -> bool: is the rig on the stage now (``is_authored``)
        self.log_lines: List[str] = []             # every line this guard logged (newest last; Kit proof scripts)
        self.wish = bool(wish)                     # what the user asked for (remembered in the prefs file)
        self.applied = False                       # what is authored on the stage now
        self.listeners: List[Callable[[], None]] = []   # called after every switch (the top bar label)
        self._holds: List[Hold] = []
        self._keyed: Dict[str, Hold] = {}
        if self.wish:
            self._apply(True)

    def _log(self, msg: str):
        self.log_lines.append(msg)
        del self.log_lines[:-self.LOG_KEEP]
        self._log_out(msg)

    def _log_error(self, msg: str):
        self.log_lines.append(msg)
        del self.log_lines[:-self.LOG_KEEP]
        self._log_error_out(msg)

    # ---------------------------------------------------------------- queries
    def authored(self) -> bool:
        """What is on the stage now, read from the stage (``probe``); without a probe, what was last authored."""
        return bool(self._probe()) if self._probe is not None else self.applied

    @property
    def held(self) -> bool:
        return bool(self._holds)

    @property
    def reasons(self) -> tuple:
        return tuple(h.reason for h in self._holds)

    @property
    def is_on(self) -> bool:
        return self.applied

    def status_text(self) -> str:
        """The switch's label: what is on the stage NOW (``authored()``, read from the stage when a probe is given),
        not the last request. Fix round 2026-12-19 (defect 4): the top bar read "Display light OFF" while the rig was
        authored, because it was only rebuilt by its own click (see ``listeners``)."""
        on = self.authored()
        if self.held:
            return f"OFF ({', '.join(dict.fromkeys(self.reasons))})" if not on else "ON (held: switch-off pending)"
        return "ON" if on else "OFF"

    # ---------------------------------------------------------------- user switch
    def set_enabled(self, on: bool) -> bool:
        """The user's toggle. Returns True if the lighting is now as asked. While held, ON is remembered but refused."""
        self.wish = bool(on)
        if self.held and self.wish:
            self._log(f"{LOG_PREFIX} ON refused while held for: {', '.join(dict.fromkeys(self.reasons))} (switched on when they end)")
            return False
        self._apply(self.wish)
        self._log(f"{LOG_PREFIX} {'ON' if self.wish else 'OFF'} (user)")
        return True

    def refresh(self):
        """Re-author the lights where they are on (e.g. the car moved)."""
        if self.applied and not self.held:
            self._apply(True)

    # ---------------------------------------------------------------- the guard
    def guard_off(self, reason: str) -> Hold:
        """Switch the display lighting OFF now and keep it off until the returned hold is released. The hold is taken
        BEFORE the stage is touched: if removing the lights fails, the error is logged and raised and the hold stays
        (nothing switches the lighting back on until it is released). The raised error carries that hold as
        ``display_lighting_hold``, so the caller can still release it when its work ends (without it the hold would
        stay until the Studio restarts and ON would be refused from then on)."""
        h = self._take(reason)
        try:
            self._off(h)
        except Exception as e:                     # noqa: BLE001  (logged in _off)
            e.display_lighting_hold = h
            raise
        return h

    def hold_while(self, key: str, active: bool, reason: Optional[str] = None) -> Optional[Hold]:
        """Keyed hold for a condition that is polled (live view running, RTX output shown, run in progress): taken
        once when `active` becomes true, released when it becomes false. Idempotent both ways."""
        h = self._keyed.get(key)
        if active:
            if h is None:
                h = self._keyed[key] = self._take(reason or key)
                self._off(h)                       # raises after logging; the key stays held
            return h
        if h is not None:
            h.release()
        return None

    @contextlib.contextmanager
    def holding(self, reason: str):
        """``with lighting.holding("RTX capture x"):`` the lighting is OFF for the body and restored after it (unless
        other holds remain). If it cannot be switched off, the error is logged and raised before the body runs (no
        sensor is created) and the hold is released again (nothing was done under it)."""
        h = self._take(reason)
        try:
            self._off(h)
            yield h
        finally:
            h.release()

    def author_for_test(self, on: bool):
        """TEST ONLY (tests/studio/ui_proof_display_lighting.py, negative control): author the rig ON / OFF with NO
        guard and without changing the user's wish. Logged. Never called by the Studio."""
        self._log(f"{LOG_PREFIX} TEST ONLY: authored {'ON' if on else 'OFF'} without the guard")
        self._apply(bool(on))

    def _take(self, reason: str) -> Hold:
        h = Hold(self, reason)
        self._log(f"{LOG_PREFIX} OFF for {reason} (was {'on' if self.applied else 'off'})")
        self._holds.append(h)
        return h

    def _off(self, h: Hold):
        try:
            self._apply(False)                     # always (idempotent): also removes a stray rig
        except Exception as e:                     # noqa: BLE001
            self._log_error(f"{LOG_PREFIX} could not switch OFF for {h.reason}: {type(e).__name__}: {e}")
            raise

    def _release(self, hold: Hold):
        if hold in self._holds:
            self._holds.remove(hold)
        for k, v in list(self._keyed.items()):
            if v is hold:
                del self._keyed[k]
        if self._holds:
            return
        try:
            self._apply(self.wish)
        except Exception as e:                     # noqa: BLE001  (display only: never blocks the Studio)
            self._log_error(f"{LOG_PREFIX} could not restore after {hold.reason}: {type(e).__name__}: {e}")
            return
        self._log(f"{LOG_PREFIX} restored {'ON' if self.wish else 'OFF'} after {hold.reason}")

    def _apply(self, on: bool):
        try:
            self._author(bool(on))
            self.applied = bool(on)
        finally:
            self._notify()

    def _notify(self):
        """Tell the listeners (the top bar) after every switch, from any caller (user, guard, start-up, Kit scripts).
        A failing listener never stops the guard."""
        for fn in list(self.listeners):
            try:
                fn()
            except Exception as e:                 # noqa: BLE001  (display only)
                self._log_error_out(f"{LOG_PREFIX} listener failed: {type(e).__name__}: {e}")


class GuardedRtx:
    """``ext.rtx``: the Studio's ``RtxOutput`` (S/rtx_output.py, not changed) with the guard INSIDE the capture
    primitive. ``capture()`` holds the lighting OFF for the whole capture, and ``simulation_exceptions()`` - which
    ``LiveView._run`` enters before it creates its sensor - holds it for the whole live view. So no in-process sensor
    can render with the display lights, whoever calls it: the Studio's own buttons, or a Kit script run with
    ``./run_studio.sh --exec`` (gate G2, tests/studio/*) while the user's prefs file remembers ON. Every other attribute
    is the wrapped object's. ``inner`` is the unguarded object (the proof script's negative control only)."""

    def __init__(self, rtx, lighting: Optional[DisplayLighting]):
        self.inner, self.lighting = rtx, lighting

    def __getattr__(self, name):
        return getattr(self.inner, name)

    def _hold(self, reason: str):
        return self.lighting.holding(reason) if self.lighting is not None else contextlib.nullcontext()

    async def capture(self, sensor, *args, **kwargs):
        with self._hold(f"RTX capture {getattr(sensor, 'id', '?')}"):
            return await self.inner.capture(sensor, *args, **kwargs)

    @contextlib.contextmanager
    def simulation_exceptions(self):
        with self._hold("live view sensor"):
            with self.inner.simulation_exceptions():
                yield


# ================================================================================================== USD authoring
# Two soft rect lights left-front and right-front of the car, aimed at its centre (display only; not sensor data).
#
# Intensity (fix round 2026-12-19, defect 4; a UI change, the P5 / P6 bound is unchanged): at 1500 the proof's
# negative control (light authored WITHOUT the guard -> the camera must differ beyond P5's camera tolerance,
# helper_check.CAM_MEAN_ABS_MAX 3.0 / CAM_SHARE_OVER_10_MAX 0.05) did not fire: ON vs OFF mean_abs 2.6016 / 2.5456 /
# 2.4702 and share_over_10 0.02435 / 0.02049 / 0.02638 against a baseline (OFF vs OFF) of 1.3839 / 1.3155 / 1.2944
# (out_2026-12-17/lighting_static/results.json, in_process.static_runs[0..2]). Estimate from those captures (the
# ON - OFF difference box-filtered 9x9 as the light's share, scaled, plus the run's own OFF vs OFF noise): x2 gives
# mean_abs 4.76-4.99 / share 0.115-0.144, x4 gives mean_abs 9.07-9.55 / share 0.336-0.375. 6000 (x4) is chosen so the
# estimate is 3x the mean_abs bound and 6.7x the share bound. The estimate assumes the picture responds linearly to
# the light (no auto exposure, no tone-map saturation): NOT CONFIRMED until the Kit run of the static proof.
LIGHT_INTENSITY = 6000.0
LIGHTS = (
    dict(name="KeyLeft", offset=(2.5, 3.0, 2.6), size=(2.0, 1.0), intensity=LIGHT_INTENSITY),
    dict(name="KeyRight", offset=(2.5, -3.0, 2.6), size=(2.0, 1.0), intensity=LIGHT_INTENSITY),
)
AIM = (0.6, 0.0, 0.6)                              # aim point in the car frame (m)


def _to_world(p, xyz, yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return (xyz[0] + c * p[0] - s * p[1], xyz[1] + s * p[0] + c * p[1], xyz[2] + p[2])


def author_display_light(stage, on: bool, veh_xyz: Sequence[float] = (0.0, 0.0, 0.0), veh_yaw_deg: float = 0.0):
    """ON: (re)author the rig in the session layer around the car. OFF: remove it from the session layer (a no-op when
    it is absent or there is no stage). Only the session layer is written."""
    if stage is None:
        return
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux
    session = stage.GetSessionLayer()
    with Usd.EditContext(stage, session):
        if session.GetPrimAtPath(RIG_PRIM):
            stage.RemovePrim(RIG_PRIM)
        if not on:
            return
        root = UsdGeom.Xform.Define(stage, RIG_PRIM)
        root.GetPrim().SetCustomDataByKey("mybots:display_only", True)
        aim = Gf.Vec3d(*_to_world(AIM, veh_xyz, veh_yaw_deg))
        for spec in LIGHTS:
            light = UsdLux.RectLight.Define(stage, Sdf.Path(RIG_PRIM).AppendChild(spec["name"]))
            light.CreateWidthAttr(spec["size"][0])
            light.CreateHeightAttr(spec["size"][1])
            light.CreateIntensityAttr(spec["intensity"])
            light.CreateNormalizeAttr(True)
            eye = Gf.Vec3d(*_to_world(spec["offset"], veh_xyz, veh_yaw_deg))
            x = UsdGeom.Xformable(light)
            x.ClearXformOpOrder()                  # a rect light emits along its -Z, like a camera looks
            x.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(eye, aim, Gf.Vec3d(0, 0, 1)).GetInverse())


def is_authored(stage) -> bool:
    """True if the display-light rig is on the stage (in its session layer)."""
    if stage is None:
        return False
    return bool(stage.GetSessionLayer().GetPrimAtPath(RIG_PRIM))
