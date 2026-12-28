"""The Kit driver of the UI tweens (core/ui_state.Animator). omni.ui has no animation engine (nothing in
``/opt/IsaacSim/extscache/omni.ui-3.3.1+00c488ae.lx64.r.cp312/omni/ui/_ui.pyi``), so the app update stream drives
the tweens: one subscription while something runs, dropped when the animator is idle
(``omni.kit.app.get_app().get_update_event_stream()``, ``/opt/IsaacSim/kit/kernel/py/omni/kit/app/_app.pyi:165``;
the Studio already uses it, ``S/drive_view.py:274``). ``dt`` is ``e.payload["dt"]``
(``omni.kit.profiler.window-2.5.1+00c488ae/omni/kit/profiler/window/profiler.py:1715``).

Starting a tween on a key interrupts the one running there. With animations off (the user's setting, remembered in
the prefs file) every tween ends at once.
"""
from __future__ import annotations

from typing import Callable, Optional

from ..core.ui_state import Animator, Tween

MAX_DT = 0.1                                  # a stalled frame does not jump an animation to its end


class AnimDriver:
    def __init__(self, enabled: Callable[[], bool]):
        self.animator = Animator()
        self._enabled = enabled
        self._sub = None

    @property
    def busy(self) -> bool:
        return not self.animator.idle

    def run(self, key: str, start, end, duration: float, apply: Callable, done: Optional[Callable] = None) -> Tween:
        """Animate `key` from `start` to `end` (seconds clamped to 100-250 ms); `apply(value)` each frame, `done()` once
        at the end (also when animations are off, at once)."""
        tw = Tween(start, end, duration, enabled=bool(self._enabled()))

        def _apply(v, _tw=tw):
            apply(v)
            if _tw.done and done is not None and not _tw.cancelled:
                done()
        self.animator.start(key, tw, _apply)
        self._ensure()
        return tw

    def value(self, key: str):
        """The current value of the tween on `key`, or None (core/ui_state.Animator.value)."""
        return self.animator.value(key)

    def cancel(self, key: str):
        self.animator.cancel(key)

    def _ensure(self):
        if self.animator.idle:
            self._sub = None
            return
        if self._sub is None:
            import omni.kit.app
            stream = omni.kit.app.get_app().get_update_event_stream()
            self._sub = stream.create_subscription_to_pop(self._tick, name="mybots.studio.ui_anim")

    def _tick(self, e):
        try:
            dt = float(e.payload["dt"])
        except Exception:                                   # noqa: BLE001
            dt = 1.0 / 60.0
        self.animator.tick(min(MAX_DT, max(0.0, dt)))
        if self.animator.idle:
            self._sub = None

    def destroy(self):
        self._sub = None
