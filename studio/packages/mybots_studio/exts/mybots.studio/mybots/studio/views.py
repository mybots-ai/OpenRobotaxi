"""Studio panels (omni.ui): the left panel, the right panel (Inspector) and the status strip, drawn by the screens of
S/ui/ (top bar, mount table, sensor settings, the screens of ui/*_screen.py). All of them render from AppState and
send commands to it; rebuilds are deferred to the next frame (never inside the click that caused them: the old
Studio's Container::clear-in-a-click bug). The classic (v0.1) drawing of these panels was removed with the classic UI
(audit item 17, owner 2026-12-27)."""
from __future__ import annotations

import omni.kit.app
import omni.kit.async_engine
import omni.ui as ui

from .core import vehicle_words as VW                     # brand pass part B (V2-V17), as ui/vehicle_screen.py


def defer(fn):
    async def _run():
        await omni.kit.app.get_app().next_update_async()
        fn()
    omni.kit.async_engine.run_coroutine(_run())


# ---------------------------------------------------------------------------------------------- timing
def timing_lines(st):
    """Any-rate timing shown before a run (owner 2026-11-26): grid, physics rate P, estimated RTF (measured benchmark),
    and each off-grid sensor's offset bound."""
    dev = bool(getattr(st, "developer", False))              # brand pass B2 (D36-D38): plain words; raw in Developer mode
    try:
        t = st.timing()
    except Exception as e:                                   # noqa: BLE001
        return [("Timing: not available" + (f" ({e})" if dev else ""), "warn")]
    rtf = (f"expected speed about {t['est_rtf']:.2f}x real time (measured)" if t["est_rtf"] else
           "expected speed: not measured for this sensor timing")
    out = [(f"Timing: sensors captured on a {t['grid_hz']} Hz grid, physics at {t['physics_hz']} Hz; {rtf}", "dim")]
    if dev:
        out.append((f"Timing (raw): render grid {t['grid_hz']} Hz, physics {t['physics_hz']} Hz, est. RTF {t['est_rtf']}", "dim"))
    for sid, off in t["off_grid"].items():
        out.append((f"{sid}: its rate does not fit the {t['grid_hz']} Hz capture grid; each frame is taken at the nearest "
                    f"step (up to {off / 1e6:.2f} ms off; recorded per frame)", "warn"))
    return out


# ---------------------------------------------------------------------------------------------- left panel
class LeftPanel:
    """Vehicle / Rig: the rigs. Sensors / Coverage: the mount table (ui/mount_table.py). Drive / Calibration: the rig to
    be driven. Recordings: the run list (ui/recordings_screen.py)."""

    def __init__(self, window, state, on_open_rig):
        self.win, self.state, self.on_open_rig = window, state, on_open_rig
        self.pending_open, self.open_message = None, None   # last fixes 2026-12-25 (C1): the unsaved-changes question
        state.subscribe(self._forget_open_question)          # review fix M1: a save or another open ends the question
        state.subscribe(lambda e: defer(self.build) if e.kind in ("step", "selection", "rig", "rec") or
                        (e.kind == "run" and (e.detail.get("info") or {}).get("state") in ("finished", "failed")) else None)
        self.build()

    def build(self):
        self.win.frame.clear()
        if self.state.step == "Recordings" and getattr(self, "recordings_view", None) is not None:
            with self.win.frame:
                self.recordings_view.build_list()
            return
        if self.state.step in ("Sensors", "Coverage") and getattr(self, "mount_table", None) is not None:
            self.mount_table.frame = self.win.frame         # redesigned UI: the mount table (S/ui/mount_table.py)
            self.mount_table.panel_scroll = getattr(self.win, "scroll", None)   # point-2 find 13: shows the selected row
            with self.win.frame:
                self.mount_table.build()
            return
        with self.win.frame:
            with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF):
                if self.state.step in ("Vehicle", "Rig"):
                    self._rigs()
                elif self.state.step in ("Drive", "Calibration"):
                    self._rig_summary()

    def _rigs(self):
        from .ui import vehicle_screen
        return vehicle_screen.rigs(self)

    # ------------------------------------------------------------------ C1: unsaved changes before another rig opens
    def ask_open(self, path):
        """Last fixes 2026-12-25 (C1): a Rigs list click (on the open rig's own row too: its saved file again; the
        Open rig button that did only that is removed, bug 22, 2026-12-26). With unsaved changes the panel asks first
        (Save / Don't save / Cancel); otherwise the rig opens as before."""
        if self.state.dirty:
            self.pending_open, self.open_message = path, None
            defer(self.build)
            return
        if self.pending_open is not None:                   # review fix M1: no stale question next to a clean rig
            self._close_open_question()
            defer(self.build)
        self.on_open_rig(path)

    def _forget_open_question(self, e):
        """Review fix M1 (2026-12-25): the question belongs to the unsaved changes it was asked about. When the rig is
        saved (the Rig screen's Save or Save as, Drive's "Save and start") or another rig is opened, it is cleared."""
        if e.kind == "rig" and e.detail.get("action") in ("save", "open") and self.pending_open is not None:
            self._close_open_question()
            defer(self.build)

    def _close_open_question(self):
        """D6 (fix round 2026-12-25): the question window closes with the question (ui/question.py)."""
        from .ui.question import QUESTION
        QUESTION.hide("open")
        self.pending_open, self.open_message = None, None

    def open_save(self):
        """Save: the open rig is saved exactly as the Rig screen's Save does (AppState.save), then the asked rig opens.
        A failed save opens nothing and says why. An example rig (owner, message 8, R-A5): the Save as window opens in
        place of the save, the asked rig opens after it saved; its Cancel opens nothing (ui/question.example_save_as)."""
        p = self.pending_open
        if p is None:
            return
        from .ui.question import example_save_as
        if example_save_as(self.state, lambda: (self.on_open_rig(p), defer(self.build))):
            self._close_open_question()
            defer(self.build)
            return
        try:
            self.state.save()
        except Exception as e:                              # noqa: BLE001
            from .core.rig_words import not_saved_text
            self.open_message = not_saved_text(e, VW.developer(self.state))
            defer(self.build)
            return
        self._close_open_question()
        self.on_open_rig(p)
        defer(self.build)

    def open_discard(self):
        """Don't save: the asked rig opens; the unsaved changes are dropped (the rig file is not written). D6: only the
        changes the question was asked about: any later change has already ended the question (ui/question.py)."""
        p = self.pending_open
        self._close_open_question()
        if p is not None:
            self.on_open_rig(p)
        defer(self.build)

    def open_cancel(self):
        """Cancel (and Esc): the open rig stays, with its changes."""
        self._close_open_question()
        defer(self.build)

    def _rig_summary(self):
        """Drive step, left panel: the rig that will be driven (edit it on the Rig screen)."""
        from .ui import vehicle_screen
        return vehicle_screen.rig_summary(self, timing_lines)

    def _repo(self):
        from .core.paths import repo_root
        return repo_root()

    def _rig_files(self):
        r = self._repo()
        return sorted((r / "workspace" / "rigs").glob("*.rig.json")) + sorted((r / "rigs" / "examples").glob("*.rig.json"))     # rigs/gates and rigs/internal: test rigs, not shown


# ---------------------------------------------------------------------------------------------- inspector
class Inspector:
    def __init__(self, window, state, on_rtx):
        self.win, self.state, self.on_rtx = window, state, on_rtx
        state.subscribe(self._on_event)
        self.build()

    def _on_event(self, e):
        if e.kind in ("selection", "rig", "step", "rtx", "display", "live", "place", "run", "calibration", "cal_run",
                      "start_check") or \
                (e.kind == "rec" and not e.detail.get("scrub")):
            defer(self.build)
        elif (e.kind == "run_tick" and self.state.step == "Drive") or (e.kind == "cal_tick" and self.state.step == "Calibration"):
            self._tick_build()

    def _tick_build(self):
        if getattr(self, "_tick_pending", False):
            return
        self._tick_pending = True

        def run():
            self._tick_pending = False
            self.build()
        defer(run)

    def build(self):
        st = self.state
        self.win.frame.clear()
        if st.step == "Coverage" and getattr(self, "coverage_panel", None) is not None:
            with self.win.frame:
                self.coverage_panel.build()
            return
        if st.step == "Rig" and getattr(self, "rig_view", None) is not None:
            with self.win.frame:
                self.rig_view.build()
            return
        if st.step == "Drive" and getattr(self, "drive_view", None) is not None:
            with self.win.frame:
                self.drive_view.build_panel()
            return
        if st.step == "Recordings" and getattr(self, "recordings_view", None) is not None:
            with self.win.frame:
                self.recordings_view.build_details()
            return
        if st.step == "Sensors" and getattr(self, "sensor_settings", None) is not None:
            with self.win.frame:                             # redesigned UI: the settings panel (S/ui/sensor_settings.py)
                self.sensor_settings.build()
            return
        if st.step == "Calibration" and getattr(self, "calibration_view", None) is not None:
            with self.win.frame:
                self.calibration_view.build_panel()
            return
        from .ui import vehicle_screen
        from .ui import widgets as _W
        with self.win.frame:
            margin = _W.page_right_margin()                  # UI pass step B (3.7): the right margin of every page
            with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF), margin:
                with ui.VStack(spacing=8, height=0):
                    if st.step == "Vehicle":
                        vehicle_screen.vehicle_facts(st)
                        return
                    vehicle_screen.placeholder(st)


# ---------------------------------------------------------------------------------------------- status bar
class StatusBar:
    def __init__(self, window, state, log_store=None, on_log=None):
        self.win, self.state = window, state
        try:                                                 # UI pass 2026-12-25 (3.4): flush against the window edge
            window.padding_x = window.padding_y = 0
        except Exception:                                    # noqa: BLE001  (a window kind without padding: Kit's default)
            pass
        self.log_store, self.on_log = log_store, on_log
        self.runtime = "idle"
        self._pending = False
        state.subscribe(lambda e: defer(self.build) if e.kind in ("rig", "rtx", "selection", "live", "gpu_mem", "run",
                                                                  "cal_run") or (e.kind == "display" and "developer" in (e.detail or ""))
                        else None)   # B4: the runtime line follows the run; B2: Developer mode shows the details
        if log_store is not None:
            log_store.listeners.append(self._log_changed)
        self.build()

    def _log_changed(self):
        if self._pending:
            return
        self._pending = True

        def run():
            self._pending = False
            self.build()
        defer(run)

    def build(self):
        self.win.frame.clear()
        from .ui import vehicle_screen
        with self.win.frame:
            vehicle_screen.status_strip(self)
