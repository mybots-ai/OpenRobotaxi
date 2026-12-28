"""The bottom panel (docs/ui/UI_REDESIGN_PROTOTYPE.md section 3.6): an overlay panel under the 3D view with four tabs.

- **Live view** (large): the RTX output of the selected sensor (shown on request from the Sensors settings): the
  real RTX camera frame (the same ``ByteImageProvider`` as the 3D-view inset, ``S/overlay.py:40``), or for a lidar the
  same scan from above (``rtx_output.topdown_image``, ``S/rtx_output.py:237``; the points stay in the 3D view). While
  this tab is open the 3D-view inset is not drawn twice. The Coverage live view stays in the Coverage panel.
- **Side view**: the coverage side view (``coverage_view.SideView`` + ``core/sideview.py``) of the sensors in the
  coverage scope. The Coverage screen keeps its own side view over the 3D view.
- **Problems (n)**: every rig validation error and warning, errors first. Clicking a row selects its sensor's mount
  (on the Sensors screen, or on Coverage when open there) and opens the settings panel; rig-level rows select nothing.
- **Log (n)**: the Studio log (``chrome.LogStore``: warnings and errors of every channel) with a severity and a text
  filter. The floating Log window (``extension.toggle_log``) stays.

Collapsed, the panel keeps its tab bar (with the counts). Style names only (``ui/theme.py``).
"""
from __future__ import annotations

from typing import Callable, Optional

import omni.ui as ui

from ..core import run_words as RW
from ..core import ui_shell as SH
from ..core.shortcuts import FOCUS, track_field
from . import theme
from . import widgets as W

TOPDOWN_SIZE = (640, 360)
LOG_REBUILD_S = 0.25                                  # a flood of log lines rebuilds the tab bar / list at most 4x a second


class BottomPanel:
    def __init__(self, frame, state, layout, log_store, prefs, save_prefs: Callable[[], None], overlay,
                 side_view, last_rtx: Callable[[], Optional[dict]], toggle_log: Callable[[], None]):
        self.frame, self.state, self.layout, self.log_store = frame, state, layout, log_store
        self.prefs, self._save, self.overlay, self.side_view = prefs, save_prefs, overlay, side_view
        self.last_rtx, self.toggle_log = last_rtx, toggle_log
        self.log_level, self.log_query = "all", ""
        self.topdown_provider = ui.ByteImageProvider()
        self._topdown_key = None
        self._pending = set()
        self.controls = {}                                # name -> widget (UI tests)
        self.problem_rows_shown = []                      # the rows of the Problems tab as drawn (UI tests)
        state.subscribe(self._on_event)
        self._log_limit = SH.RateLimit(LOG_REBUILD_S)
        self._log_timer = None
        if log_store is not None:
            log_store.listeners.append(self._log_changed)
        layout.listeners.append(lambda: self.schedule("tabs", "visibility"))
        self._build()

    # ------------------------------------------------------------------ structure (built once)
    def _build(self):
        self.frame.clear()
        with self.frame:
            with ui.VStack():
                self.tabs_frame = ui.Frame(height=SH.TAB_BAR_PX)
                ui.Rectangle(name="divider", height=1)
                with ui.HStack():                         # UI pass step B (3.7): 16 px side margins
                    ui.Spacer(width=theme.SPACE["s4"])
                    self.content = ui.Frame()
                    ui.Spacer(width=theme.SPACE["s4"])
        self.build_tabs()
        self.build_content()
        self._visibility()

    @property
    def tab(self) -> str:
        return self.prefs.bottom_tab

    @property
    def collapsed(self) -> bool:
        return bool(self.prefs.panels["bottom"]["collapsed"])

    def set_tab(self, tab: str):
        """Show a tab (and the panel, if it was collapsed). Also the hook of tests/studio/ui_capture_compare.py."""
        if tab not in SH.TABS:
            raise ValueError(tab)
        self.prefs.bottom_tab = tab
        self._save()
        if self.collapsed:
            self.layout.set_collapsed("bottom", False)
        self.schedule("tabs", "content", "visibility")     # one frame later: the clicked tab button is rebuilt

    def _on_event(self, e):
        k = e.kind
        if k in ("rig", "selection", "step"):
            self.schedule("tabs", "content")
        elif k in ("rtx", "live"):
            self.schedule("tabs", "content")
        elif k == "display" and ("coverage" in e.detail or "side_view" in e.detail or "fov_range" in e.detail):
            self.schedule("content")

    def _log_changed(self):
        """A new log line: the counts in the tab bar and, while the Log tab is open, the list - at most every
        LOG_REBUILD_S (review nit: a warning flood rebuilt up to 300 rows every frame on the UI thread)."""
        if self._log_timer is not None:
            return                                        # a rebuild is already planned
        wait = self._log_limit.wait()
        if wait <= 0.0:
            self._log_limit.mark()
            self.schedule("tabs", "log_list")
            return
        import asyncio
        import omni.kit.async_engine

        async def later():
            await asyncio.sleep(wait)
            self._log_timer = None
            self._log_changed()
        self._log_timer = omni.kit.async_engine.run_coroutine(later())

    def schedule(self, *parts):
        """Rebuild parts one frame later (never inside the click that caused it; S/views.py defer)."""
        new = set(parts) - self._pending
        if not new:
            return
        first = not self._pending
        self._pending |= new
        if not first:
            return
        from ..views import defer

        def run():
            parts, self._pending = self._pending, set()
            if "tabs" in parts:
                self.build_tabs()
            if "content" in parts:
                self.build_content()
            elif "log_list" in parts and self.tab == "log" and not self.collapsed:
                self._build_log_list()
            if "visibility" in parts:
                self._visibility()
                if self.tab == "log" and not self.collapsed and "content" not in parts:
                    self._build_log_list()                # opened again: the lines that came while it was collapsed
        defer(run)

    def _visibility(self):
        self.content.visible = not self.collapsed
        self._inset_changed()

    def _inset_changed(self):
        if self.overlay is not None:
            self.overlay._frame_widgets()                 # the 3D-view inset hides while the Live view tab shows it

    def shows_inset(self) -> bool:
        """True while the Live view tab draws the camera frame (the 3D-view inset is then not drawn)."""
        return not self.collapsed and self.tab == "live"

    # ------------------------------------------------------------------ tab bar
    def build_tabs(self):
        rows = SH.problem_rows(self.state)
        nw, ne = self.log_store.counts() if self.log_store is not None else (0, 0)
        self.tabs_frame.clear()
        with self.tabs_frame:
            with ui.HStack(spacing=theme.SPACE["s1"]):
                ui.Spacer(width=theme.SPACE["s4"] - theme.SPACE["s1"])   # UI pass step B: the first tab 16 px in
                for t in SH.TABS:
                    with ui.VStack(width=0):
                        b = ui.Button(SH.tab_label(t, len(rows), ne + nw), name="tab", height=SH.TAB_BAR_PX - 2,
                                      clicked_fn=lambda _t=t: self.set_tab(_t))
                        b.selected = t == self.tab and not self.collapsed
                        u = ui.Rectangle(name="tab_underline", height=2)
                        u.selected = t == self.tab and not self.collapsed
                    self.controls[f"tab_{t}"] = b
                ui.Spacer()                               # B3: no second count here (the top bar has it)
                ui.Spacer(width=theme.SPACE["s2"])
                b = self.controls["collapse"] = ui.Button(
                    "", name="icon_tool_collapse_down", width=theme.SIZE["control"], height=theme.SIZE["control"],
                    tooltip="Show the bottom panel" if self.collapsed else "Collapse the bottom panel (the tabs stay)",
                    clicked_fn=lambda: self.layout.toggle("bottom"))
                b.checked = self.collapsed
                ui.Spacer(width=theme.SPACE["s1"])

    # ------------------------------------------------------------------ content
    def build_content(self):
        FOCUS.clear("bottom_panel:")                      # keyboard shortcuts: the fields are rebuilt
        self.content.clear()
        self.controls = {k: v for k, v in self.controls.items() if k.startswith("tab_") or k == "collapse"}
        with self.content:
            with ui.HStack():
                ui.Spacer(width=theme.SPACE["s3"])
                with ui.VStack(spacing=theme.SPACE["s1"]):
                    ui.Spacer(height=theme.SPACE["s1"])
                    {"live": self._live, "side": self._side, "problems": self._problems, "log": self._log}[self.tab]()
                    ui.Spacer(height=theme.SPACE["s2"])  # C5 (shots 56, 58): the live picture touched the panel's edge
                ui.Spacer(width=theme.SPACE["s3"])

    def _live(self):
        kind, text = SH.live_tab(self.state)
        text = RW.live_tab_text(kind, text, self.state)        # B2 (SH15 / SH16)
        ui.Label(text, name="error" if kind == "failed" else ("muted" if kind == "none" else "body"), height=0,
                 word_wrap=True)
        if kind == "camera" and self.overlay is not None and self.overlay.inset_rgb is not None:
            ui.ImageWithProvider(self.overlay.inset_provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)
        elif kind == "lidar":
            res = self.last_rtx() or {}
            pts = res.get("points_sensor")
            if pts is None or not len(pts):
                ui.Label("No scan to draw.", name="muted", height=0)
                return
            key = id(res)
            if key != self._topdown_key:
                import numpy as np
                from ..core.drive_core import lidar_sector
                from ..rtx_output import topdown_image
                sid = (self.state.rtx_output or {}).get("sensor_id")
                s = self.state.rig.sensor(sid) if sid else None
                sector = lidar_sector(self.state.profiles, self.state.profile_of(s)) if s is not None else None
                # the 3D view's colours and scale top (res["scale_m"], set once per capture, user 2026-12-24); the
                # whole scan (not the 3D view's every second point); the sensor in the middle, the profile's angle
                rgb = topdown_image(pts, size=TOPDOWN_SIZE, rgb=theme.distance_rgb, sector=sector,
                                    top_m=res.get("scale_m"))
                h, w = rgb.shape[:2]
                rgba = np.concatenate([rgb[..., :3], np.full((h, w, 1), 255, np.uint8)], axis=-1)
                self.topdown_provider.set_bytes_data(rgba.flatten().tolist(), [w, h])
                self._topdown_key = key
            ui.ImageWithProvider(self.topdown_provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)
        else:
            ui.Spacer()

    def _side(self):
        ui.Label(SH.side_tab_caption(self.state), name="muted", height=0)
        if self.side_view is None:
            return
        with ui.Frame():
            self.side_view.widgets()

    def _problems(self):
        rows = SH.problem_rows(self.state)
        self.problem_rows_shown = rows
        extra = SH.uncounted_lines(self.state)              # Developer mode: not counted (camera notes, 2026-12-25)
        if not rows and not extra:
            ui.Label("No errors, no warnings.", name="ok", height=0)
            ui.Spacer()
            return
        with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF):
            with ui.VStack(height=0, spacing=1):
                for i, r in enumerate(rows):
                    self._problem_row(i, r)
                for t in extra:
                    ui.Label(t, name="muted", word_wrap=True, height=0)

    def _problem_row(self, i: int, r: SH.ProblemRow):
        err = r.level == "error"
        clickable = r.mount is not None
        with ui.ZStack(height=0):
            bg = ui.Rectangle(name="row")
            with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
                ui.Spacer(width=theme.SPACE["s1"])
                with ui.VStack(width=theme.SIZE["icon_small"]):
                    ui.Spacer(height=3)
                    ui.Image(name="icon_status_error" if err else "icon_status_warning",
                             width=theme.SIZE["icon_small"], height=theme.SIZE["icon_small"])
                    ui.Spacer()
                ui.Label("ERROR" if err else "WARNING", name="error" if err else "warning", width=72)
                ui.Label(r.mount_name, name="body" if clickable else "muted", width=200, elided_text=True)
                ui.Label(r.message, name="secondary", word_wrap=True)
                ui.Spacer(width=theme.SPACE["s1"])
            btn = ui.InvisibleButton(tooltip=(f"Select {r.mount_name}" if clickable else
                                              "This problem is about the whole rig, not one mount"))   # B2 (SH23)
            if clickable:
                btn.set_clicked_fn(lambda _r=r: self.goto(_r))
                btn.set_mouse_hovered_fn(lambda h, _bg=bg: setattr(_bg, "name", "row_hover" if h else "row"))
            self.controls[f"problem_{i}"] = btn

    def goto(self, row: SH.ProblemRow):
        """A problem row was clicked: select its sensor's mount (one frame later, S/views.py defer), on the Sensors screen
        (or on Coverage, when open there), and show the settings panel."""
        target = SH.problem_target(row, self.state.step)
        if target is None:
            return
        step, mount = target
        from ..views import defer

        def run():
            if step:
                self.state.set_step(step)
            self.state.select(mount)
            hidden = getattr(self.layout, "collapsed", None)   # 3A: also when the layout collapsed it by itself
            if hidden("right") if hidden is not None else self.prefs.panels["right"]["collapsed"]:
                self.layout.set_collapsed("right", False)
        defer(run)

    def _log(self):
        with ui.HStack(height=theme.SIZE["control"], spacing=theme.SPACE["s1"]):
            with W.choice_row():                             # UI pass C (3.6): a pick-one choice in one joined row
                for lv, title in (("all", "All"), ("error", "Errors"), ("warning", "Warnings")):
                    with ui.VStack(width=0):
                        b = ui.Button(title, name="choice", width=0, clicked_fn=lambda _l=lv: self._set_level(_l))
                        b.selected = lv == self.log_level
                        W.choice_line(b)
                    self.controls[f"log_{lv}"] = b
            ui.Spacer(width=theme.SPACE["s2"])
            with ui.ZStack(width=260):
                f = self.controls["log_filter"] = ui.StringField(name="search")
                hint = ui.Label("  filter log lines ...", name="muted")   # section 3 (user 2026-12-25): a hint, as
                hint.visible = not self.log_query                          # the mount list's field has
                track_field(f, "bottom_panel:log_filter")
                f.model.set_value(self.log_query)
                f.model.add_value_changed_fn(self._set_query)
                f.model.add_value_changed_fn(lambda m, _h=hint: setattr(_h, "visible", not m.get_value_as_string()))
            ui.Spacer()
            ui.Button("Open in a window", name="secondary", width=0, clicked_fn=self.toggle_log,
                      tooltip="Open the log in its own window")   # B2 (SH13)
        ls = SH.log_summary(self.log_store) if self.log_store is not None else dict(isaac=0, own=0)
        ui.Label(f"Messages from Isaac Sim ({ls['isaac']}), from OpenRobotaxi ({ls['own']}). Errors are shown in red.",
                 name="muted", height=0)                  # B3: Isaac Sim's own messages counted apart from ours
        self.log_list = ui.Frame()
        self._build_log_list()

    def _set_level(self, lv: str):
        self.log_level = lv
        self.schedule("content")

    def _set_query(self, m):
        self.log_query = m.get_value_as_string()
        self.schedule("log_list")                         # only the list: the field keeps its focus

    def _build_log_list(self):
        frame = getattr(self, "log_list", None)
        if frame is None:
            return
        items = list(self.log_store.items) if self.log_store is not None else []
        rows = SH.log_rows(items, self.log_level, self.log_query)
        frame.clear()
        with frame:
            with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF):
                with ui.VStack(height=0, spacing=1):
                    if not items:
                        ui.Label("No warnings or errors.", name="muted")
                    elif not rows:
                        ui.Label(f"No log line matches ({len(items)} in the log).", name="muted")
                    for it in rows:
                        err = it.get("level") != "WARN"
                        with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
                            ui.Label(it.get("t", ""), name="muted", width=64)
                            ui.Label(RW.LEVEL_WORDS.get(it.get("level"), it.get("level", "")), name="error" if err else "warning",
                                     width=72)                       # B2 (SH14)
                            if RW.developer(self.state):              # the channel column: Developer mode
                                ui.Label(f"[{it.get('channel', '')}]", name="muted", width=0)
                            ui.Label(it.get("msg", ""), name="body", word_wrap=True)
