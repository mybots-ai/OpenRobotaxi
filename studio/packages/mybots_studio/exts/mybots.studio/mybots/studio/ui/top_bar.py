"""The shared top bar (docs/ui/UI_REDESIGN_PROTOTYPE.md section 3.1), in the docked "Steps" window: the header
(56 px, UI pass 2026-12-25, step A) and the 1 px line under it.

Left: the header picture (the logo and the name OpenRobotaxi in one picture, on its cream panel; the version is in
the window title). Middle: the screens (icon centred above number and name; the active one filled, with the 3 px
orange line at its bottom), the Sensors validation dot (as the classic ``views.Stepper``, ``S/views.py:93-96``) and
the tooltip of a screen that is not built yet (``S/views.py:110``). Then the rig status (name, saved / UNSAVED, errors
and warnings). Right: undo / redo (every rig edit, ``core/ui_state.UndoRecorder``; no frame, dim when they cannot be
used), the display-lighting switch (shows the guard's "OFF (<reason>)" while a run, RTX output or live view holds it
off), animations on / off, the layout window, and the Developer mode box (``chrome.apply`` unchanged). Everything
sits on one centre line.

Style names only (``ui/theme.py``); rebuilt one frame after the event that changed it (``views.defer``).
"""
from __future__ import annotations

from typing import Callable, Optional

import omni.ui as ui

from ..core import run_words as RW
from ..core import ui_shell as SH
from ..core.state import BUILT_STEPS, STEPS
from . import fit
from . import theme
from . import widgets as W

DISPLAY_LIGHT_TIP = RW.DISPLAY_LIGHT_TIP                 # brand pass B2 (SH9, SH10, user 2026-12-24)
DEVELOPER_TIP = RW.DEVELOPER_TIP


def _on_pixels(points: float, scale: float) -> float:
    """Q4: `points` moved to the nearest whole pixel at `scale` (unchanged where it is one already)."""
    return round(points * scale) / scale


# 1A (owner, message 14): a problem count shown as its sign and number keeps the colours of the count in words
# ("danger" for errors, "warning" for warnings; written out once more here so that the planted-loss pins of
# tests/unit/test_ui_twin_gaps.py keep one line each: the count in words, at every size where the bar fits)
COUNT_STYLE = {"error": "danger", "warning": "warning"}


class TopBar:
    def __init__(self, window, state, undo, display_lighting, prefs, save_prefs: Callable[[], None],
                 on_layout: Callable[[], None], on_help: Optional[Callable[[], None]] = None):
        self.win, self.state, self.undo, self.dl = window, state, undo, display_lighting
        self.prefs, self._save, self.on_layout, self.on_help = prefs, save_prefs, on_layout, on_help
        self.win.frame.style = theme.style()
        try:                                             # flush: the header starts at the window's edge (UI pass 3.4)
            self.win.padding_x = self.win.padding_y = 0
        except Exception:                                # noqa: BLE001  (a window kind without padding: Kit's default)
            pass
        self._pending = False
        self.controls = {}                               # name -> widget (UI tests)
        self.plan = {}                                   # fit.header_plan as built (tight False: as at 1920 / 1600)
        fit.set_header_listener(self._refit)             # UI pass step D: the layout's drawn width (fit.set_drawn_header)
        try:                                             # 2A: the header's own width (the whole window in Developer
            self.win.frame.horizontal_clipping = True    # mode); clipped, so its width is the window's, never that of
            self.win.frame.set_computed_content_size_changed_fn(self._own_width)   # a header wider than the window
        except Exception:                                # noqa: BLE001  (a window kind without these: the layout's width)
            pass
        self.on_problems: Optional[Callable[[], None]] = None   # B3: opens the Problems tab (extension: bottom_panel.set_tab)
        state.subscribe(lambda e: self.schedule() if e.kind in ("step", "rig", "run", "rtx", "live") or
                        (e.kind == "display" and "developer" in e.detail) else None)
        if undo is not None:
            undo.listeners.append(self.schedule)
        if display_lighting is not None:                 # every switch (guard, start-up, scripts), not only our click
            display_lighting.listeners.append(self.schedule)
        self.build()

    def schedule(self):
        if self._pending:
            return
        self._pending = True
        from ..views import defer

        def run():
            self._pending = False
            self.build()
        defer(run)

    def _plan(self) -> dict:
        """UI pass step D (the lead's 1440x776 pictures of 1d7dce3, 3.7): how the header fits its drawn width."""
        st, dl = self.state, self.dl
        r = SH.rig_status(st)
        return fit.header_plan(fit.top_px(bool(RW.developer(st))), r["name"], r["saved"], SH.problem_summary(st),
                               RW.display_light_text(dl, RW.developer(st)) if dl is not None else None,
                               any(SH.step_dot(st, n) for n in STEPS), developer=bool(RW.developer(st)),
                               undo=self.undo is not None, help_=self.on_help is not None)

    def _own_width(self):
        """Kit laid the header's window out (2A): its drawn width to ui/fit.set_drawn_top, which re-fits it if changed."""
        try:
            fit.set_drawn_top(self.win.frame.computed_width)
        except Exception:                                # noqa: BLE001  (a closed window: nothing to fit)
            pass

    @staticmethod
    def _key(plan: dict):
        return tuple(sorted((k, v) for k, v in plan.items() if k not in ("need", "tip", "name_room")))

    def _refit(self):
        """The header's drawn width changed (a window resize, Developer mode): rebuilt only when its plan changes."""
        if self._key(self._plan()) != self._key(self.plan):
            self.schedule()

    def build(self):
        st = self.state
        self.win.frame.clear()
        self.controls = {}
        self.plan = self._plan()
        with self.win.frame:
            with ui.VStack():
                with ui.ZStack():                                # the header (56 px when docked as asked)
                    ui.Rectangle(name="window")
                    with ui.HStack():
                        self._brand()                            # full header height, at the far left
                        self._row()
                ui.Rectangle(name="divider", height=theme.BORDER["hairline"])   # the line to the 3D view

    def _row(self):
        """Everything on one centre line: the screens fill the header's height (their icon and name centred in it);
        the rig status and the tools are centred in it."""
        if self.plan.get("tight"):
            return self._row_tight(self.plan)
        with ui.HStack(spacing=theme.SPACE["s2"]):
            ui.Spacer(width=theme.SPACE["s2"])
            for i, name in enumerate(STEPS, 1):
                self._step(i, name)
            ui.Spacer(width=theme.SPACE["s4"])
            with ui.VStack(width=0):
                ui.Spacer()
                with ui.HStack(width=0, height=theme.SIZE["control"]):
                    self._rig_status()
                ui.Spacer()
            ui.Spacer()
            with ui.VStack(width=0):
                ui.Spacer()
                with ui.HStack(width=0, height=theme.SIZE["control"]):
                    self._tools()
                ui.Spacer()
            ui.Spacer(width=theme.SPACE["s3"])

    def _row_tight(self, p: dict):
        """UI pass step D (the lead's 1440x776 pictures: the Developer mode box was cut at 1440; B fix 4: Developer
        mode at 1920): the header narrower than it needs (fit.header_plan). The same widgets in the same order with
        smaller gaps; the rig name shortened in the middle (or not shown), the full status in its tooltip and on the
        free room; then (D9 / Q5, Bug 24) the display-light words, the words "Developer mode", the screens' names and
        the word OpenRobotaxi not shown, each with its full text in a tooltip; then (1A, owner message 14) the counts as
        symbol and number and UNSAVED as its mark, the words in their tooltips; the tools whole, p["right"] px from
        the edge."""
        full = SH.rig_status(self.state)["name"]
        cut = p["name"] != full                          # D9: saved / UNSAVED and the counts are always shown
        with ui.HStack():
            ui.Spacer(width=p["left"])
            for i, name in enumerate(STEPS, 1):
                if i > 1:
                    ui.Spacer(width=p["step"])
                self._step(i, name, p)
            ui.Spacer(width=p["rig"])
            with ui.VStack(width=0):
                ui.Spacer()
                with ui.HStack(width=0, height=theme.SIZE["control"]):
                    self._rig_status(p)
                ui.Spacer()
            ui.Spacer(width=p["tools"])
            if cut:                                      # the free room carries the full status too
                ui.Label("", width=ui.Fraction(1), tooltip=p["tip"])
            else:
                ui.Spacer()
            with ui.VStack(width=0):
                ui.Spacer()
                with ui.HStack(width=0, height=theme.SIZE["control"]):
                    self._tools(p)
                ui.Spacer()
            ui.Spacer(width=p["right"])

    @staticmethod
    def _dpi_scale() -> float:
        try:
            return float(ui.Workspace.get_dpi_scale())
        except Exception:                                # noqa: BLE001  (no workspace yet: the 100 % picture)
            return 1.0

    def _brand(self):
        """The brand (user request 2026-12-25, top bar; was one header picture on a cream panel): the logo on a small
        cream tile with rounded corners (theme.brand_tile; the tile is in the picture), 8 points from the bar's left
        and top edges (8 below in the 56-point bar), and the name OpenRobotaxi in the website's lettering in the light
        text colour straight on the dark bar (theme.brand_name: from the bar's top, the bar's full height, the
        lettering centred on its capitals like the tile). One picture of each per text size setting, shown at its own
        pixel size, never scaled and never tinted (no style colour on these images). The block keeps its 208 points
        (the tabs stay where they are). The version is in the window title (apps/mybots.studio.app.kit), not here.
        Both pictures are placed from the bar's top, not centred by free Spacers (lead, 2026-12-25 after the pictures):
        at some window sizes and settings Kit makes the bar a fraction of a point taller than 56 (57.33 at 150 %), so a
        centred picture landed between two pixels and was drawn soft (9 of the 15 checks; the old header picture too).
        8 points from the top are whole pixels at every offered setting (8, 10, 12, 14, 16); the space below the tile
        is then 8 to 8.7 points.
        Q4 / D10 (owner): between the offered settings the pictures of the setting below (theme._brand_pick), smaller
        by up to 20 %: the tile centred in the 40-point room it has at the offered settings, the name from x 56 and
        centred in the bar's 56 points, each edge moved to the nearest whole pixel (drawn pixel for pixel, sharp). At
        the offered settings every number is the one above (8, 8, 56 and 0 points: whole pixels already)."""
        s = self._dpi_scale()
        tile, tw, th = theme.brand_tile(s)
        room = theme.BRAND_TILE[1.0][1]                          # 40 points: the tile at the offered settings
        tx, ty = _on_pixels(theme.BRAND_TILE_X + (room - tw) / 2, s), _on_pixels(theme.BRAND_TILE_Y + (room - th) / 2, s)
        if not (getattr(self, "plan", None) or {}).get("brand_name", True):
            # Q5 (owner, message 3; Bug 24): the word OpenRobotaxi is not shown, last, only where nothing else is left
            # (fit.header_plan); the logo stays, the name in its tooltip
            with ui.HStack(width=fit.BRAND_NO_NAME_PX):
                ui.Spacer(width=tx)
                with ui.VStack(width=tw):
                    ui.Spacer(height=ty)
                    self.controls["brand_tile"] = ui.Image(tile, width=tw, height=th, fill_policy=ui.FillPolicy.STRETCH,
                                                           tooltip=theme.APP_NAME)
                    ui.Spacer()
                ui.Spacer()
            return
        path, w, h = theme.brand_name(s)
        nx, ny = _on_pixels(theme.BRAND_NAME_X, s), _on_pixels((theme.SIZE["top_bar"] - h) / 2, s)
        with ui.HStack(width=theme.BRAND_W):
            ui.Spacer(width=tx)
            with ui.VStack(width=tw):
                ui.Spacer(height=ty)
                self.controls["brand_tile"] = ui.Image(tile, width=tw, height=th, fill_policy=ui.FillPolicy.STRETCH)
                ui.Spacer()
            ui.Spacer(width=nx - tx - tw)
            with ui.VStack(width=w):
                if ny > 0:                                       # only between the offered settings
                    ui.Spacer(height=ny)
                self.controls["brand"] = ui.Image(path, width=w, height=h, fill_policy=ui.FillPolicy.STRETCH)
                ui.Spacer()
            ui.Spacer()

    def _step(self, i: int, name: str, p: Optional[dict] = None):
        """p: a narrow header's plan; its tab_names False (D9, Bug 24): number and symbol only, the full text
        ("1  Vehicle") in the tooltip, the button at least 32 points wide so that the symbol is never squeezed."""
        st = self.state
        active, built = st.step == name, name in BUILT_STEPS
        dot = SH.step_dot(st, name)
        names = p is None or p.get("tab_names", True)
        kw = {} if names else dict(width=fit.step_number_px(i, bool(dot)))
        with ui.ZStack(width=0):
            # omni.ui draws a button's image above its text. The image has no width of its own (Kit's default: the
            # button's width), so the icon is centred above number and name (theme: Button.Image::step and
            # Button.Label::step centred); the button is as high as the header (filled when active)
            b = ui.Button((f"{i}  {name}" if names else f"{i}") + ("    " if dot else ""), name="step",
                          image_url=theme.icon(SH.STEP_ICONS[name]),
                          image_height=theme.SIZE["icon_small"], spacing=theme.SPACE["s1"], enabled=built, **kw)
            b.selected = active
            theme.dim_if_unavailable(b)
            if built:
                b.set_clicked_fn(lambda n=name: st.set_step(n))
                if not names:
                    tip = SH.step_dot_tooltip(st, name) if dot else ""
                    b.set_tooltip(f"{i}  {name}" + (f"\n{tip}" if tip else ""))
                elif dot:
                    b.set_tooltip(SH.step_dot_tooltip(st, name) or name)
            else:
                b.set_tooltip(f"{name}: not available in this version")   # B2 (SH6)
            self.controls[f"step_{name}"] = b
            with ui.VStack():                            # the 3 px orange line at the bottom of the active screen
                ui.Spacer()
                u = ui.Rectangle(name="tab_underline", height=theme.BORDER["tab_underline"])
                u.selected = active
            if dot:
                d = theme.SIZE["status_dot"]
                with ui.HStack():
                    ui.Spacer()
                    with ui.VStack(width=d):
                        ui.Spacer()
                        ui.Rectangle(name=f"status_dot_{dot}", width=d, height=d)
                        ui.Spacer()
                    ui.Spacer(width=theme.SPACE["s2"])

    def _rig_status(self, p: Optional[dict] = None):
        """p: a narrow header's plan (fit.header_plan; None: as at 1920 / 1600, every word shown)."""
        r = SH.rig_status(self.state)
        p = p or {}
        with ui.HStack(width=0, spacing=theme.SPACE["s2"]):
            if p.get("rig_word", True):
                ui.Label("Rig", name="muted", width=0)
            if p.get("name", r["name"]) == r["name"]:
                ui.Label(r["name"], name="body", width=0)
            elif p["name"]:                              # UI pass step D: shortened in the middle, full status on hover
                ui.Label(p["name"], name="body", width=0, tooltip=p["tip"])
            if r["saved"]:                               # D9: "saved" / UNSAVED and the counts are always shown
                ui.Label("saved", name="muted", width=0)
            elif p.get("unsaved_word", True):
                self._chip("UNSAVED", "unsaved", "rig: unsaved changes (Save on the Rig screen)")
            else:                                        # 1A (owner, message 14): the mark in the same yellow box
                self._chip_mark("unsaved", fit.UNSAVED_MARK_TIP)
            words = p.get("count_words", True)
            for text, kind in SH.problem_summary(self.state):    # B3: the one main place for problems
                if kind == "none":
                    ui.Label(text, name="muted", width=0)
                    continue
                if words:
                    self.controls[f"problems_{kind}"] = ui.Button(
                        text, name="danger" if kind == "error" else "warning", width=0, height=theme.SIZE["control"],
                        tooltip="Open the Problems tab", clicked_fn=self._open_problems)
                    continue
                # 1A (owner, message 14): the number whole, the sign of its kind left of it (the button's own image,
                # in the kind's colour; laid out as the theme's danger / ghost buttons with an icon); one click still
                # opens the Problems tab; the full words in the tooltip
                self.controls[f"problems_{kind}"] = ui.Button(
                    fit.count_number(text), name=COUNT_STYLE[kind], width=0,
                    height=theme.SIZE["control"], image_url=theme.icon("status_error" if kind == "error" else "status_warning"),
                    image_width=theme.SIZE["icon_small"], spacing=theme.SPACE["s1"],
                    style={"stack_direction": ui.Direction.LEFT_TO_RIGHT, "Button.Image": {"alignment": ui.Alignment.CENTER}},
                    tooltip=f"{text}\nOpen the Problems tab", clicked_fn=self._open_problems)

    def _open_problems(self):
        if self.on_problems is not None:
            from ..views import defer
            defer(self.on_problems)

    @staticmethod
    def _chip(text: str, kind: str, tooltip: str = ""):
        with ui.VStack(width=0):                         # centred on the header's line
            ui.Spacer()
            with ui.ZStack(width=0, height=theme.SIZE["icon"]):
                ui.Rectangle(name=f"chip_{kind}")
                with ui.HStack(width=0):
                    ui.Spacer(width=theme.SPACE["s1"] + 2)
                    ui.Label(text, name=f"chip_{kind}", width=0, tooltip=tooltip)
                    ui.Spacer(width=theme.SPACE["s1"] + 2)
            ui.Spacer()

    def _chip_mark(self, kind: str, tooltip: str):
        """1A (owner, message 14): a chip (the same box as `_chip`) with the theme's symbol status_{kind} in place of
        its word; the word's meaning in the symbol's tooltip. (The icon's name is built here, not passed in: an
        internal name in the call would read as screen text to the wording scan of test_brand_pass_b2.)"""
        px = theme.SIZE["icon_small"]
        with ui.VStack(width=0):                         # centred on the header's line, as `_chip`
            ui.Spacer()
            with ui.ZStack(width=0, height=theme.SIZE["icon"]):
                ui.Rectangle(name=f"chip_{kind}")
                with ui.HStack(width=0):
                    ui.Spacer(width=theme.SPACE["s1"] + 2)
                    with ui.VStack(width=px):
                        ui.Spacer()
                        self.controls[f"{kind}_mark"] = ui.Image(name=f"icon_status_{kind}", width=px, height=px,
                                                                 tooltip=tooltip)
                        ui.Spacer()
                    ui.Spacer(width=theme.SPACE["s1"] + 2)
            ui.Spacer()

    def _tools(self, p: Optional[dict] = None):
        """p: a narrow header's plan (fit.header_plan): the tools' spacing and their two gaps smaller, the Developer
        mode box still 4 px before its words; None: as at 1920 / 1600."""
        st, u, dl = self.state, self.undo, self.dl
        sep = theme.SPACE["s2"] if p is None else p["tool_sep"]
        # Bug 42 (fix round 2026-12-26): in Developer mode no keyboard shortcut runs (extension: hotkeys off with the
        # mode), so no tooltip names a key there; the bar is built again on the switch ("display" event, developer)
        keys = not RW.developer(st)
        with ui.HStack(width=0, spacing=theme.SPACE["s1"] if p is None else p["tool_space"]):
            if u is not None:
                undo_tip = (f"Undo: {u.undo_label} (Ctrl+Z)" if keys else f"Undo: {u.undo_label}") if u.can_undo else "Nothing to undo"
                b = self.controls["undo"] = ui.Button(
                    "", name="icon_tool_undo", width=theme.SIZE["control"], height=theme.SIZE["control"],
                    enabled=u.can_undo, tooltip=undo_tip, clicked_fn=self._undo)
                theme.dim_if_unavailable(b)
                redo_tip = ((f"Redo: {u.redo_label} (Ctrl+Shift+Z or Ctrl+Y)" if keys else f"Redo: {u.redo_label}")
                            if u.can_redo else "Nothing to redo")
                b = self.controls["redo"] = ui.Button(
                    "", name="icon_tool_redo", width=theme.SIZE["control"], height=theme.SIZE["control"],
                    enabled=u.can_redo, tooltip=redo_tip, clicked_fn=self._redo)
                theme.dim_if_unavailable(b)
                ui.Spacer(width=sep)
            if self.on_help is not None:
                self.controls["help"] = ui.Button(
                    "", name="icon_tool_keyboard", width=theme.SIZE["control"], height=theme.SIZE["control"],
                    tooltip="Keyboard shortcuts (F1)" if keys else "Keyboard shortcuts", clicked_fn=self.on_help)
            if dl is not None:
                # C5 (user 2026-12-23): an icon button with text draws its image ABOVE the text in omni.ui, so the icon
                # was clipped at the top of the bar in every shot. Icon and text are two buttons side by side, both
                # with the same action and checked state. D9 (Bug 24): in a narrow header only the icon, with the
                # words in its tooltip.
                words = p is None or p.get("light_word", True)
                text = RW.display_light_text(dl, RW.developer(self.state))
                tip = DISPLAY_LIGHT_TIP + (RW.DISPLAY_LIGHT_TIP_DEV if RW.developer(self.state) else "")
                with ui.HStack(width=0, spacing=0):
                    i = self.controls["display_lighting_icon"] = ui.Button(
                        "", name="icon_tool_display_light", width=theme.SIZE["control"], height=theme.SIZE["control"],
                        tooltip=DISPLAY_LIGHT_TIP if words else f"{text}\n{tip}", clicked_fn=self._toggle_light)
                    if words:
                        b = self.controls["display_lighting"] = ui.Button(
                            text, name="tool", height=theme.SIZE["control"], width=0, tooltip=tip,
                            clicked_fn=self._toggle_light)   # B2 (SH7 / SH8)
                        b.checked = bool(dl.wish)
                i.checked = bool(dl.wish)
            b = self.controls["animations"] = ui.Button(
                "", name="icon_tool_animation", width=theme.SIZE["control"], height=theme.SIZE["control"],
                tooltip=("Animations ON (100-250 ms). Click: OFF (every change instant)" if self.prefs.animations
                         else "Animations OFF (instant). Click: ON"), clicked_fn=self._toggle_animations)
            b.checked = bool(self.prefs.animations)
            self.controls["layout"] = ui.Button(
                "", name="icon_tool_number_entry", width=theme.SIZE["control"], height=theme.SIZE["control"],
                tooltip="Layout: exact panel sizes (px), panels shown, animations, reset", clicked_fn=self.on_layout)
            ui.Spacer(width=sep)
            if p is None:
                self._developer_box()
            else:
                with ui.HStack(width=0, spacing=theme.SPACE["s1"]):    # the box keeps its 4 px before its words
                    self._developer_box(p.get("dev_word", True))

    def _developer_box(self, words: bool = True):
        """words False (D9, Bug 24: a narrow header): the box alone, "Developer mode" and its explanation in the box's
        tooltip (DEVELOPER_TIP starts with these words)."""
        st = self.state
        with ui.VStack(width=18):
            ui.Spacer()
            cb = self.controls["developer"] = W.checkbox(**({} if words else dict(tooltip=DEVELOPER_TIP)))
            cb.model.set_value(st.developer)
            cb.model.add_value_changed_fn(lambda m: st.set_developer(m.get_value_as_bool()))
            ui.Spacer()
        if words:
            ui.Label("Developer mode", name="caption", width=0, tooltip=DEVELOPER_TIP)

    # ------------------------------------------------------------------ actions (deferred: never rebuild inside a click)
    def _undo(self):
        from ..views import defer
        defer(self.undo.undo)

    def _redo(self):
        from ..views import defer
        defer(self.undo.redo)

    def _toggle_light(self):
        try:
            self.dl.set_enabled(not self.dl.wish)        # refused while held (the wish is kept and logged)
        except Exception as e:                           # noqa: BLE001  (the guard logged it; the bar shows the state)
            import carb
            carb.log_error(f"[mybots.studio] display lighting switch failed: {e}")
        self.prefs.display_lighting = bool(self.dl.wish)
        self._save()
        self.schedule()

    def _toggle_animations(self):
        self.prefs.animations = not self.prefs.animations
        self._save()
        self.schedule()
