"""The Studio panel layout over the viewport (docs/ui/UI_REDESIGN_PROTOTYPE.md section 3, decision D2 Option A).

The viewport is docked once at start-up over the whole area between the top bar and the status strip, and is never
resized after that: every re-allocation of its render target leaks about 150 MiB (owner rule, ``S/extension.py``
``_dock``). The left panel, the right panel and the bottom panel are therefore **overlay panels**: omni.ui widgets in
a viewport frame (``viewport_window.get_frame``), drawn over the 3D picture. Resizing or collapsing them changes only
these widgets. The 3D view in the middle stays free (about 60 % of the width at the first start,
``core/ui_shell.DEFAULT_FRACTION``).

Z order: viewport frames are children of one ``ui.ZStack`` in creation order
(``/opt/IsaacSim/extscache/omni.kit.viewport.window-110.0.1+00c488ae/omni/kit/viewport/window/window.py:278-282``).
The overlay's scene and widget frames are created before this layout frame, so the panels lie on top of the 3D
helpers and take the clicks over their own area; the free middle passes the mouse through as the overlay frame does
today.

Splitters: there is no splitter widget in omni.ui (no ``Splitter`` class in ``omni/ui/_ui.pyi``). Each splitter is a
6 px ``ui.Rectangle`` (``style_type_name_override="Splitter"``, hover / pressed styles in the theme) with mouse
press / move / release callbacks, the pattern the Studio already uses for the Coverage side view grip
(``S/overlay.py:234-252``). The size follows the mouse live; it is clamped (``core/ui_state.PANEL_LIMITS``) and
remembered in the Studio's prefs file on release.

``hosts["left"]`` / ``hosts["right"]`` stand in for the docked windows the classic views were built in (they only use
``.frame``); they keep the test hooks ``ext.windows["Panel"]`` / ``["Inspector"]`` working, including ``.width``
(``tests/studio/probe_gpu_memory.py:50-69``).
"""
from __future__ import annotations

from typing import Callable, Dict, Optional

import omni.ui as ui

from ..core import ui_shell as SH
from ..core.shortcuts import FOCUS, track_field
from ..core.ui_state import PANELS, UiPrefs
from . import fit
from . import theme
from . import widgets as W

LAYOUT_FRAME = "mybots.studio.layout"
DEV_TOOLBAR_GAP = 36                             # developer mode: keep Isaac's viewport toolbar free (as S/overlay.py:165)
PANEL_MARGIN_PX = fit.PANEL_MARGIN_PX                 # UI pass step B (3.7): the side panels' 16 px margin
# the Layout window (LayoutWindow): wide enough for its widest row at the new text sizes (UI pass step B2b: the Reset
# layout row is 12 + 120 + 8 + the 250 px note at 16 px, ui/fit.py estimate; it needed 343 px of the old 360 at 13 px)
# with a 16 px right margin and Kit's window padding. Fix round 2026-12-25 (the review of e382959, the lead's picture
# 53): at 250 px the window's bottom edge ran through the Reset layout row (the window top at y 415, Kit's title bar 24
# px, the content from y 444 + 7, the 32 px Reset row ending at y 667, the window at y 665). The window is as high as
# its rows (the top spacer, five 28 px rows, the 32 px Reset row and their six 8 px gaps: 224 px), Kit's title bar and
# the measured 12 px above the content, and a 16 px margin under the last row: 24 + 12 + 224 + 16
# (tests/unit/test_fixround_2026_12_25.py: test_f6_the_layout_window_is_as_high_as_its_rows).
LAYOUT_W, LAYOUT_H = 440, 276
COLLAPSE_ICON = {"left": ("tool_collapse_left", "tool_collapse_right"),      # (expanded: collapse, collapsed: expand)
                 "right": ("tool_collapse_right", "tool_collapse_left"),
                 "bottom": ("tool_collapse_down", "tool_collapse_down")}
# 3A (owner message 14): the text fields in each side panel, by their core/shortcuts.FOCUS keys. A side panel that the
# layout collapses by itself waits while one of its fields is being edited, so that a value typed and not yet entered
# is never lost and the keys keep working (a hidden field never sends its end_edit). The other tracked fields are not
# in a side panel: the bottom panel ("bottom_panel:"), the 3D view's bar ("overlay:"), the Layout window ("layout:")
# and the Save as window ("rig_view:", ui/question.py).
SIDE_FIELDS = {"left": ("mount_table:", "recordings_view:"), "right": ("sensor_settings:", "sensor_picker:")}
OTHER_FIELDS = ("bottom_panel:", "overlay:", "layout:", "rig_view:")
SIDES = ("left", "right")
# Round 3 (B60-SIDEWAYS): Kit lays a side panel's content out in the panel's scroll frame at the panel's width less the
# frame's vertical bar (ui/fit.PANEL_VBAR_PX) and never widens the panel to it (omni.ui 3.3.1,
# ScrollingFrame::setComputedContentWidth); the layout draws the panel wide enough itself (StudioLayout._draw)
VBAR_PX = fit.PANEL_VBAR_PX
# Round 5 (R4-1): Kit's laid-out widths are float32; a width sent at most this much over the width the content was set
# to is that width (the content is not wider)
KEPT_TOL_PX = 1e-3



# UI pass step D (the user's PART3 3.1 a: a title shown twice becomes one, with its count, "Mounts (30)"): where the
# panel's own first heading already says the title in the same words or with its count (the mount table's "Mounts
# (30)", "Rigs", Drive's "Rig" with its "Rig  <name>", "Calibration room"), the title bar shows no second title. The
# collapse button stays where it is; the words of core/ui_shell.PANEL_TITLES are unchanged (the collapsed rail's
# tooltip still names the panel). The lead's text check of d2a21e1: the Coverage right panel ("Coverage" over
# "Coverage of rig <name>") and the Calibration left panel ("Rig" over "Rig <name>") keep their bar titles (not the
# same words).
TITLE_IN_CONTENT = frozenset({("left", "Sensors"), ("left", "Coverage"), ("left", "Rig"), ("left", "Drive"),
                              ("right", "Calibration")})
# (changes visible text: needs the user's OK) no bar title over "Coverage of rig <name>" (Coverage right) and "Rig
# <name>" (Calibration left) either: a separate commit, so it can be dropped at the merge
TITLE_IN_CONTENT |= {("right", "Coverage"), ("left", "Calibration")}


def bar_title(side: str, step: str) -> str:
    """The title bar's text: the panel title, or nothing where the panel's first heading says it (3.1 a)."""
    return "" if (side, step) in TITLE_IN_CONTENT else SH.panel_title(side, step)


class PanelHost:
    """A docked-window stand-in for one overlay panel: ``.frame`` (the content frame), ``.width`` (get / set, clamped
    and remembered), ``.height`` (read only: the drawn height, ``core/ui_shell.side_panel_height``; the soak script
    logs ``w.height`` of every entry of ``ext.windows``, tests/studio/soak_screen_changes.py:46 - fix round 2026-12-19,
    defect 8), ``.visible`` (False = collapsed to its rail), ``destroy()``."""

    def __init__(self, layout: "StudioLayout", side: str):
        self.layout, self.side = layout, side
        self.frame: Optional[ui.Frame] = None

    @property
    def width(self) -> float:
        return float(self.layout.drawn.get(self.side, 0))

    @width.setter
    def width(self, px):
        self.layout.set_size(self.side, float(px))

    @property
    def height(self) -> float:
        return float(SH.side_panel_height(self.layout.drawn, self.layout.viewport_size()[1]))

    @property
    def scroll(self):
        """The panel's own scrolling frame (Bug 60); None before it is built. Point-2 find 13: the mount table scrolls
        it to show the selected row."""
        return self.layout._scroll.get(self.side)

    @property
    def visible(self) -> bool:
        return not self.layout.collapsed(self.side)

    @visible.setter
    def visible(self, on: bool):
        self.layout.set_collapsed(self.side, not on)

    def destroy(self):
        if self.frame is not None:
            self.frame.clear()


class StudioLayout:
    def __init__(self, viewport_window, prefs: UiPrefs, save_prefs: Callable[[], None], anim, developer: Callable[[], bool],
                 step: Callable[[], str]):
        self.vp, self.prefs, self._save, self.anim = viewport_window, prefs, save_prefs, anim
        self._developer, self._step = developer, step
        self.hosts: Dict[str, PanelHost] = {k: PanelHost(self, k) for k in ("left", "right")}
        self.drawn: Dict[str, int] = {}
        self.center: Optional[ui.Frame] = None          # ViewportOverlay draws its 2D widgets here
        self.bottom: Optional[ui.Frame] = None          # the bottom panel (ui/bottom_panel.py) builds into it
        self._col, self._expanded, self._rail, self._title, self._gap, self._split = {}, {}, {}, {}, {}, {}
        self._fill: Dict[str, ui.Rectangle] = {}      # the side panels' colour across the bottom grip (flush)
        self._scroll, self._inner = {}, {}              # Bug 60: each side panel's scroll frame and what it scrolls
        # 3A (owner message 14): where both side panels and the 3D view's need do not fit, one side panel at a time.
        # The panel collapsed by the layout itself is not stored (the prefs keep the user's own choice), so a size
        # where everything fits shows both panels again, also at the next start.
        self._auto: Optional[str] = None                # the side panel the layout collapsed by itself
        self._front = "left"                            # the side panel opened last: it stays open
        self._grow: Dict[str, float] = {}               # side -> the width Kit sent last for its content (_measured)
        self._grow_at: Dict[str, float] = {}            # ... and the width the content was set to then (_grow_of)
        self._fresh = set()                             # round 5: the side panels held since Kit last drew them (_draw)
        self._applying = False                          # an apply is under way (a 3A move in it is made at once)
        self._ending: Optional[str] = None              # the side panel whose move is ending now (_moved)
        self._px: Dict[str, float] = {}                 # the width last set on each panel
        self._fit: Dict[str, float] = {}                # each side panel's fitted size, as last drawn (_draw)
        self._least_px: Dict[str, float] = {}           # ... and its least drawn width, as last set (_draw, _least)
        self._restored = None                           # (viewport width, screen) of the last showing-again
        self._no_restore = None                         # ... where it did not fit: not tried again there
        self._edit_sub = None                           # a collapse waiting for an edit to end (one check per frame)
        self._capped = set()                            # Bug 63: the side panels whose content scrolls sideways
        self._last_vp = (0, 0)
        self.listeners = []                             # called after the drawn sizes change (settings window, tests)
        self.on_collapse: Optional[Callable[[str, bool], None]] = None
        self.root = viewport_window.get_frame(LAYOUT_FRAME)
        self.root.style = theme.style()
        # Bug 63 (fix round 2026-12-26): the layout's frame is as large as the viewport, never as large as its content
        # (a panel wider than the room left was cut at the window's edge, and the layout then read its own overflowing
        # width as the viewport's: core/ui_shell.fit and 3A got a viewport that was not there)
        self.root.horizontal_clipping = True
        self.root.vertical_clipping = True
        self._build()

    # ------------------------------------------------------------------ build (once; later changes only set sizes)
    def _build(self):
        self.root.clear()
        with self.root:
            with ui.VStack():
                with ui.HStack():
                    self._side("left")
                    self._splitter("left")
                    # display fix B.b (2026-12-25): the middle keeps its share; content wider than it (a long label in
                    # a picture row) is clipped there instead of pushing the right panel off screen. Bug 60 (fix round
                    # 2026-12-26): the same for content taller than it (the 3D view's notes wrapped in a narrow middle,
                    # the Recordings player): it made the middle row taller than its share and pushed the bottom
                    # panel out of the window.
                    self.center = ui.Frame(horizontal_clipping=True, vertical_clipping=True)
                    self._splitter("right")
                    self._side("right")
                # UI pass 2026-12-25 (3.4): the panels sit flush, with 1 px lines between them. Under the side panels
                # the bottom grip has their colour (so they reach the bottom panel), the 3D view shows through it in
                # the middle, and its last pixel row is the line on top of the bottom panel. The grip is on top.
                with ui.ZStack(height=ui.Pixel(SH.SPLITTER_PX)):
                    with ui.HStack():
                        self._fill["left"] = ui.Rectangle(name="layout_panel", width=ui.Pixel(self._size("left")))
                        ui.Spacer()
                        self._fill["right"] = ui.Rectangle(name="layout_panel", width=ui.Pixel(self._size("right")))
                    with ui.VStack():
                        ui.Spacer()
                        ui.Rectangle(name="divider", height=theme.BORDER["hairline"])
                    self._splitter("bottom")
                self._col["bottom"] = ui.ZStack(height=ui.Pixel(self._size("bottom")))
                with self._col["bottom"]:
                    ui.Rectangle(name="layout_panel")
                    self.bottom = ui.Frame()
        self.root.set_computed_content_size_changed_fn(self._on_resize)
        self.apply(force=True)

    def _side(self, side: str):
        with ui.VStack(width=0):
            self._gap[side] = ui.Spacer(height=ui.Pixel(DEV_TOOLBAR_GAP if self._developer() else 0))
            self._col[side] = ui.ZStack(width=ui.Pixel(self._size(side)))
            with self._col[side]:
                ui.Rectangle(name="layout_panel")         # flush: no corner, no frame (UI pass 3.4)
                self._expanded[side] = ui.VStack()
                with self._expanded[side]:
                    # the panel title bar, 44 px (UI pass 3.4); title and collapse button on its centre line
                    with ui.HStack(height=theme.SIZE["panel_title"], spacing=theme.SPACE["s1"]):
                        ui.Spacer(width=PANEL_MARGIN_PX - theme.SPACE["s1"])   # the title on the content's left edge
                        self._title[side] = ui.Label(bar_title(side, self._step()), name="heading")
                        with ui.VStack(width=theme.SIZE["control"]):
                            ui.Spacer()
                            ui.Button("", name=f"icon_{COLLAPSE_ICON[side][0]}", width=theme.SIZE["control"],
                                      height=theme.SIZE["control"], tooltip=f"Collapse the {side} panel",
                                      clicked_fn=lambda s=side: self.set_collapsed(s, True))
                            ui.Spacer()
                        ui.Spacer(width=theme.SPACE["s1"])
                    ui.Rectangle(name="divider", height=theme.BORDER["hairline"])
                    # UI pass step B (3.7): 16 px side margins. Right panel: 4 px here, the pages keep 12 px inside
                    # their scroll (fit.PAGE_RIGHT_PX), so the scroll bar sits in the margin, 4 px from the edge. Left
                    # panel: 16 px here (its lists' rows carry their own inner padding).
                    # Bug 60 (fix round 2026-12-26): content taller than the panel scrolls inside the panel; it never
                    # makes the middle row taller (the bottom panel stays in the window). No horizontal scroll bar
                    # (Bug 63 turns it on beside the other panel's rail). The pages' own scroll frames fill it.
                    self._scroll[side] = ui.ScrollingFrame(
                        horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                        vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED)
                    with self._scroll[side]:
                        # round 3 (B60-SIDEWAYS): Kit never widens the panel to what its scroll frame holds, so the
                        # layout reads the content's width here and draws the panel wide enough (_draw); this is set
                        # to the panel's least drawn width less the bar (_least), so Kit reports the content's least
                        # width wherever that is wider, however wide the panel is drawn now
                        least = self._least(side, self._size(side))
                        self._inner[side] = ui.HStack(width=ui.Pixel(max(0, least - VBAR_PX)))
                        with self._inner[side]:
                            ui.Spacer(width=PANEL_MARGIN_PX)
                            self.hosts[side].frame = ui.Frame()
                            ui.Spacer(width=PANEL_MARGIN_PX if side == "left" else fit.HOST_RIGHT_PX)
                    self._inner[side].set_computed_content_size_changed_fn(lambda s=side: self._measured(s))
                self._rail[side] = ui.VStack()
                with self._rail[side]:
                    ui.Spacer(height=theme.SPACE["s1"])
                    ui.Button("", name=f"icon_{COLLAPSE_ICON[side][1]}", width=SH.RAIL_PX, height=theme.SIZE["control"],
                              tooltip=f"Show the {side} panel ({SH.panel_title(side, self._step())})",
                              clicked_fn=lambda s=side: self.set_collapsed(s, False))
                    ui.Spacer()
                with ui.HStack():                           # the 1 px line between the panel and the 3D view
                    if side == "left":
                        ui.Spacer()
                    ui.Rectangle(name="divider", width=theme.BORDER["hairline"])
                    if side == "right":
                        ui.Spacer()

    def _splitter(self, side: str):
        vertical = side != "bottom"
        kw = dict(width=ui.Pixel(SH.SPLITTER_PX)) if vertical else dict(height=ui.Pixel(SH.SPLITTER_PX))
        grip = ui.Rectangle(style_type_name_override="Splitter",
                            tooltip=f"Drag to resize the {side} panel (it never resizes the 3D view's render)", **kw)
        self._split[side] = grip
        drag = {}

        def press(x, y, b, m):
            if b == 0 and not self.collapsed(side):
                s0 = self.prefs.panels[side]["size"]   # stored; drawn = fit(stored), so no jump at the first move
                drag.update(x0=x, y0=y, s0=s0, s=s0)

        def move(x, y, m, *_):
            if "x0" in drag:
                drag["s"] = SH.drag_size(side, drag["s0"], x - drag["x0"], y - drag["y0"])
                if drag["s"] > drag["s0"]:              # 3A: widening stops where both panels and the 3D view fit
                    drag["s"] = max(drag["s0"], min(drag["s"], self._drag_cap(side)))
                fitted = self._fitted(side, drag["s"])  # live, fitted and drawn as on release; no rebuild
                if side in SIDES:
                    self._draw(side, fitted)
                else:
                    self._set_px(side, fitted)

        def release(x, y, b, m):
            if "x0" in drag:
                s = drag["s"]
                drag.clear()
                self.set_size(side, s)
        grip.set_mouse_pressed_fn(press)
        grip.set_mouse_moved_fn(move)
        grip.set_mouse_released_fn(release)

    # ------------------------------------------------------------------ sizes
    def collapsed(self, side: str) -> bool:
        """The panel is drawn as its rail: collapsed by the user (stored in the prefs) or by the layout itself (3A)."""
        return bool(self.prefs.panels[side]["collapsed"]) or self._auto == side

    def _size(self, side: str) -> int:
        p = self.prefs.panels[side]
        return SH.RAIL[side] if self.collapsed(side) else p["size"]

    def _set_px(self, side: str, px: float):
        col = self._col.get(side)
        if col is None:
            return
        self._px[side] = float(px)
        if side == "bottom":
            col.height = ui.Pixel(px)
        else:
            col.width = ui.Pixel(px)
            fill = self._fill.get(side)
            if fill is not None:                        # the panel's colour across the bottom grip follows its width
                fill.width = ui.Pixel(px)

    def _coll(self) -> Dict[str, bool]:
        return {k: self.collapsed(k) for k in PANELS}

    def _fitted(self, side: str, px: int) -> int:
        """`px` for `side` as apply() draws it after the release (SH.fit of the stored sizes with this one), so the
        panel neither jumps at the first mouse move (a fitted, shrunk panel) nor snaps on release (review nit)."""
        w, h = self.viewport_size()
        if w <= 0 or h <= 0:
            return px
        sizes = {k: self.prefs.panels[k]["size"] for k in PANELS}
        sizes[side] = px
        return SH.fit(sizes, self._coll(), w, h)[side]

    def viewport_size(self):
        w = self.root.computed_width or getattr(self.vp, "width", 0) or 0
        h = self.root.computed_height or getattr(self.vp, "height", 0) or 0
        return float(w), float(h)

    def _on_resize(self):
        """The app window (and so the viewport window) changed size: fit the panels again. The viewport itself is
        resized only by the user's window, never by the Studio."""
        w, h = self.viewport_size()
        fit.set_drawn_header(w)                         # UI pass step D: the header is as wide as the Viewport window
        if (round(w), round(h)) != self._last_vp:
            self.apply()

    def apply(self, force: bool = False):
        """Draw the stored sizes, fitted so that the 3D view keeps its minimum size (stored sizes unchanged); then 3A
        (_enforce) for this viewport. Round 5: a shown panel's hold from before it is one Kit has drawn (_target), but
        not at a move's end (two moves can end in one frame, before Kit draws: _moved)."""
        if not force and self.anim is not None and self.anim.busy:
            return
        if self._applying:                              # within an apply (a 3A move made at once): part of it
            return self._apply()
        if self._ending is None:
            self._fresh -= {s for s in SIDES if self.shown(s)}
        self._applying = True
        try:
            self._apply()
        finally:
            self._applying = False

    def _apply(self):
        w, h = self.viewport_size()
        self._last_vp = (round(w), round(h))
        fit.set_drawn_header(w)                         # UI pass step D: the top bar fits it (fit.header_plan)
        sizes = {k: self.prefs.panels[k]["size"] for k in PANELS}
        coll = self._coll()
        self.drawn = SH.fit(sizes, coll, w, h) if w > 0 and h > 0 else {k: self._size(k) for k in PANELS}
        if not coll["right"]:                           # UI pass step D (Y): the page width for the build-time choices
            fit.set_drawn_right(self.drawn["right"])    # of the right panel's pages (ui/fit.page_px)
        for k in PANELS:
            if k in SIDES and not coll[k]:
                self._draw(k, self.drawn[k])
            else:
                self._set_px(k, self.drawn[k])
                self._sideways(k, False)
            if k in self._expanded:
                self._expanded[k].visible = not coll[k]
                self._rail[k].visible = coll[k]
        for fn in list(self.listeners):
            fn()
        self._enforce()

    def _draw(self, side: str, fitted: float):
        """Round 3 (B60-SIDEWAYS): an open side panel is drawn at its fitted size (at least its title bar, the right one
        also its page: _least), or where its content's least width (measured: _measured) and its scroll frame's
        vertical bar are wider, at that: Kit lays the content out at the panel's width less the bar and never widens the
        panel to it (with c52a01d, before Bug 60, Kit drew the panel at least as wide as its content). Bug 63: beside
        the other panel's rail never wider than the room there (core/ui_shell.side_cap: the viewport less that rail and
        the splitters); wider content scrolls sideways inside the panel, so every control can be reached and the rail
        that opens the other panel stays on screen. Round 5 (R4-1): never narrower than the width Kit sent last for
        its content and the bar (_held) until Kit sends a smaller one: a content exactly as wide as the width it was
        set to (the mount table in a 459 pt panel) sends nothing when the panel is made narrower, and stays whole. Only
        a smaller fitted size starts such a hold; a shorter title (a screen change) does not, so the first frame after
        a screen change is round 4's."""
        inner = self._inner.get(side)
        least = self._least(side, fitted)
        before, fit_before = self._least_px.get(side), self._fit.get(side)
        if inner is not None and before != least:
            inner.width = ui.Pixel(max(0.0, least - VBAR_PX))
        self._fit[side], self._least_px[side] = float(fitted), least
        grow = self._held(side)
        if grow and before is not None and grow <= before - VBAR_PX + KEPT_TOL_PX:     # held from now on
            if fit_before is not None and float(fitted) >= fit_before:
                self._grow[side] = self._grow_at[side] = least - VBAR_PX     # a title only: no wider until Kit says
                grow = 0.0
            else:
                self._fresh.add(side)
        px = max(least, (grow + VBAR_PX) if grow else 0.0)
        other = "left" if side == "right" else "right"
        w = self.viewport_size()[0]
        cap = SH.side_cap(w) if w >= fit.HEADER_KNOWN_PX else None
        wide = cap is not None and self.collapsed(other) and px > cap
        self._sideways(side, wide)
        self._set_px(side, cap if wide else px)

    def _least(self, side: str, fitted: float) -> float:
        """Round 3 (B60-SIDEWAYS): the least width an open side panel fitted to `fitted` is drawn at: that, and its
        title bar (outside the scroll frame, so Kit draws the panel at least that wide: a squeezed panel in Developer
        mode at 150-200 %); the right panel also its page as its build-time choices take it, its paddings and the bar
        (ui/fit.right_least_px: the page is as wide as before Bug 60's scroll frame wherever it is at most
        fit.PAGE_MIN_PX)."""
        s1 = theme.SPACE["s1"]                          # _side's title bar: spaces, title, collapse button
        least = max(float(fitted), PANEL_MARGIN_PX + 3 * s1 + theme.SIZE["control"]
                    + fit.text_px(bar_title(side, self._step()), "heading"))
        return max(least, fit.right_least_px(fitted)) if side == "right" else least

    def _sideways(self, side: str, wide: bool):
        """Bug 63: the panel's content scrolls sideways (`wide`), or not."""
        sf = self._scroll.get(side)
        if sf is None or wide == (side in self._capped):
            return
        sf.horizontal_scrollbar_policy = (ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED if wide
                                          else ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF)
        if wide:
            self._capped.add(side)
        else:
            self._capped.discard(side)

    def set_size(self, side: str, px: float):
        """Exact size in px (clamped), remembered in the prefs file."""
        self.prefs.set_panel_size(side, px)
        self._save()
        self.apply(force=True)

    def reset(self):
        """Back to the first-start sizes for this viewport and the first-start collapsed flags (the bottom panel
        collapsed, core/ui_state.PANEL_COLLAPSED; second fix round 2026-12-19)."""
        from ..core.ui_state import PANEL_COLLAPSED, PANEL_DEFAULT
        w, h = self.viewport_size()
        for k, px in (SH.default_sizes(w, h) if w > 0 and h > 0 else PANEL_DEFAULT).items():
            self.prefs.set_panel_size(k, px)
            self.prefs.set_collapsed(k, k in PANEL_COLLAPSED)
        self._auto, self._front, self._restored, self._no_restore = None, "left", None, None
        self._save()
        self.apply(force=True)

    def set_collapsed(self, side: str, collapsed: bool):
        """The user collapses or opens a panel (its button or rail, a shortcut, the Layout window): stored in the
        prefs. 3A: opening a side panel where both do not fit collapses the other by itself (not stored)."""
        if side in SIDES and not collapsed:
            self._front = side                          # the panel opened last stays open
        if self.collapsed(side) == bool(collapsed) and self.prefs.panels[side]["collapsed"] == bool(collapsed):
            return
        was = self._coll()
        if self.prefs.panels[side]["collapsed"] != bool(collapsed):
            self.prefs.set_collapsed(side, collapsed)
            self._save()
        if side in SIDES:
            target = self._target()
            if target is not None and target != self._auto and self._editing(target):
                target = self._auto if self._auto != side else None
                self._wait_for_edit()                   # collapsed once its field's edit has ended
            self._auto = target
        self._moves(was)

    def _moves(self, was: Dict[str, bool]):
        """Move every panel whose drawn state changed since `was` (both at once when one opens and the other closes)."""
        now = self._coll()
        changed = [k for k in PANELS if now[k] != was[k]]
        for k in changed:
            self._move(k, now[k], last=k == changed[-1])

    def _move(self, side: str, collapsed: bool, last: bool = True):
        running = self.anim.value(f"panel_{side}") if self.anim is not None else None
        start = running if running is not None else self.drawn.get(side, self._size(side))   # from where it is now
        w, h = self.viewport_size()
        sizes = {k: self.prefs.panels[k]["size"] for k in PANELS}
        end = SH.fit(sizes, self._coll(), w, h)[side] if w > 0 and h > 0 else self._size(side)
        if self.on_collapse is not None:
            self.on_collapse(side, collapsed)
        if side in self._expanded:                      # content hidden while the width moves; the rail at the end
            self._expanded[side].visible = False
            self._rail[side].visible = False
        if self.anim is None or self._ending == side:   # round 4: a move its own move's end starts is made at once
            if last:                                    # (core/ui_state.Animator drops it with the ended one)
                self.apply(force=True)
            return
        self.anim.run(f"panel_{side}", float(start), float(end), theme.MOTION["base"],
                      apply=lambda v, s=side: self._set_px(s, v), done=lambda s=side: self._moved(s))

    def _moved(self, side: str):
        """A panel's move ended: draw everything for its end (apply: also a content width Kit sent during the move,
        _measured) and check 3A. Round 4: the animator drops a tween right after its done, and with it one started
        then on the same panel, which would show neither its content nor its rail: such a move is made at once
        (_move)."""
        self._ending = side
        try:
            self.apply(force=True)
        finally:
            self._ending = None

    def toggle(self, side: str):
        self.set_collapsed(side, not self.collapsed(side))

    def shown(self, side: str) -> bool:
        """The panel's content is on screen: not collapsed to its rail (by the user or by 3A) and not hidden while its
        width moves (set_collapsed). The keyboard shortcuts act only on what is shown (D1, the owner 2026-12-25)."""
        if self.collapsed(side):
            return False
        ex = self._expanded.get(side)
        return ex is None or bool(ex.visible)

    # ------------------------------------------------------------------ 3A: one side panel at a time where both do not fit
    def _measured(self, side: str):
        """Kit laid the side panel's content out: remember its least width where that is wider than the panel's least
        drawn width less the bar (the mount table about 447 pt, Sensor settings about 332-340 pt, the lead's pictures
        of 2026-12-26); draw the panel for it (_draw); then check 3A. Kit reports the frame's set width (_draw: that
        width less the bar) or the content's least width where that is wider (round 3: the content of a scroll frame is
        laid out at least that wide). Round 4 (C3R-F1): Kit calls this only when that size changes (libomni.ui 3.3.1,
        Widget::draw), so the width is the panel's whatever the screen (Sensors and Coverage show the same mount table
        and send nothing between them), and it is kept also while the panel is hidden or moving (nothing is drawn then:
        the move's end draws it, _moved). Round 5 (R4-1): kept also where it is the set width (round 3 and 4 kept 0
        there: a content exactly that wide was then cut when the panel was made narrower, and Kit sent nothing more),
        with the width the content was set to (_grow_of, _held)."""
        inner = self._inner.get(side)
        if inner is None or side not in self._least_px:
            return
        w = inner.computed_width
        if not isinstance(w, (int, float)) or isinstance(w, bool) or w <= 0:
            return
        at = self._least_px[side] - VBAR_PX
        self._fresh.discard(side)                       # Kit drew it: a hold now is its content (round 5)
        if self._grow.get(side) == float(w) and self._grow_at.get(side) == at:
            return
        self._grow[side], self._grow_at[side] = float(w), at
        if not self.shown(side) or (self.anim is not None and self.anim.busy):
            return
        self._draw(side, self._fit[side])
        self._enforce()

    def _grow_of(self, side: str) -> float:
        """The width the side panel's content takes, as Kit sent it last where that was wider than the width the
        content was set to (0: not wider than the panel), whatever the screen (round 4: _measured)."""
        w = float(self._grow.get(side, 0.0))
        return w if w > self._grow_at.get(side, w) + KEPT_TOL_PX else 0.0

    def _held(self, side: str) -> float:
        """Round 5 (R4-1): the width Kit sent last for the side panel's content where it is wider than the panel's
        least drawn width less the bar (0: not wider): _draw draws the panel for it. A narrower content sends its width
        at Kit's next frame; a content as wide sends nothing (Kit: no change), and the panel stays as wide."""
        w = float(self._grow.get(side, 0.0))
        return w if w > self._least_px.get(side, 0.0) - VBAR_PX + KEPT_TOL_PX else 0.0

    def _both_widths(self, w: float, h: float, held=()) -> Dict[str, float]:
        """The widths both side panels are drawn at when both are open (_draw): the fitted stored size (the right one
        at least for its page: _least), or the content's least width and the bar where that is wider; round 5: for a
        shown panel in `held` also the width it is held at now (_held)."""
        sizes = {k: self.prefs.panels[k]["size"] for k in PANELS}
        both = SH.fit(sizes, {"left": False, "right": False, "bottom": self.collapsed("bottom")}, w, h)
        grow = {s: max(self._grow_of(s), self._held(s) if s in held and self.shown(s) else 0.0) for s in SIDES}
        return {s: max(self._least(s, both[s]), (grow[s] + VBAR_PX) if grow[s] else 0.0) for s in SIDES}

    def _target(self) -> Optional[str]:
        """The side panel 3A collapses now: None where both fit (or the user keeps one collapsed), else the one not
        opened last. Round 5 (R4-1): a panel held at the width Kit sent last (_held) counts at that width where both
        are to be shown (Kit sends a narrower width at its next frame if the content is narrower: then they are); where
        both are shown, only a hold Kit has drawn (one Kit has not drawn yet may end at its next frame: _fresh)."""
        if self.prefs.panels["left"]["collapsed"] or self.prefs.panels["right"]["collapsed"]:
            return None
        w, h = self.viewport_size()
        if w < fit.HEADER_KNOWN_PX or h <= 0:           # not drawn yet (a test stub: 1 pt): nothing to decide
            return self._auto
        if not (self.shown("left") and self.shown("right")):
            held = SIDES
        else:
            held = tuple(s for s in SIDES if s not in self._fresh)
        both = self._both_widths(w, h, held)
        if not SH.one_at_a_time(w, both["left"], both["right"]):
            return None
        return "right" if self._front == "left" else "left"

    def _drag_cap(self, side: str) -> int:
        """3A: the widest a side panel can be dragged while both are open: both panels and the 3D view's need still
        fit, so a drag never makes the layout collapse the other panel. Round 3 (B60-SIDEWAYS): both as drawn
        (_both_widths); the right panel is drawn at least its page and the bar (_least), so where that is wider than
        the room, it is dragged at most to the room less the bar. Round 5: the other panel also where it is held
        (_held)."""
        other = "right" if side == "left" else "left"
        w, h = self.viewport_size()
        if side not in SIDES or self.collapsed(other) or w < fit.HEADER_KNOWN_PX or h <= 0:
            return 1 << 30
        room = w - 2 * SH.SPLITTER_PX - SH.center_need(w) - self._both_widths(w, h, SIDES)[other]
        return int(room - VBAR_PX if side == "right" and fit.right_least_px(room) > room else room)

    def _editing(self, side: str) -> bool:
        """A text field of this side panel is being edited (core/shortcuts.FOCUS)."""
        return any(FOCUS.editing(p) for p in SIDE_FIELDS.get(side, ()))

    def _enforce(self):
        """3A after a new size or a new content width: collapse the side panel that does not fit, or show it again
        where both fit. Never while one of its fields is being edited (checked again every frame until it ends)."""
        target = self._target()
        if target == self._auto:
            return
        here = (round(self.viewport_size()[0]), self._step())
        if target is None:
            if self._no_restore == here:
                return                                  # shown again here before, and it did not fit
            self._restored = here
        else:
            if self._auto is None and self._restored == here:
                self._no_restore = here                 # it was just shown again here and does not fit
            if self._editing(target):
                self._wait_for_edit()
                return
        was = self._coll()
        self._auto = target
        self._moves(was)

    def _wait_for_edit(self):
        if self._edit_sub is not None:
            return
        import omni.kit.app
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._edit_sub = stream.create_subscription_to_pop(lambda e: self._edit_tick(), name="mybots.studio.layout_3a")

    def _edit_tick(self):
        """One frame later: the edit that held a 3A collapse back has ended, or check again at the next frame."""
        target = self._target()
        if target is not None and target != self._auto and self._editing(target):
            return
        self._edit_sub = None
        self._enforce()

    # ------------------------------------------------------------------ per screen
    def refresh(self):
        """Panel titles after a screen change; the developer-mode gap above the side panels; each open side panel drawn
        again (round 3: _draw; round 4: for the content Kit sent last, until Kit sends this screen's content if its size
        differs; round 5: a shorter title starts no hold, _draw); 3A for this screen."""
        for side in ("left", "right"):
            if side in self._title:
                self._title[side].text = bar_title(side, self._step())
            if side in self._gap:
                self._gap[side].height = ui.Pixel(DEV_TOOLBAR_GAP if self._developer() else 0)
            if side in self._fit and not self.collapsed(side) and not (self.anim is not None and self.anim.busy):
                self._draw(side, self._fit[side])
        self._enforce()                                 # 3A: this screen's panels may fit, or not

    def destroy(self):
        self._edit_sub = None
        for h in self.hosts.values():
            h.destroy()
        self.root.clear()


class LayoutSettings:
    """A small floating window (opened from the top bar): exact panel sizes in px, collapsed flags, animations on / off,
    reset. Every number typed here is clamped to PANEL_LIMITS and remembered in the prefs file."""

    def __init__(self, layout: StudioLayout, prefs: UiPrefs, save_prefs: Callable[[], None]):
        self.layout, self.prefs, self._save = layout, prefs, save_prefs
        self.win = ui.Window("Layout", width=LAYOUT_W, height=LAYOUT_H, visible=False,
                             flags=ui.WINDOW_FLAGS_NO_SCROLLBAR | ui.WINDOW_FLAGS_NO_DOCKING)
        self.win.frame.style = theme.style()
        # hidden (toggle or the window's own close button, _ui.pyi:11771 set_visibility_changed_fn) while a field is
        # edited: no end_edit may come, so the shortcut router is told here (review nit)
        self.win.set_visibility_changed_fn(lambda visible: None if visible else FOCUS.clear("layout:"))
        layout.listeners.append(self._changed)
        self._pending = False

    def toggle(self):
        self.win.visible = not self.win.visible
        if self.win.visible:
            self.build()
        else:
            FOCUS.clear("layout:")

    @property
    def open(self) -> bool:
        """The Layout window is shown (the keyboard shortcuts then act only on it: Esc closes it, D1)."""
        return bool(self.win.visible)

    def close(self):
        if self.win.visible:
            self.toggle()

    def _changed(self):
        if self._pending or not self.win.visible:
            return
        self._pending = True
        from ..views import defer

        def run():
            self._pending = False
            self.build()
        defer(run)

    def build(self):
        from ..core.ui_state import PANEL_LIMITS
        p = self.prefs
        FOCUS.clear("layout:")                          # keyboard shortcuts: the fields are rebuilt
        self.win.frame.clear()
        with self.win.frame:
            with ui.ZStack():
                ui.Rectangle(name="panel")
                with ui.VStack(spacing=theme.SPACE["s2"], height=0):
                    ui.Spacer(height=theme.SPACE["s1"])
                    with ui.HStack(height=theme.SIZE["row"]):
                        ui.Spacer(width=theme.SPACE["s3"])
                        ui.Label("Panel sizes", name="heading")
                    for side, title in (("left", "Left panel"), ("right", "Right panel"), ("bottom", "Bottom panel")):
                        lo, hi = PANEL_LIMITS[side]
                        with ui.HStack(height=theme.SIZE["row"], spacing=theme.SPACE["s2"]):
                            ui.Spacer(width=theme.SPACE["s3"])
                            ui.Label(title, name="label", width=110)
                            f = ui.IntField(name="number", width=64, tooltip=f"{lo}-{hi} px")
                            track_field(f, f"layout:{side}")
                            f.model.set_value(int(p.panels[side]["size"]))
                            f.model.add_end_edit_fn(lambda m, s=side: self.layout.set_size(s, m.get_value_as_int()))
                            ui.Label("px", name="unit", width=24)
                            cb = W.checkbox()
                            hidden = getattr(self.layout, "collapsed", None)       # as drawn (3A: also by itself)
                            cb.model.set_value(not (hidden(side) if hidden is not None else p.panels[side]["collapsed"]))
                            cb.model.add_value_changed_fn(lambda m, s=side: self.layout.set_collapsed(s, not m.get_value_as_bool()))
                            ui.Label("shown", name="caption")
                    with ui.HStack(height=theme.SIZE["row"], spacing=theme.SPACE["s2"]):
                        ui.Spacer(width=theme.SPACE["s3"])
                        cb = W.checkbox()
                        cb.model.set_value(bool(p.animations))
                        cb.model.add_value_changed_fn(lambda m: self._animations(m.get_value_as_bool()))
                        ui.Label("Animations (100-250 ms; off = instant)", name="body")
                    with ui.HStack(height=theme.SIZE["control"], spacing=theme.SPACE["s2"]):
                        ui.Spacer(width=theme.SPACE["s3"])
                        ui.Button("Reset layout", name="secondary", width=120, clicked_fn=self.layout.reset)
                        ui.Label("The 3D view's render size never changes.", name="muted")

    def _animations(self, on: bool):
        self.prefs.animations = bool(on)
        self._save()
