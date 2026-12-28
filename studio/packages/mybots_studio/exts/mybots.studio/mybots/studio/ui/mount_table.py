"""The mount table of the Sensors (and Coverage) screen, in the left overlay panel (docs/ui/UI_REDESIGN_PROTOTYPE.md
section 3.2).

Columns: icon (the sensor type's icon in its fixed colour; a filled bar when a sensor is on the mount), mount name,
chosen sensor ("-" when empty), rate (right-aligned, always with its unit; the tooltip names its source) and status
(icon plus the word: ok / warning / error / BLIND / REFUSED / info only / empty). Only the vehicle's design mounts are
listed (OR68: ``AppState.mount_groups``); mount positions are never editable here.

Filter: a search field that filters as you type (only the list is rebuilt, so the field keeps the keyboard) plus
chips (sensor type, has sensor, has problems). Sort: click a column header (again: the other direction); "Flat"
sorts across the groups. Filter and sort are pure functions (``core/ui_state``) and are remembered in the prefs file.

Rows are Rectangle + InvisibleButton (the Studio's existing row pattern, S/views.py:266-281): hover, pressed and
selected states come from the theme. A click selects the mount AT ONCE, as the classic row did (S/views.py:286
``clicked_fn=lambda _m=mid: st.select(_m)``); the table itself is rebuilt one frame later by LeftPanel's own deferred
build (S/views.py:162), so the clicked button is never deleted inside its own click. Second fix round 2026-12-19
(item 2, user: "the target is the old UI's 1 frame per click"): the row click used to go through ``views.defer``
first (F7) and then LeftPanel deferred again, two hops where the classic row had one; the proof measured 3 frames
(fastest 96.2-100.3 ms) against 1 (30.6-31.3 ms) (out_2026-12-19/REPORT.txt:52). ``click_frames`` records, for each
row click, the Kit updates from the click to the table rebuilt with that selection (instrumentation; unit test
tests/unit/test_ui_click_frames.py counts the hops offline). A TreeView was
planned (design doc 3.2); the row pattern was kept instead because its selection is AppState's own selection and it is
the pattern the Kit UI tests already click (NOT CONFIRMED until a Kit run either way).
"""
from __future__ import annotations

from typing import Callable, Dict

import omni.ui as ui

from ..core import catalogue
from ..core import sensor_words as SW
from ..core import ui_state as U
from . import fit
from . import theme
from . import widgets as W

ICON_W = 26
# The status and rate column widths come from core/ui_state.status_col_px / rate_col_px over ALL the vehicle's rows
# (stable while filtering; fix round 2026-12-19, defect 6), scaled to the theme's text (UI pass step B, 3.5: core
# estimates them for the former 14 px text). The mount and sensor columns share the rest, MOUNT_SHARE : 1 (UI pass
# step B: at 18 px the longest mount name, the "Coming in v0.3.0" status and the rate leave no room for a sensor name
# in a 325 px panel, so a fixed mount column pushed the row past the panel's edge); both elide, the full name on hover.
MOUNT_SHARE = 2
TYPE_COL_PX = ICON_W + 22                   # the header's "Type" sort button (18 px text and padding)
FOCUS_KEY = "mount_table:"
CLICK_LOG = 50
# empty sensor / rate cell: ASCII (the UI font has no U+2014; it drew "?"). UI pass step D (3.1 b, the lead's order
# item 2): no typed "-" in an empty cell; the cell is empty (its tooltip still says "no sensor on this mount")
EMPTY_CELL = ""
# Point-2 find 13 (2026-12-27, writer P2R item 3; the grid at 104a903): since Bug 60 the left panel scrolls its content
# inside the panel, and the list took only the height left under the heading, filter, chips and column headings: 0 px
# in small windows at large UI scales (normal 1420x686 at 175 %, Coverage 1440x776 at 200 %, Developer mode 1420x686 at
# 100 % ...), so no row showed and the panel's scroll never reached one. Its least height is now a group's title row and
# one whole row under it (the list's spacing between them): the panel scrolls to it there. Where the list has that room
# or more, it takes the room left as before.
TITLE_ROW_PX = theme.SIZE["icon"] + 4                # a group's title row in build_list
LIST_MIN_PX = TITLE_ROW_PX + 1 + W.ROW_PX            # 53
# Point-2 find 13 (the same item): the table is built again on every selection (views.LeftPanel), and its list then
# started at its top, so a row chosen with Up / Down (or in the 3D view) below the list's visible part, or below the left
# panel's, was selected out of sight. After a build the selected row is now watched for up to FOLLOW_FRAMES frames, as
# the sensor list's highlighted row (ui/sensor_picker._follow): the list, then the panel, scrolls just enough to show it.
FOLLOW_FRAMES = 30
FOLLOW_TOL_PX = 1.0


def _num(v):
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else None


def _place(row, sc):
    """(scroll position, the row's top and bottom in the content of scrolling frame `sc`, the height of sc's visible
    part, cut at the app window's bottom) as omni.ui last drew them; None while the row or sc has no place yet (no
    height, or still at x 0, where omni.ui keeps a widget it never drew)."""
    from .sensor_picker import _window
    try:                                    # read directly (no attribute names as strings: the Sensors text scan)
        rh, rx, ry = _num(row.computed_height), _num(row.screen_position_x), _num(row.screen_position_y)
        sy, fy, fh = _num(sc.scroll_y), _num(sc.screen_position_y), _num(sc.computed_height)
    except AttributeError:
        return None
    if None in (rh, rx, ry, sy, fy, fh) or rh <= 0 or fh <= 0 or rx <= 0:
        return None
    win = _window()
    fh = fh if win is None else min(fh, win[1] - fy)
    top = ry - fy + sy
    return sy, top, top + rh, fh


def update_number():
    """The Kit update (frame) counter (omni.kit.app IApp.get_update_number, _app.pyi:169); None outside Kit."""
    try:
        import omni.kit.app
        return int(omni.kit.app.get_app().get_update_number())
    except Exception:                           # noqa: BLE001  (instrumentation only)
        return None


class MountTable:
    def __init__(self, state, prefs, save_prefs: Callable[[], None]):
        self.state, self.prefs, self._save = state, prefs, save_prefs
        self.frame = None                       # the frame the table was last built into (LeftPanel's frame)
        self.list_frame = None
        self.filter_field = None
        self._rows: Dict[str, ui.Widget] = {}   # mount -> its InvisibleButton (UI tests: row_widgets())
        self._order = []
        self._widths = None                     # (mount px, status px, rate px) of the last build_list
        self._list_scroll = None                # the list's scrolling frame (build_list)
        self.panel_scroll = None                # the left panel's scrolling frame (views.LeftPanel; None: not known)
        self._gen = 0                           # builds, newest last (_follow)
        self.controls = {}
        # instrumentation (second fix round 2026-12-19, item 2): Kit update numbers from a row click to the table rebuilt
        # with that selection (newest last, at most CLICK_LOG); None entries: the update number was not available
        self.click_frames = []
        self._click_at = None                   # (mount, update number at the click)

    # ------------------------------------------------------------------ hooks (tests, shortcuts)
    def row_widgets(self):
        """{mount: clickable widget} of the rows as drawn (tests/studio/ui_capture_compare.py)."""
        return dict(self._rows)

    def order(self):
        """The mount ids in the order the table shows them (Up / Down shortcuts)."""
        return list(self._order)

    def focus_filter(self):
        if self.filter_field is not None:
            self.filter_field.focus_keyboard()

    @property
    def table_prefs(self) -> dict:
        return self.prefs.table

    # ------------------------------------------------------------------ build
    def build(self):
        """Build into the current frame context (LeftPanel.build opens its frame first)."""
        W.FOCUS.clear(FOCUS_KEY)                # fields are rebuilt: a destroyed field never sends end_edit
        st, t = self.state, self.table_prefs
        self.controls = {}
        with ui.VStack(spacing=theme.SPACE["s1"]):
            with ui.VStack(height=0, spacing=theme.SPACE["s0"]):   # UI pass step B: the line under the heading
                ui.Label(f"Mounts ({len(st.vehicle.selectable)})", name="heading", width=0)
                ui.Label(f"vehicle {st.pinned_vehicle_tag}: design mounts, positions fixed", name="muted", width=0,
                         tooltip="The design mounts of the vehicle release; their positions cannot be changed.")
            self.filter_field = W.search_field(FOCUS_KEY + "filter", t.get("query", ""), "filter mounts or sensors ...",
                                               self._set_query, on_end=lambda v: self._save())
            self.controls["filter"] = self.filter_field
            self._chips()
            self._header()
            ui.Rectangle(name="divider", height=1)
            self.list_frame = ui.Frame()
        self.build_list()
        self._follow()

    def _chips(self):
        t = self.table_prefs
        with ui.HStack(height=theme.SIZE["control"] - 4, spacing=theme.SPACE["s1"]):
            for key, title in U.TYPE_CHIPS:
                coming = key in U.COMING_CHIPS                # B4: disabled, "Coming in v0.3.0"
                b = ui.Button(title, name="segment", width=0, enabled=not coming,
                              clicked_fn=lambda k=key: self._toggle_chip(k),
                              tooltip=catalogue.COMING_TEXT if coming else
                              f"Only {title.lower()} mounts / sensors (several type chips: any of them)")
                b.checked = key in (t.get("chips") or []) and not coming
                theme.dim_if_unavailable(b)                   # "Coming in v0.3.0": the unavailable look
                self.controls[f"chip_{key}"] = b
            ui.Spacer()
        with ui.HStack(height=theme.SIZE["control"] - 4, spacing=theme.SPACE["s1"]):
            for key, title in U.FLAG_CHIPS:
                b = ui.Button(title, name="segment", width=0, clicked_fn=lambda k=key: self._toggle_chip(k))
                b.checked = key in (t.get("chips") or [])
                self.controls[f"chip_{key}"] = b
            ui.Spacer()
            b = ui.Button("Flat", name="segment", width=0, clicked_fn=self._toggle_flat,
                          tooltip="Sort across the groups (off: sort inside each group)")
            b.checked = bool(t.get("flat"))
            self.controls["flat"] = b

    def _col_px(self):
        """(mount column, status column px, rate column px) for the whole vehicle (core/ui_state, scaled to the theme's
        text): the mount column is a share of the free width (MOUNT_SHARE : 1 with the sensor column)."""
        rows = U.mount_rows(self.state)
        _mount, status, rate = U.mount_col_px(rows), U.status_col_px(rows), U.rate_col_px(rows)
        return ui.Fraction(MOUNT_SHARE), fit.from_core_px(status), fit.from_core_px(rate)

    def _header(self):
        t = self.table_prefs
        mount_w, status_w, rate_w = self._col_px()
        widths = {"icon": TYPE_COL_PX, "mount": mount_w, "sensor": None, "rate": rate_w + theme.SPACE["s1"],
                  "status": status_w}
        with ui.HStack(height=theme.SIZE["icon"] + 2, spacing=theme.SPACE["s0"]):
            for key, title in U.COLUMNS:
                active = t.get("sort_key") == key
                kw = {} if widths[key] is None else dict(width=widths[key])
                with ui.HStack(**kw):
                    b = ui.Button(title, name="ghost", clicked_fn=lambda k=key: self._sort(k),
                                  tooltip=f"Sort by {title.lower()} (click again: other direction)")
                    b.selected = active
                    self.controls[f"sort_{key}"] = b
                    if active:
                        W.icon("tool_sort_asc" if t.get("ascending", True) else "tool_sort_desc", 14)

    def build_list(self):
        """Only the rows (filter typing keeps the field's keyboard focus)."""
        if self.list_frame is None:
            return
        st, t = self.state, self.table_prefs
        groups = U.table(st, t.get("query", ""), t.get("chips") or [], t.get("sort_key", "mount"),
                         t.get("ascending", True), bool(t.get("flat")))
        self._order = U.shown_order(groups)
        self._log_click()
        self._rows = {}
        self._widths = self._col_px()
        self.list_frame.clear()
        with self.list_frame, ui.ZStack():
            ui.Spacer(height=ui.Pixel(LIST_MIN_PX))     # point-2 find 13: the list's least height (above)
            self._list_scroll = ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF)
            with self._list_scroll:
                with ui.VStack(height=0, spacing=1):
                    if not groups:
                        ui.Label("No mount matches the filter.", name="muted", height=W.ROW_PX)
                    for title, rows in groups:
                        if title:
                            with ui.HStack(height=TITLE_ROW_PX):
                                ui.Spacer(width=theme.SPACE["s1"])
                                ui.Label(f"{title} ({len(rows)})", name="column")
                        for r in rows:
                            self._row(r)

    def _row(self, r: U.MountRow):
        st = self.state
        sel = r.mount == st.selected_mount
        icon_name = U.ROW_ICON.get(r.color_key, "status_info")
        s_icon, s_style, s_word = U.STATUS_LOOK[r.status]
        # UI pass step D (3.8, "v0.3.0 entries dimmer"): a "Coming in v0.3.0" row (radar mounts, ultrasonic heads) has
        # its texts in the unavailable grey (Label::greyed_text, as the picker's greyed entries; was text.muted) and its
        # info icon in the disabled tint (as the picker's greyed icons); its type icon and bar have that grey already.
        # Same words and size; the row still selects its mount and shows its information.
        coming = r.status == "info only"
        if coming:
            s_style = theme.DIM_TEXT
        color_key = r.color_key if r.color_key in theme.SENSOR_COLOR else "radar"
        mount_w, status_w, rate_w = self._widths or self._col_px()

        dev = SW.developer(self.state)                   # brand pass part B: the mount id and raw sources

        def content():
            ui.Spacer(width=theme.SPACE["s1"])
            with ui.HStack(width=ICON_W, spacing=theme.SPACE["s0"]):
                with ui.VStack(width=4):                   # filled when a sensor is on the mount, outline when empty
                    ui.Spacer(height=5)
                    ui.Rectangle(name=f"sensor_{color_key}" if r.sensor_type else f"sensor_{color_key}_empty", width=4)
                    ui.Spacer(height=5)
                W.icon(icon_name, theme.SIZE["icon_small"])
            ui.Spacer(width=theme.SPACE["s1"])
            name_label = ui.Label(r.human_name, name="muted" if r.status == "info only" else "body", width=mount_w,   # B4: grey
                     elided_text=True, tooltip=(f"{r.human_name} ({r.mount})" if dev else r.human_name))   # S36
            if coming:
                name_label.name = theme.DIM_TEXT            # UI pass D: dimmer than the muted grey of B4
            # fix round 2026-12-25 (the user: "At 1600 wide, greyed-out radar names in the mount list are shortened
            # ("Front ...e radar") although there is room"): a mount without a sensor (an empty cell) gives its sensor
            # column to the name (width 0); a mount with a sensor keeps the shares (MOUNT_SHARE : 1)
            ui.Label(r.sensor_name or EMPTY_CELL, name="secondary" if r.sensor_name else (theme.DIM_TEXT if coming else "muted"),
                     elided_text=True, **({} if r.sensor_name else {"width": 0}),
                     tooltip=(f"{r.sensor_id}: {r.sensor_name}" if r.sensor_id else "no sensor on this mount"))
            ui.Label(r.rate_text if r.rate_hz is not None else EMPTY_CELL,
                     name=(theme.DIM_NUMBER if coming else "number") if r.rate_hz is not None else
                     (theme.DIM_TEXT if coming else "muted"), width=rate_w,
                     tooltip=SW.rate_source_text(r.rate_source, dev) if r.rate_source else "no sensor, no rate")  # S38
            ui.Spacer(width=theme.SPACE["s1"])
            with ui.HStack(width=status_w, spacing=theme.SPACE["s1"], tooltip=r.status_text or s_word):
                if s_icon:
                    status_icon = W.icon(s_icon, 14)
                    if coming:
                        status_icon.enabled = False          # Image::icon_<name>:disabled, as the picker's greyed icons
                else:
                    ui.Spacer(width=14)
                ui.Label(s_word, name=s_style, width=0, tooltip=r.status_text or s_word)
                if r.blind and r.status != "BLIND":          # BLIND stays visible next to REFUSED / error
                    ui.Label("BLIND", name="blind", width=0, tooltip=r.status_text)
            ui.Spacer(width=theme.SPACE["s1"])

        btn = W.click_row(W.ROW_PX, sel, lambda m=r.mount: self._select(m),
                          tooltip=U.row_tooltip(r),        # full sensor name + problem (user 2026-12-19)
                          build=content, tooltip_beside_px=self._tooltip_x())
        self._rows[r.mount] = btn

    def _follow(self):
        """Point-2 find 13 (FOLLOW_FRAMES): after a build, watch the selected row for up to FOLLOW_FRAMES frames. Once two
        frames in a row give it the same place in a scrolling frame (a place read in the frame after a scroll can still
        be the old one), that frame scrolls just enough to show it whole: its top at the frame's top when it is above
        (or taller than the visible part), its bottom at the bottom when it is below. The list first, then the left
        panel. Nothing moves where it is shown whole already; a newer build stops the watch."""
        from ..views import defer
        self._gen += 1
        gen, row = self._gen, self._rows.get(self.state.selected_mount)
        frames = [f for f in (self._list_scroll, self.panel_scroll) if f is not None]
        if row is None or not frames:
            return
        w = {"prev": None, "left": FOLLOW_FRAMES}

        def tick():
            if gen != self._gen:
                return
            for k, sc in enumerate(frames):
                at = _place(row, sc)
                if at is None:
                    break                                       # not drawn yet
                sy, top, bottom, fh = at
                if top >= sy - FOLLOW_TOL_PX and (bottom <= sy + fh + FOLLOW_TOL_PX or top <= sy + FOLLOW_TOL_PX):
                    continue                                    # whole here: the next frame
                prev, w["prev"] = w["prev"], (k, sy, top)
                if prev is not None and prev[0] == k and abs(prev[1] - sy) < 0.5 and abs(prev[2] - top) <= FOLLOW_TOL_PX:
                    sc.scroll_y = top if top < sy or bottom - top > fh else bottom - fh
                    w["prev"] = None
                break
            else:
                return                                          # whole in the list and in the panel
            w["left"] -= 1
            if w["left"] > 0:
                defer(tick)
        defer(tick)

    def _tooltip_x(self) -> float:
        """Row tooltips open at the left panel's right edge (its remembered width, core/ui_state.UiPrefs.panels), beside
        the rows, never over them (second fix round 2026-12-19, item 3)."""
        try:
            return float(self.prefs.panels["left"]["size"]) + theme.SPACE["s2"]
        except (AttributeError, KeyError, TypeError, ValueError):
            return 0.0

    # ------------------------------------------------------------------ actions
    def _select(self, mount: str):
        """A row click: select now (no ``defer``). Every listener that deletes widgets defers its own rebuild
        (LeftPanel S/views.py:162, Inspector :298-300, the overlay extension.py _on_event, the bottom panel's schedule),
        so the clicked button survives its click, as the classic row's did."""
        self._click_at = (mount, update_number())
        self.state.select(mount)

    def _log_click(self):
        """Called by build_list: the first rebuild that shows the clicked mount as selected closes the click."""
        if self._click_at is None or self.state.selected_mount != self._click_at[0]:
            return
        n0, n1 = self._click_at[1], update_number()
        self.click_frames.append(None if n0 is None or n1 is None else n1 - n0)
        del self.click_frames[:-CLICK_LOG]
        self._click_at = None

    def _set_query(self, q: str):
        self.table_prefs["query"] = q[:200]
        self.build_list()

    def _toggle_chip(self, chip: str):
        U.toggle_chip(self.table_prefs, chip)
        self._save()
        self._rebuild()

    def _toggle_flat(self):
        self.table_prefs["flat"] = not self.table_prefs.get("flat")
        self._save()
        self._rebuild()

    def _sort(self, key: str):
        U.toggle_sort(self.table_prefs, key)
        self._save()
        self._rebuild()

    def _rebuild(self):
        """Header and chips change their selected state: rebuild the whole table one frame later (never inside the
        click that caused it)."""
        from ..views import defer
        if self.frame is None:
            defer(self.build_list)
            return

        def run():
            self.frame.clear()
            with self.frame:
                self.build()
        defer(run)
