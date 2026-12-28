"""The sensor picker card of the Sensors settings panel (docs/ui/UI_REDESIGN_PROTOTYPE.md section 3.4).

- **Camera mounts:** the supported camera profiles (``config/supported_cameras.json``), **roof lidar:** the supported
  lidar profiles (``config/supported_lidars.json``), grouped as before (``core/catalogue.build``: vendors largest
  first, then Examples "(NVIDIA test configurations, not products)").
  Each variant row: name, lens tag, and the profile's numbers with units (UNKNOWN when missing).
- **No greyed-out rows** (fix round 2026-12-26, Bug 30 / Q7, the owner: "Yes, remove them there."): the list is
  built only on camera and lidar mounts (``ui/sensor_settings``: a radar mount or an ultrasonic head shows its own
  greyed-out type, "Coming in v0.3.0", and no list), so the greyed "Ultrasonic (NVIDIA RTX Acoustic)" and "Radar"
  rows, which could never go on such a mount, are not drawn in it any more (they were, under the profiles, since the
  user decision of 2026-12-22). A greyed entry is not in the keyboard order (``_order`` holds profiles only) and
  ``AppState.pick`` refuses one whatever the route.
- **Lidar view note** (user decision 2026-12-22; ``AppState.view_note``, ``catalogue.model_view_note``; the data
  file ``data/lidar_view_notes.json``): where the classic picker shows it. A model whose variants all carry the same
  note shows it once, as the first row inside the model's frame (so only when that frame is open); a single-variant
  model shows it under its row. A label only: it has no action and never takes a row's click away. Whether the note
  is also shown under a model row that is still collapsed is the user's pending decision: one line,
  ``NOTE_ON_COLLAPSED_MODEL_ROW`` below (False = as the classic picker).
- Choosing = ``AppState.pick(mount, profile, via)``, integration's one activation path (it assigns and closes the
  picker; it refuses a greyed entry whatever the route). A refused choice (not in this version, one lidar per rig,
  type-to-mount rule) shows AppState's own message in the card.
- Keyboard (fix round 2026-12-27, Bug 12, owner message 21): the list opens with Up / Down (highlight), Enter
  (chooses) and Esc (closes) working (``core/shortcuts``); nothing gives the search box the keyboard. A click in the box
  starts a search and the letters filter; while the cursor is in the box Kit's field keeps every key, so a result is
  chosen with the mouse there; the first Esc ends the typing and the keys then work on the filtered list. Kit's field
  puts its text back to what it was before the click on that Esc; the typed text is put back (``_keep_typed_text``).
- The highlighted row in view (fix round 2026-12-26, Bug 7; the owner's D1 "Keys act only on what is in front and
  visible"): after every Up / Down and every build of the list (opened, reopened, rebuilt) the panel scrolls just
  enough to show the highlighted row whole (``_follow``). Enter chooses it only when it was shown whole at the
  Enter's key press (the owner, message 18 of 2026-12-26: "Enter must never choose a row that the user could not see
  when the key was pressed"; ``choose_highlighted``); otherwise nothing is chosen and a row not in view is brought into
  view again, so the next Enter chooses it. Review F2 (2026-12-27): "shown whole" means whole inside the visible part
  of the panel's scrolling part AND inside the app window (its bottom and right edges, ``_window``): where the
  scrolling part reaches past the window (Kit measured it 892 pt tall in a 443 pt window at 1440 x 776, 175 %), a row
  below the window's bottom edge is not shown, and the watch scrolls the highlighted row into the window when it can.

Style names only (``ui/theme.py``).
"""
from __future__ import annotations

from typing import Optional

import omni.ui as ui

from ..core import catalogue
from ..core import sensor_panel as P
from ..core import sensor_words as SW
from ..core.plain_words import plain
from . import theme
from . import widgets as W
from .help_overlay import LIST_RULE
from .mount_table import update_number

FOCUS_KEY = "sensor_picker:"
# The user's pending decision (2026-12-22): show a model's shared lidar view note also while the model row is
# collapsed? False = as the classic picker (the note is the first row INSIDE the model's frame, seen once it is
# opened). True = the same note is also drawn directly under the collapsed model row and hidden while the frame is
# open (so it is never shown twice). This line is the whole change.
NOTE_ON_COLLAPSED_MODEL_ROW = False
# Bug 7 (above): how long the picker watches its highlighted row after a build, and how close to the panel's edge a row
# may come and still count as inside (one frame per update: about half a second at 60 frames a second)
FOLLOW_FRAMES = 30
FOLLOW_ASK_AFTER = 3                               # frames without a place on the screen: omni.ui scrolls to the row
VIEW_TOL_PX = 1.0
# The numbers of a variant row ("122.84 x 31.65 deg, 250 m"). Fix round 2026-12-25 (the review of e382959, point 1:
# "360 x 42.4...eg, 170 m" at the 18 px text of UI pass step B; the user: "never shorten a number"): drawn whole at
# their own width (width 0, at the row's right end); the model's name gives way. Before: a 148 px column, elided.


def _window():
    """Review F2 (2026-12-27): the app window's width and height in points, the units of the widgets' screen positions
    (omni.ui Workspace.get_main_window_width / _height: "in points"; omni.appwindow gives pixels); None where Kit gives
    no size (offline): the rows are then checked against the panel's scrolling part only."""
    try:
        size = (ui.Workspace.get_main_window_width(), ui.Workspace.get_main_window_height())
    except Exception:                                   # noqa: BLE001
        return None
    if all(isinstance(v, (int, float)) and not isinstance(v, bool) and v > 0 for v in size):
        return float(size[0]), float(size[1])
    return None


def _visible_px(sc) -> float:
    """The height of the scrolling part's visible part on the screen: its own height, cut at the app window's bottom
    edge where it reaches past it (review F2)."""
    fh, win = float(sc.computed_height), _window()
    return fh if win is None else min(fh, win[1] - float(sc.screen_position_y))


class SensorPicker:
    def __init__(self, state):
        self.state = state
        self.query = ""
        self.mount: Optional[str] = None
        self.highlight = None                      # the highlighted variant (a Profile; never a greyed entry)
        self.error = ""
        self.list_frame = None
        self.search = None
        self.controls = {}                         # widgets by name; "note_model_<model>" / "note_<source>_<name>" are
                                                   # the lidar view note rows as drawn (the Kit screenshot job scrolls
                                                   # them into view; nothing here acts on them)
        self._order = []                           # keyboard order: profiles only
        self.greyed = []                           # Bug 30 / Q7: no greyed row is drawn in the list (the Kit
        self.greyed_widgets = []                   # screenshot job reads both; they stay empty)
        self.scroll = None                         # Bug 7: the scrolling part of the settings panel around the list
                                                   # (set by SensorSettings.build)
        self._frames = []                          # Bug 7: the group and model frames of the list as drawn
        self._seen = None                          # Bug 7: (key, top, bottom, panel width, frames) of the highlighted
                                                   # row, seen whole in the panel after the list's last build
        self._gen = 0                              # Bug 7: the build of the list the watch belongs to
        self._watch = None                         # review B4: (build, state) of the latest watch of the row
        self._built = ()                           # Bug 58: which frames of the list were closed when it was built
        self._typing = None                        # owner message 21: the search box's edit (_keep_typed_text)

    # ------------------------------------------------------------------ state
    def _reset_for(self, mount):
        if mount != self.mount:
            self.mount, self.query, self.highlight, self.error = mount, "", None, ""

    def _key(self, x):
        return (x.source, x.type, x.name) if x is not None else None

    # ------------------------------------------------------------------ build (inside the settings panel)
    def build(self, mount: str):
        W.FOCUS.clear(FOCUS_KEY)
        self._typing = None                        # the search box built again: its edit starts anew
        self._reset_for(mount)
        st = self.state
        typ = st.picker_type(mount)
        count, note = P.picker_counts(st, typ)
        dev = SW.developer(st)                      # Bug 42: Developer mode runs no shortcut, so no text names one
        self.controls = {}
        with ui.ZStack(height=0):
            ui.Rectangle(name="popup")
            with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
                ui.Spacer(height=theme.SPACE["s2"])
                with ui.HStack(height=theme.SIZE["control"]):
                    ui.Spacer(width=theme.SPACE["s2"])
                    # no placeholder on a mount with nothing to choose (a radar mount, an ultrasonic head): nothing
                    # can be found there, and the classic picker shows none (review 2026-12-22, nit 6)
                    self.search = W.search_field(FOCUS_KEY + "search", self.query,
                                                 f"search {typ} sensors ..." if count else "", self._set_query)
                    self.controls["search"] = self.search
                    self._keep_typed_text(self.search)
                    ui.Spacer(width=theme.SPACE["s1"])
                    ui.Button("", name="icon_tool_collapse_down", width=theme.SIZE["control"],
                              height=theme.SIZE["control"], tooltip="Close the picker" if dev else "Close the picker (Esc)",
                              clicked_fn=lambda: st.set_picker(False))
                    ui.Spacer(width=theme.SPACE["s2"])
                with ui.HStack(height=0):
                    ui.Spacer(width=theme.SPACE["s3"])
                    with ui.VStack(height=0):
                        if count:                           # as the classic picker: no count line with no profile
                            # owner message 21 point 2 ("The help, the hints in the list and the guide must say
                            # exactly this"): the hint states the help's LIST_RULE in short form, all four points (the
                            # keys work; click the box to search; while typing, the mouse chooses; Esc ends the typing,
                            # then the keys work on the filtered list), the four sentences whole on hover. It wraps,
                            # never cut; the rows below it move down (the lead, 2026-12-27: message 21 point 2 is the
                            # later rule for this text). Developer mode runs no shortcut (Bug 42): how to search, no
                            # key named
                            ui.Label(f"{count} - click and type" if dev else
                                     f"{count} - Up / Down, Enter chooses, Esc closes. Click the box to search; while "
                                     "typing, choose with the mouse; Esc ends the typing, then the keys work on the "
                                     "filtered list.", name="muted", word_wrap=True,
                                     **({} if dev else {"tooltip": LIST_RULE}))
                        ui.Label(plain(note), name="muted", word_wrap=True)     # C4: plain words on screen
                    ui.Spacer(width=theme.SPACE["s2"])
                self.list_frame = ui.Frame(height=0)
                ui.Spacer(height=theme.SPACE["s2"])
        self.build_list()

    def build_list(self):
        if self.list_frame is None or self.mount is None:
            return
        st, mount = self.state, self.mount
        typ = st.picker_type(mount)
        # only the rows are rebuilt: forget the handles of the rows drawn before (a filter can remove a row; its note
        # handle must not stay in the dict - review 2026-12-22 of 337ed76, nit 11); the search field is kept
        self.controls = {k: v for k, v in self.controls.items() if k == "search"}
        self._frames = []
        self.list_frame.clear()
        with self.list_frame:
            with ui.HStack(height=0):
                ui.Spacer(width=theme.SPACE["s2"])
                with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
                    if self.error:
                        ui.Label(self.error, name="error", word_wrap=True)
                    self._groups(mount, typ)
                ui.Spacer(width=theme.SPACE["s2"])
        self._follow()

    # ------------------------------------------------------------------ camera / lidar
    def _groups(self, mount, typ):
        st = self.state
        s = st.sensor_on(mount)
        cur = st.profile_of(s) if s else None
        groups = catalogue.build(st.profiles, typ, self.query)
        self._order = P.picker_order(groups)
        if not groups:
            if catalogue.offered(st.profiles, typ):          # a filter that matches nothing (not: nothing to choose)
                ui.Label(f"No {typ} profile matches '{self.query}'.", name="muted", word_wrap=True)
            return
        hk = self._key(self.highlight)
        for g in groups:
            contains = any(self._key(p) in (self._key(cur), hk) for m in g.models for p in m.variants)
            # S6 (brand pass part B): "{title} - 3 models, 7 variants" (was "... - 3 models / 7")
            title = (f"{P.group_title(g)} - {len(g.models)} model{'s' if len(g.models) != 1 else ''}, "
                     f"{g.count} variant{'s' if g.count != 1 else ''}")
            # the header's title is elided with the full title as its tooltip (widgets.frame_header): the default
            # header never shortens, and the Examples title widened the whole page (2026-12-22 shots 08 / 09a / 09b)
            group = ui.CollapsableFrame(title, collapsed=not (contains or bool(self.query)), height=0,
                                        name="warning" if g.examples else "",
                                        build_header_fn=W.frame_header(warning=bool(g.examples)))
            self._frames.append(group)
            with group:
                with ui.VStack(height=0, spacing=1):
                    for mdl in g.models:
                        if len(mdl.variants) == 1:
                            self._variant(mount, mdl.variants[0], cur, theme.SPACE["s2"])
                            continue
                        has = any(self._key(p) in (self._key(cur), hk) for p in mdl.variants)
                        shared = catalogue.model_view_note(st.vehicle, st.pinned_vehicle_tag, mount, mdl.variants)
                        closed = not (has or bool(self.query))
                        frame = ui.CollapsableFrame(f"{mdl.name}   ({len(mdl.variants)} variants)", collapsed=closed,
                                                    height=0, build_header_fn=W.frame_header())
                        self._frames.append(frame)
                        with frame:
                            with ui.VStack(height=0, spacing=1):
                                if shared:                   # the same lidar view note on every variant: shown once
                                    self.controls[f"note_model_{mdl.name}"] = self._note_row(shared, theme.SPACE["s4"])
                                for p in mdl.variants:
                                    self._variant(mount, p, cur, theme.SPACE["s4"], note=not shared)
                        if shared and NOTE_ON_COLLAPSED_MODEL_ROW:
                            outside = self._note_row(shared, theme.SPACE["s4"])
                            outside.visible = closed
                            frame.set_collapsed_changed_fn(lambda c, _w=outside: setattr(_w, "visible", bool(c)))

    def _note_row(self, text, indent):
        """A lidar view note (user decision 2026-12-22; the classic ``Inspector._view_note_row`` in the theme). A
        label only, no action: the row next to it is chosen as any other. Returns the row (a stack)."""
        row = ui.HStack(height=0)
        with row:
            ui.Spacer(width=indent)
            ui.Label(text, name="muted", word_wrap=True)
        return row

    def _variant(self, mount, p, cur, indent, note=True):
        sel = cur is not None and cur.name == p.name and cur.source == p.source
        hl = self._key(p) == self._key(self.highlight)
        tag = P.lens_tag(self.state, p)

        def content():
            ui.Spacer(width=indent)
            ui.Label(p.name, name="body", elided_text=True, tooltip=p.name)
            if tag:
                ui.Label(tag[0], name=tag[1], width=0, tooltip=(tag[0] if tag[1] == "ok" else
                                                                "lens model not yet supported: rendered as a pinhole"))
                ui.Spacer(width=theme.SPACE["s2"])
            specs = P.picker_specs(p)                     # fix round: whole, never shortened (above)
            dev = SW.developer(self.state)                 # S8: the table file and the NVIDIA asset in Developer mode
            # fix round 2026-12-26 (D8, Bug 13): a camera row shows the angles it is simulated with (picker_specs);
            # in Developer mode its hover text says so and never that they come from the profile table (the table's
            # own two values follow on the line of picker_hfov_source_line)
            simulated = dev and P.picker_camera_as_simulated(p) is not None
            ui.Label(specs, name="number", width=0,
                     tooltip=(f"{specs}\nHorizontal x vertical field of view as the camera is simulated: its lens model, "
                              f"as Isaac Sim renders it (a camera has no range)" if simulated else
                              f"{specs}\nHFOV x VFOV, range: from the profile table (data/sensor_profiles/isaac-"
                              f"{self.state.profiles.isaac_version}.json); UNKNOWN = not in the profile" if dev else
                              f"{specs}\nHorizontal x vertical field of view and range, from the NVIDIA sensor profile; "
                              f"UNKNOWN = not given in the profile.")
                             + P.picker_hfov_source_line(p, dev))
            ui.Spacer(width=theme.SPACE["s1"])

        btn = W.click_row(theme.SIZE["row"] - 4, sel or hl, lambda _p=p: self.choose(_p), build=content,
                          tooltip=f"Choose {p.name} ({p.vendor or 'generic'})")
        self.controls[f"variant_{p.source}_{p.name}"] = btn
        text = self.state.view_note(mount, p) if note else None     # after the row: the note never takes the click
        if text:
            self.controls[f"note_{p.source}_{p.name}"] = self._note_row(text, indent + theme.SPACE["s2"])

    # ------------------------------------------------------------------ actions
    def _set_query(self, q: str):
        self.query = q
        self.state.picker_query = q                # view state only (no event: the field keeps the keyboard)
        self.highlight = None
        self.build_list()

    # owner message 21 point 1: "The first Esc ends the typing, and after that the keys work on the filtered list."
    def _keep_typed_text(self, field):
        """Kit's field ends an edit on Esc by putting its text back to what it was when the edit began (Dear ImGui's
        text input cancels the edit; the lead's real-app key check, 2026-12-27: 13 of 13 trials): the value changes
        back to that text, then the edit ends. Enter or a click elsewhere end the edit with the text as it is. No key
        event reaches the app while the field is being edited, so this is how an Esc is told apart: an edit that ends
        in the frame of a change back to its first text from another text, or in the frame after it (should Kit report
        the end one frame later), ended with Esc, and that other text, the one the user typed, is put back (the list
        is filtered by it again). A text the user deleted was changed in an earlier frame: it stays deleted."""
        m = field.model
        m.add_begin_edit_fn(self._typing_began)
        m.add_value_changed_fn(self._typing_changed)
        m.add_end_edit_fn(self._typing_ended)

    def _typing_began(self, m):
        text = m.get_value_as_string()
        self._typing = {"first": text, "now": text, "back": None}

    def _typing_changed(self, m):
        t = self._typing
        if t is None:
            return
        text = m.get_value_as_string()
        t["back"] = (t["now"], update_number()) if text == t["first"] != t["now"] else None
        t["now"] = text

    def _typing_ended(self, m):
        t, self._typing = self._typing, None
        back, now = (t or {}).get("back"), update_number()
        if back and back[1] is not None and now is not None and 0 <= now - back[1] <= 1:
            m.set_value(back[0])                   # value changed: widgets.search_field filters the list by it

    def move(self, delta: int):
        self.highlight = P.picker_step(self._order, self.highlight, delta)
        self.build_list()

    def choose_highlighted(self, seen=None) -> bool:
        """Enter in the picker. Only a highlighted profile can be chosen: a greyed entry is never highlighted. The
        owner's rule (message 18, 2026-12-26): "Enter must never choose a row that the user could not see when the key
        was pressed." and "If the app can't be sure which row is meant, it chooses nothing, the list stays open and the
        typed text stays. The user can press Enter again." So the highlighted row is chosen only when `seen`, the rows
        shown whole on the screen at the Enter's key press (shown_rows, read in carb's key event by ui/hotkeys for the
        Enter hotkey: Commands.list_seen), holds it. Kit runs the hotkey only after the next draw, which can show the
        rows otherwise (Bugs 59, 76, 77). Without a reading, or when
        it does not hold the row, nothing is chosen: the highlight, the typed text and the open list stay, and a row
        that is not shown whole now either is brought into view again (Bug 7: the list is built again around it,
        unless its watch still runs), so the next Enter chooses it. True: chosen."""
        if self.highlight is None:
            return False
        if seen is not None and self._key(self.highlight) in seen:
            self.choose(self.highlight, via="keyboard")
            return True
        gen, w = self._watch or (None, None)
        if not (w is not None and w["on"] and gen == self._gen) and not self._whole(self._row()):
            self.build_list()
        return False

    # ------------------------------------------------------------------ the highlighted row in view (Bug 7)
    def _row(self):
        h = self.highlight
        return None if h is None else self.controls.get(f"variant_{h.source}_{h.name}")

    def _shut(self):
        """Which frames of the list are closed (opening or closing one moves every row below it)."""
        return tuple(bool(f.collapsed) for f in self._frames)

    def _place(self):
        """(scroll position, top, bottom, panel height) of the highlighted row in the panel's content (its screen y
        minus the panel's screen y plus the scroll position), or None while it has no place on the screen: not built,
        not drawn yet (no height, or still at x 0, where omni.ui keeps a widget it never drew), or no panel."""
        return self._place_of(self._row())

    def _place_of(self, row):
        """_place of any row of the list (Bug 59: shown_rows)."""
        sc = self.scroll
        if row is None or sc is None:
            return None
        rh, fh = float(row.computed_height), _visible_px(sc)          # review F2: cut at the app window's bottom
        if rh <= 0 or fh <= 0 or float(row.screen_position_x) <= 0:
            return None
        sy = float(sc.scroll_y)
        top = float(row.screen_position_y) - float(sc.screen_position_y) + sy
        return sy, top, top + rh, fh

    @staticmethod
    def _inside(top, bottom, sy, fh) -> bool:
        """Whole inside the panel's visible part (a row taller than that part: its top at the panel's top)."""
        return top >= sy - VIEW_TOL_PX and (bottom <= sy + fh + VIEW_TOL_PX or top <= sy + VIEW_TOL_PX)

    @staticmethod
    def _in_window(row) -> bool:
        """Review F2 (2026-12-27): `row` ends inside the app window, at its bottom and right edges, as omni.ui last drew
        it; True where Kit gives no window size (_window)."""
        win = _window()
        if win is None or row is None:
            return True
        return (float(row.screen_position_y) + float(row.computed_height) <= win[1] + VIEW_TOL_PX
                and float(row.screen_position_x) + float(row.computed_width) <= win[0] + VIEW_TOL_PX)

    def _follow(self):
        """After a build of the list: watch the highlighted row for up to FOLLOW_FRAMES frames. Once two frames in a
        row give it the same place at the same scroll position (a place read in the frame after a scroll can still be
        the old one), the panel scrolls just enough to show it whole: its top at the panel's top when it is above,
        its bottom at the panel's bottom when it is below; nothing moves when it is shown whole already. Then where it
        was seen is remembered (_seen) for Enter. A row that gets no place on the screen is handed to omni.ui
        (Widget.scroll_here_y: "Adjust scrolling amount to make current item visible"). A build opens the frames of
        the highlighted row; when a frame of the list is opened or closed meanwhile, the watch stops (the row moved
        or is hidden; the next Enter builds the list again). Review B3 (2026-12-26): it also stops as soon as the list
        is no longer open on its page (_list_open): the panel built again without the list has a new scrolling part,
        which the watch must not scroll. The watch never chooses (message 18: an Enter decides by what was shown at its
        key press, choose_highlighted)."""
        from ..views import defer
        self._gen += 1
        self._seen = None
        self._watch = None
        self._built = self._shut()
        if self._row() is None or self.scroll is None:
            return
        gen, w = self._gen, {"prev": None, "left": FOLLOW_FRAMES, "asked": False, "shut": self._built, "on": True}
        self._watch = (gen, w)

        def tick():
            if gen != self._gen or self._seen is not None or self._shut() != w["shut"] or not self._list_open():
                w["on"] = False                            # a newer build watches its own row; a frame moved it; closed
                return
            at = self._place()
            if at is None:
                if not w["asked"] and w["left"] <= FOLLOW_FRAMES - FOLLOW_ASK_AFTER and self._row() is not None:
                    w["asked"] = True
                    self._row().scroll_here_y(0.5)
            else:
                sy, top, bottom, fh = at
                prev, w["prev"] = w["prev"], (sy, top)
                if prev is not None and abs(prev[0] - sy) < 0.5 and abs(prev[1] - top) <= VIEW_TOL_PX:
                    if self._inside(top, bottom, sy, fh):
                        self._seen = (self._key(self.highlight), top, bottom, float(self.scroll.computed_width),
                                      self._shut())
                        w["on"] = False
                        return
                    self.scroll.scroll_y = top if top < sy else min(top, bottom - fh)
                    w["prev"] = None
            w["left"] -= 1
            if w["left"] > 0:
                defer(tick)
            else:
                w["on"] = False
        defer(tick)

    def _list_open(self) -> bool:
        """The list is open on its own mount's page: the Sensors screen, the list open, its mount selected (the settings
        panel builds the list only then; ui/sensor_settings.py, views.Inspector)."""
        st = self.state
        return bool(st.picker_open) and st.selected_mount == self.mount and st.step == "Sensors"

    def _whole(self, row) -> Optional[bool]:
        """`row` is shown whole in the panel's visible part now, at its place as omni.ui last drew it, and inside the app
        window (review F2: _in_window); None while it has no place on the screen (not drawn); not shown whole while a
        frame of the list was opened or closed after its build (Bug 58: rows below it moved; a closed frame hides its
        rows, which omni.ui still reports at their old place)."""
        at = self._place_of(row)
        if at is None:
            return None
        return self._shut() == self._built and self._inside(at[1], at[2], at[0], at[3]) and self._in_window(row)

    def shown_rows(self) -> frozenset:
        """Bugs 59, 76, 77: the profiles (their keys) whose rows are shown whole in the panel now, as omni.ui last drew
        them. Read at an Enter's key press (ui/hotkeys -> Commands.list_seen); rows the last build made and omni.ui
        has not drawn yet are not shown (no place), so an Enter right then chooses nothing (choose_highlighted)."""
        return frozenset(self._key(p) for p in self._order
                         if self._whole(self.controls.get(f"variant_{p.source}_{p.name}")))

    def highlight_shown(self) -> bool:
        """The watch (_follow) has seen the highlighted row whole after the list's last build, and it is still shown
        whole (Enter does not ask this since message 18; choose_highlighted): the same row,
        every frame of the list as it was built (the row's frames open, nothing above it moved), the same panel
        width, and at the panel's scroll position and height now it is inside the panel's visible part and inside the app
        window (review F2)."""
        s, sc = self._seen, self.scroll
        if s is None or sc is None or self.highlight is None or s[0] != self._key(self.highlight):
            return False
        if s[4] != self._shut():
            return False
        if abs(float(sc.computed_width) - s[3]) > 0.5:
            return False
        return self._inside(s[1], s[2], float(sc.scroll_y), _visible_px(sc)) and self._in_window(self._row())

    def choose(self, p, via: str = "click"):
        """Activate the picker row `p` one frame later (never inside the click), through ``AppState.pick``: the one
        activation path of integration (mouse `via` "click", keyboard `via` "keyboard"). It assigns a profile and
        closes the picker; a greyed entry is refused there with its text (SensorNotAvailable, a ValueError) and the
        rig and the picker stay as they are. No refusal is decided here."""
        from ..views import defer
        st, mount = self.state, self.mount

        def run():
            try:
                st.pick(mount, p, via)
            except (ValueError, KeyError) as e:           # AppState's own refusal (not in this version, one lidar, mount type)
                self.error = SW.pick_refusal(st, mount, e, SW.developer(st))     # S9-S13: plain words (raw: Developer mode)
                self.build_list()
                return
            self.error = ""
        defer(run)
