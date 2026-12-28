"""The settings panel of the Sensors screen, in the right overlay panel (docs/ui/UI_REDESIGN_PROTOTYPE.md section 3.3).
It replaces the classic ``Inspector._body`` on the Sensors screen of the redesigned UI and shows every statement the
classic panel showed (texts from ``core/sensor_panel``, word for word), top to bottom:

1. title (``AppState.title``), the mount line, the chips (sensor id, REFUSED, source kind, example, simulated as
   pinhole / profile, BLIND IN SIMULATION); radar mounts and built-in ultrasonic heads: information only, with the
   text "... Not available in v0.2.0. Planned for v0.3.0." and the picker button (its picker shows only the two
   greyed-out entries, which cannot be chosen; user decision 2026-12-22);
2. the sensor picker button and card (``ui/sensor_picker.py``);
3. the specs card: ``catalogue.specs_line`` plus the FOV dial and the numbers with units and sources
   (camera / lidar: the profile table, cited file:line); under it the lidar view note, when the data file has one
   for this profile on this mount (``AppState.view_note``; a "Note" line, information only; user 2026-12-22);
4. the position (design mount, cannot be changed);
5. the rate: segmented buttons from ``AppState.rate_choices`` plus an exact number field (Hz). ``AppState.set_rate``
   decides: a value that is not one of the choices is refused with its own message (no rule widened). A lidar's rate
   is fixed by its profile (read-only);
6. "Advanced: parameters"; the lens box or the lens validation line; the blind box; the per-mount issues;
7. the RTX output state line; then, BELOW the scrolling part (a footer that is always visible, fix round 2026-12-19):
   Remove sensor (undoable: Ctrl+Z) and Show / Hide RTX output.

Style names only (``ui/theme.py``).
"""
from __future__ import annotations

from typing import Callable, Optional

import omni.ui as ui

from mybots_runtime.rig import sensor_types

from ..core import catalogue
from ..core import sensor_panel as P
from ..core import sensor_words as SW
from ..core.fov_dial import dial_bytes
from . import fit
from . import theme
from . import widgets as W
from .sensor_picker import SensorPicker

DIAL_PX = 96
LABEL_W = 96                                         # the label column (UI pass step B: "Sensor types" at 18 px)
FOOTER_GAP_PX = 3                                    # above and below the footer's 40 px row (47 px in all)
SPECS_LABEL_W = 48                                   # B fix 2: "Specs" (about 39 px at 18 px) and a 9 px gap
FOCUS_KEY = "sensor_settings:"


def _token(name: str) -> str:
    """Bugs 19 / 20: the ui/fit text token of a Label style name of this panel (theme.STYLE: "muted" is caption text,
    a sensor colour is label text, "ok" / "warning" / "error" are body text)."""
    return "caption" if name in ("muted", "caption") else ("label" if name.startswith("sensor_") else "body")


class SensorSettings:
    def __init__(self, state, on_rtx: Callable[[Optional[str]], None]):
        self.state, self.on_rtx = state, on_rtx
        self.picker = SensorPicker(state)
        self.rate_message = ("", "")              # (mount, text) of the last refused exact rate entry
        self.dial_top = ui.ByteImageProvider()
        self.dial_side = ui.ByteImageProvider()
        self._dial_key = None
        self.controls = {}
        self.scroll = None                        # the scrolling part of the panel (the Kit screenshot job scrolls it)
        self.request_rebuild: Optional[Callable[[], None]] = None   # set by the host (views.Inspector)

    # ------------------------------------------------------------------ build (into the Inspector's frame)
    def build(self):
        W.FOCUS.clear(FOCUS_KEY)
        st = self.state
        self.controls = {}
        mid = st.selected_mount
        s = st.sensor_on(mid) if mid else None
        with ui.VStack(spacing=0):
            self.scroll = ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF)
            self.picker.scroll = self.scroll           # Bug 7: the list scrolls its highlighted row into view here
            with self.scroll, W.page_right_margin():     # UI pass step B (3.7): the right margin of every page
                with ui.VStack(spacing=theme.SPACE["s2"], height=0):
                    ui.Spacer(height=theme.SPACE["s1"])
                    if not mid:
                        ui.Label("Select a mount on the car or in the list.", name="muted", word_wrap=True)
                        if SW.developer(st):             # Bug 42: Developer mode runs no shortcut: no key named
                            return
                        # D1: Up / Down move in the mount table only while it is shown (a left panel collapsed by
                        # the user or by writer C's 3A: no move, core/shortcuts.Commands._move; finding 3A-HELP). As
                        # many lines as "moves through them" at every offered size and UI scale; nothing is below it
                        ui.Label("Ctrl+F filters the mounts, Up / Down moves in the shown table, F1 lists every "
                                 "shortcut.", name="muted", word_wrap=True)
                        return
                    self._body(mid)
                    # second fix round 2026-12-19 (item 3): the last body rows ("exact 10.0", "Rate 10 Hz fixed by
                    # ...") sat at the scroll area's lower edge, against the footer (out_2026-12-19/ui_compare/after/
                    # 02_mount_selected.png). Room after them: scrolled to the end, the last row is fully above the
                    # footer's divider. UI pass step C (the lead's check of a616c0b): 8 px here plus the page's 8 px
                    # spacing (16 px; was a footer height, 48 px). The footer is below the scroll area (fix round
                    # 2026-12-19, defect 6), so the old room was only padding: it made one lidar page (the roof
                    # lidar slot, 1920x1080) 13 px taller than its frame.
                    ui.Spacer(height=theme.SPACE["s2"])
            if s is not None and P.info_only_lines(st, mid) is None:
                self._footer(mid, s)

    def _body(self, mid: str):
        st = self.state
        m = st.vehicle.selectable[mid]
        s = st.sensor_on(mid)
        ui.Label(st.title(), name="title", word_wrap=True)
        mount_label = ui.Label(fit.lines(P.mount_line(st, mid), fit.page_now_px(), "caption"), name="muted",
                               word_wrap=True)                       # fix round: numbers whole (d1920_2)
        fit.keep_whole(mount_label, P.mount_line(st, mid), "caption")   # Bugs 19 / 20: again at its drawn width
        info = P.info_only_lines(st, mid)
        if info is not None:                                 # radar mounts, ultrasonic heads (user decision 2026-12-22)
            with ui.HStack(height=0):
                W.chip(catalogue.COMING_TEXT, "info")       # B4 (user 2026-12-24)
                ui.Spacer()
            if m.category == "ultrasonic":
                # UI pass step D (3.8 Sensors: "details as a card with name, value, unit and small note"): the head's
                # facts in a card, as the Specs card of a camera or lidar (the same insets)
                with ui.ZStack(height=0):
                    ui.Rectangle(name="card")
                    with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
                        ui.Spacer(height=theme.SPACE["s2"])
                        with ui.HStack(height=0):
                            ui.Spacer(width=theme.SPACE["s3"])
                            with ui.VStack(height=0, spacing=theme.SPACE["s0"]):
                                for f in P.head_facts(st, mid):          # the head's own values (OR68 vehicle data)
                                    W.fact_row(f, avail=fit.page_px() - fit.CARD_INSET_PX, dev=SW.developer(st))
                            ui.Spacer(width=theme.SPACE["s3"])
                        ui.Spacer(height=theme.SPACE["s2"])
            W.lines(info)                                    # the "Not available in v0.2.0 ..." text, once
            # C3 (user 2026-12-23): no picker button and no empty search box here; the two types stay visible, greyed
            # out, as labels (never a button), without repeating the text
            with ui.HStack(height=0, spacing=theme.SPACE["s1"]):
                ui.Label("Sensor types", name="label", width=LABEL_W)
                with ui.VStack(height=0, spacing=theme.SPACE["s0"]):
                    for e in catalogue.greyed_entries_for(m.category):     # screen fix 9: the mount's own types
                        ui.Label(f"{e.label} ({e.shown}, cannot be chosen)", name="muted", enabled=False,
                                 word_wrap=True, tooltip=e.text)
            return
        W.chip_rows(P.chips(st, mid))
        # ---- sensor picker (choosing = assigning); a rig with a radar or ultrasonic sensor never loads (2026-12-22)
        self._picker_button(mid)
        if st.picker_open:
            self.picker.build(mid)
        cur = st.profile_of(s) if s else None
        if s and cur:
            self._specs(mid, s, cur)
            note = st.view_note(mid)                         # lidar view note (data/lidar_view_notes.json): information
            if note:                                         # only; at the classic place, between Specs and Position
                with ui.HStack(height=0, spacing=theme.SPACE["s1"]):
                    ui.Label("Note", name="label", width=LABEL_W)
                    # kept for the Kit screenshot job, which scrolls it into view; it has no action
                    self.controls["note"] = ui.Label(note, name="muted", word_wrap=True)
                    fit.keep_whole(self.controls["note"], note, "caption")              # Bugs 19 / 20
            self._position()                                 # as the classic panel: only with a sensor on the mount
        if s:
            self._rate(mid)
            with ui.CollapsableFrame("Advanced: parameters", collapsed=True, height=0):
                with ui.VStack(height=0):                    # S30: in words (the raw dict: Developer mode)
                    words = SW.params_text(s.params, SW.developer(st))
                    fit.keep_whole(ui.Label(words, name="muted", word_wrap=True), words, "caption")   # Bugs 19 / 20
            lb = P.lens_box(st, s)
            if lb and lb["kind"] == "substitute":
                W.warn_box([(lb["head"], "head"), (lb["text"], "text")])
            elif lb:
                fit.keep_whole(ui.Label(lb["text"], name="ok", word_wrap=True), lb["text"], "body")    # Bugs 19 / 20
        bl = P.blind_lines(st, mid)
        if bl:
            W.warn_box(bl, P.blind_box_kind(st, mid))      # screen fix 4: red while it refuses the run
        for text, kind in P.issue_lines(st, mid):
            fit.keep_whole(ui.Label(text, name=kind, word_wrap=True), text, _token(kind))       # Bugs 19 / 20
        rl = P.rtx_line(st, s)
        if rl:
            kind = rl[1] if not rl[1].startswith("sensor:") else f"sensor_{rl[1][7:]}"
            fit.keep_whole(ui.Label(rl[0], name=kind, word_wrap=True), rl[0], _token(kind))     # Bugs 19 / 20
        # Remove sensor / Show RTX output: in the footer under the scrolling part (build), always visible

    def _picker_button(self, mid: str):
        # UI pass step B (3.5 / 3.7): the sensor's name is never cut. The button sits beside its label when it fits
        # there at the normal text size; else under the label, as wide as the page (as a long note goes under its
        # number, widgets.fact_row), at the small text size only when it does not fit even there (the longest SICK
        # names; ui/fit.py estimate). Chosen when the panel is built, from the text: nothing is rebuilt for it.
        # UI pass step D: chosen for the page at 1600x900 (fit.PAGE_MIN_PX), so it fits there too
        text = P.picker_button_text(self.state, mid)
        page, normal = fit.page_px(), theme.TYPE["label"][0]      # (Y): the drawn page, at most PAGE_MIN_PX
        if fit.fits(LABEL_W + theme.SPACE["s2"] + fit.picker_px(text, normal), page):
            with ui.HStack(height=theme.SIZE["control"] + 4, spacing=theme.SPACE["s2"]):
                ui.Label("Sensor", name="label", width=LABEL_W)
                self._picker(mid, text, "picker")
            return
        with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
            ui.Label("Sensor", name="label", width=LABEL_W, height=0)
            with ui.HStack(height=theme.SIZE["control"] + 4):
                if fit.fits(fit.picker_px(text, normal), page):
                    self._picker(mid, text, "picker")
                else:      # UI pass D (3.7): too long even at the small size: shortened in the middle, in full on hover
                    self._picker(mid, fit.shorten_middle(text, page, theme.TYPE["caption"][0]), theme.PICKER_SMALL,
                                 full=text)

    def _picker(self, mid: str, text: str, kind: str, full: str = ""):
        st = self.state
        dev = SW.developer(st)                      # Bug 42: Developer mode runs no shortcut, so no text names one
        # UI pass step C (3.6): a dropdown, its text left and its arrow (its own image) right: theme Button::picker
        # stack_direction right to left, Button.Label::picker alignment left. The full name (step B: never cut; UI pass
        # step D, 3.7: a name shortened in the middle has its full name first in the tooltip)
        b = ui.Button(text, name=kind,
                      image_url=theme.icon("tool_chevron_down"), image_width=theme.SIZE["icon_small"],
                      spacing=theme.SPACE["s1"],
                      tooltip=(f"{full}\n" if full and full != text else "") +
                              (("Choose the sensor for this mount (choosing assigns it)" if dev else
                                "Choose the sensor for this mount (Ctrl+K; choosing assigns it, Ctrl+Z undoes)")
                               if sensor_types.picker_types(st.picker_type(mid)) else
                               ("Open the sensor list of this mount: nothing can be chosen here in v0.2.0" if dev else
                                "Open the sensor list of this mount (Ctrl+K): nothing can be chosen here in v0.2.0")),
                      clicked_fn=lambda: st.set_picker(not st.picker_open))
        b.checked = bool(st.picker_open)
        self.controls["picker"] = b

    # ------------------------------------------------------------------ specs card + FOV dial
    def _specs(self, mid, s, cur):
        st = self.state
        sim = None
        if s.type == "camera":
            from mybots_runtime.sensors.lens import camera_as_simulated
            sim = camera_as_simulated(s, cur, st.profiles.isaac_version)
        facts = P.fov_facts(st, s)                           # camera / lidar (no other type is on a rig)
        dev = SW.developer(st)
        with ui.ZStack(height=0):
            ui.Rectangle(name="card")
            with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
                ui.Spacer(height=theme.SPACE["s2"])
                with ui.HStack(height=0):
                    ui.Spacer(width=theme.SPACE["s3"])
                    with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
                        # B fix 2 (the lead's step B pictures, shot 03): "Specs" takes only its own width, so the
                        # line has 324 px at 1920 (276 before) and "10" / "Hz" is not cut apart; same height as before
                        with ui.HStack(height=0):
                            ui.Label("Specs", name="label", width=SPECS_LABEL_W)
                            spec = catalogue.specs_line(cur, s.params, sim, st)
                            fit.keep_whole(ui.Label(spec, name="body", word_wrap=True,              # Bugs 19 / 20
                                                    tooltip=P.specs_hfov_tooltip(cur, dev)), spec, "body")
                        if s.type in ("camera", "lidar"):
                            self._dial(s)
                        for f in facts:                      # inside the card: its insets are not the row's
                            W.fact_row(f, avail=fit.page_px() - fit.CARD_INSET_PX, dev=dev)   # D (Y): the page
                        # S18 / S19: the file and line of each number in Developer mode
                        hover = ("Hover a number for its source file and line." if dev else
                                 "Hover a number to see where it comes from.")
                        ui.Label(hover, name="muted", word_wrap=True)
                    ui.Spacer(width=theme.SPACE["s3"])
                ui.Spacer(height=theme.SPACE["s2"])

    def _dial(self, s):
        st = self.state
        ang = P.dial_angles(st, s)
        if ang is None:
            return
        key = (s.id, s.type, s.profile.get("name"), str(s.params.get("hfov_deg")), str(s.params.get("resolution")))
        if key != self._dial_key:
            t = s.type if s.type in theme.SENSOR_COLOR else "radar"
            col = theme.SENSOR_COLOR[t]
            fill, edge = theme.color_tuple(col, 0.30), theme.color_tuple(col, 0.95)
            ring, axis = theme.color_tuple("border.strong"), theme.color_tuple("text.muted")
            # cached per image (core/fov_dial.dial_bytes): about 35 ms for the two on every switch between sensors
            # before (click wall time, user decision 2026-12-19)
            top = tuple(ang["top"]) if ang["top"] is not None else None
            side = tuple(ang["side"]) if ang["side"] is not None else None
            self.dial_top.set_bytes_data(*dial_bytes(DIAL_PX, top, fill, edge, ring, axis, 90.0))
            self.dial_side.set_bytes_data(*dial_bytes(DIAL_PX, side, fill, edge, ring, axis, 0.0))
            self._dial_key = key
        vert = "elevation band" if s.type == "lidar" else "vertical FOV"
        with ui.HStack(height=DIAL_PX + theme.SIZE["icon"], spacing=theme.SPACE["s3"]):
            for prov, cap, have in ((self.dial_top, "horizontal FOV, seen from above (forward up)", ang["top"]),
                                    (self.dial_side, f"{vert}, seen from the side (forward right)", ang["side"])):
                with ui.VStack(width=DIAL_PX):
                    ui.ImageWithProvider(prov, width=DIAL_PX, height=DIAL_PX,
                                         tooltip=cap + ("" if have else ": UNKNOWN (not in the profile)"))
                    ui.Label("UNKNOWN" if not have else ("from above" if prov is self.dial_top else "from the side"),
                             name="warning" if not have else "muted", width=DIAL_PX)
            ui.Spacer()

    def _position(self):
        with ui.HStack(height=0, spacing=theme.SPACE["s1"]):
            ui.Label("Position", name="label", width=LABEL_W - theme.SIZE["icon_small"] - theme.SPACE["s1"])
            W.icon("status_read_only", theme.SIZE["icon_small"])
            pos = P.position_text(self.state)
            fit.keep_whole(ui.Label(pos, name="muted", word_wrap=True), pos, "caption")          # Bugs 19 / 20

    # ------------------------------------------------------------------ rate
    def _rate(self, mid):
        st = self.state
        rm = P.rate_model(st, mid)
        if rm is None:
            return
        # screen fix 7 (2026-12-25): a fixed rate's reason wraps (it was elided mid-word); the row grows for it.
        # UI pass step D (the lead's 1600x900 pictures: "Rate" and six joined choices need about 338 px, the page 324): the
        # choices sit beside their label when they fit there in the page at 1600x900 (fit.PAGE_MIN_PX), else under it
        # from the page's left edge, as the Sensor picker (_picker_button); the exact field, a refusal and a warning
        # then start there too. Chosen when the panel is built: nothing is rebuilt for it.
        # section 3 (user 2026-12-25): the gaps between the choices counted; the gap is smaller where the row
        # would not fit with it (fit.choice_gap)
        texts = [f"{hz:g} Hz" for hz in rm.choices[:6]]
        under = rm.editable and not fit.fits(LABEL_W + theme.SPACE["s1"] + fit.choice_row_px(texts), fit.page_px())
        indent = 0 if under else LABEL_W
        gap = fit.choice_gap(texts, fit.page_px() - (LABEL_W + theme.SPACE["s1"] if indent else 0))
        if under:
            ui.Label("Rate", name="label", height=0)
        with ui.HStack(height=theme.SIZE["control"] if rm.editable else 0, spacing=theme.SPACE["s1"]):
            if not under:
                ui.Label("Rate", name="label", width=LABEL_W)
            if not rm.editable:
                ui.Spacer(width=0, height=theme.SIZE["control"])
                W.icon("status_read_only", theme.SIZE["icon_small"])
                ui.Label(f"{rm.current:g}" if rm.current is not None else P.UNKNOWN,
                         name="value" if rm.current is not None else "warning", width=56,
                         tooltip=SW.rate_source_text(rm.source, SW.developer(st)))
                ui.Label("Hz", name="unit", width=24)
                ui.Label(rm.fixed_reason, name="muted", word_wrap=True, tooltip=rm.fixed_reason)
            else:
                with W.choice_row(gap=gap):                  # UI pass C (3.6): a pick-one choice in one joined row
                    for hz in rm.choices[:6]:
                        with ui.VStack(width=0):
                            b = ui.Button(f"{hz:g} Hz", name="choice", width=0,
                                          clicked_fn=lambda _h=hz: self._set_rate(mid, _h),
                                          tooltip="Rate of this sensor" if SW.developer(st) else
                                          "Rate of this sensor (undo: Ctrl+Z)")
                            b.checked = abs(hz - rm.current) < 1e-9
                            W.choice_line(b)
                        self.controls[f"rate_{hz:g}"] = b
                ui.Spacer()
        if rm.editable:
            with ui.HStack(height=theme.SIZE["control"], spacing=theme.SPACE["s1"]):
                if indent:
                    ui.Spacer(width=indent)
                ui.Label("exact", name="caption", width=40)
                bad = self.rate_message[0] == mid and bool(self.rate_message[1])
                f = ui.FloatField(name="invalid" if bad else "number", width=80, precision=2,
                                  tooltip=f"Type a rate in Hz and press Enter. Accepted: "              # S25
                                          f"{', '.join(f'{c:g}' for c in rm.choices)} Hz."
                                          + (" (the rates this sensor can run at; AppState.set_rate decides)"
                                             if SW.developer(st) else ""))
                f.model.set_value(float(rm.current))
                f.model.add_end_edit_fn(lambda m: self._exact(mid, m.get_value_as_float()))
                W.track(f, FOCUS_KEY + "rate")
                self.controls["rate_exact"] = f
                ui.Label("Hz", name="unit", width=24)
                ui.Spacer()
            if self.rate_message[0] == mid and self.rate_message[1]:
                with ui.HStack(height=0):
                    ui.Spacer(width=indent)
                    fit.keep_whole(ui.Label(self.rate_message[1], name="error", word_wrap=True),   # Bugs 19 / 20
                                   self.rate_message[1], "body")
        if rm.warning:
            with ui.HStack(height=0):
                ui.Spacer(width=indent)
                W.signed(rm.warning, "warning", always=True)      # UI pass D (3.1 b, 3.6): a drawn sign, normal text

    def _set_rate(self, mid, hz):
        from ..views import defer
        self.rate_message = ("", "")
        defer(lambda: P.apply_rate(self.state, mid, hz))

    def _exact(self, mid, value):
        from ..views import defer

        def run():
            ok, msg = P.apply_rate(self.state, mid, value)
            self.rate_message = ("", "") if ok else (mid, msg)
            if not ok and self.request_rebuild is not None:   # no rig event on a refusal: redraw to show the message
                self.request_rebuild()
        defer(run)

    # ------------------------------------------------------------------ actions (pinned footer)
    def _footer(self, mid, s):
        """Fix round 2026-12-19 (defect 6): the action buttons were the last rows of the scrolling body, so at 1080 px
        with the bottom panel open they sat under its edge (out_2026-12-17/ui_compare/after/02_mount_selected.png).
        They are now a footer below the scrolling part: always inside the panel, whatever the body's length."""
        # UI pass step D: the main button is 40 px (3.6); the footer keeps its 47 px (1 + 3 + 40 + 3), so the scroll
        # area and the 1920x1080 pages that fit it (shot 44) do not change
        with ui.VStack(height=0, spacing=0):
            ui.Rectangle(name="divider", height=1)
            ui.Spacer(height=FOOTER_GAP_PX)
            self._actions(mid, s)
            ui.Spacer(height=FOOTER_GAP_PX)

    def _actions(self, mid, s):
        st = self.state
        text, can, tip = P.rtx_button(st, s)
        ro_on = text.startswith("Hide")
        with ui.HStack(height=theme.SIZE["button_main"], spacing=theme.SPACE["s2"]):
            # UI pass step C (3.6): the icon left of the text, as the button's own image (theme: stack_direction
            # left to right on the kinds); width 0: Kit sizes the button to image, gap, text and padding (the lead's
            # check of 83dbeb5). Step D (3.8): "Remove sensor" left (32 px), "Show RTX output" right (the main button).
            # The image has a width only: its height is the button's, and the icon is centred on the text's line
            # (theme: Button.Image alignment; the lead's pictures of d2a21e1: the icons sat at the top)
            with ui.VStack(width=0):
                ui.Spacer()
                b = ui.Button("Remove sensor", name="danger", width=0, height=theme.SIZE["control"],
                              image_url=theme.icon("tool_remove"), image_width=theme.SIZE["icon_small"],
                              spacing=theme.SPACE["s1"],
                              tooltip="Remove the sensor from this mount" if SW.developer(self.state) else
                              "Remove the sensor from this mount (Delete; undo: Ctrl+Z)",
                              clicked_fn=lambda: self._remove(mid))
                ui.Spacer()
            self.controls["remove"] = b
            ui.Spacer()
            b = ui.Button(text, name="secondary" if ro_on else "primary", width=0, enabled=can, tooltip=tip,
                          image_url=theme.icon("tool_rtx_output_off" if ro_on else "tool_rtx_output"),
                          image_width=theme.SIZE["icon_small"],
                          spacing=theme.SPACE["s1"], clicked_fn=lambda: self.on_rtx(None if ro_on else s.id))
            theme.dim_if_unavailable(b)
            self.controls["rtx"] = b
            # off the panel's edge (3.7; the lead, d2a21e1), and its right end with the cards above: the lead's pictures
            # of cd30492 measured it 4 px further right than they end (x 1895 against 1891), so s1 more than the page's
            ui.Spacer(width=fit.PAGE_RIGHT_PX + theme.SPACE["s1"])

    def _remove(self, mid):
        from ..views import defer
        defer(lambda: self.state.remove(mid))

    # ------------------------------------------------------------------ shortcut hooks
    # The list's keys act only on the list that is shown: the one of the selected mount (user 2026-12-25, bug fix).
    # A radar mount's or an ultrasonic head's page builds no list, and the list opened before stayed open in the
    # background: Down and Enter there gave the mount of that list another sensor (lead's Kit check, 6:17 PM).
    def list_shown(self) -> bool:
        """The sensor list is built in this panel for the selected mount and open (the keys act only on that list;
        whether the panel itself is on screen is the layout's part, ui/hotkeys.StudioShortcutHooks.picker_shown)."""
        st = self.state
        return bool(st.picker_open and st.selected_mount and self.picker.mount == st.selected_mount
                    and self.picker.list_frame is not None)

    def picker_move(self, delta: int):
        if self.picker.mount == self.state.selected_mount:
            self.picker.move(delta)

    def picker_choose(self, seen=None) -> bool:
        return self.picker.mount == self.state.selected_mount and self.picker.choose_highlighted(seen)

    def picker_seen(self) -> frozenset:
        """Bug 59: the list's rows shown whole on the screen now (SensorPicker.shown_rows), read at a key press."""
        return self.picker.shown_rows()

