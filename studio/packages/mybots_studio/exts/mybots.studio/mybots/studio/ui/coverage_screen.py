"""The Coverage screen's right panel in the theme (user request 2026-12-21: restyle the remaining screens; UI only).

Same content and the same actions as the classic ``coverage_view.CoveragePanel`` builders, word for word; only the
look changes (style names from ``ui/theme.py``). ``v`` is the ``CoveragePanel``: its state, coverage model, live view
(``v.live``) and ``v.choice`` are used as they are. The numbers come from ``mybots_runtime.coverage`` and
``core/sideview`` exactly as before; nothing is computed here.

| classic builder | here |
|---|---|
| ``CoveragePanel.build`` | ``panel`` |
| ``CoveragePanel._live`` | ``live`` (called through ``CoveragePanel._live``) |
"""
from __future__ import annotations

import math

import omni.ui as ui

from mybots_runtime import coverage as cov

from ..core import sideview
from ..core import coverage_words as CVW            # brand pass part B (C1-C6)
from ..core.state import CAR_PLACES
from . import fit
from . import theme
from . import widgets as W
from ..core.rig_words import rig_display_name  # screen fix 1: the file name, as the top bar

# UI pass step D (the lead's pictures of c4c9e31, picture 16: "Calibration turntable" went to a second row): in this
# panel each choice's label stands above its joined row, so the row has the page's whole width; with the segments'
# smaller inner padding (theme Button::choice, the lead's (d)) the three car places need about 322 px by the fit
# estimate (never smaller than what Kit draws): one row in the 396 px page at 1920 and in the 324 px page at 1600x900
# (368 px panel). LABEL_GAP: between a label and its row (related rows, 3.7)
LABEL_GAP = theme.SPACE["s1"]
# the sector table's columns. UI pass step D (the lead's 1600x900 pictures: 8 + 4 x 84 px were wider than the 324 px
# page there, "10-30 m" was cut): 66 px, so the table also fits the page at the user's 1420x686 window (283 px);
# the widest header ("10-30 m") and value ("100 %") need about 52 and 43 px (fit estimate)
CELL_W = 66
LIVE_H = 240
SECTORS = ("front", "left", "right", "rear")
TABLE_INSET = theme.SPACE["s2"]                      # the table's rows start 8 px inside the card (and end 8 before it)


def sector_tables(zones, page_px: float):
    """The sector table's columns for a page `page_px` wide (fit.page_px). Bug 25 (fix round 2026-12-26): in Developer
    mode Isaac's docked panels leave the right panel about 295 px (a 251 px page), and at larger UI scales the owner's
    1420x686 window leaves 125 to 217 px (Q19), less than the table's 8 + 4 x 66 px: its last column was cut and the
    page pushed past the panel (the table cannot scroll sideways). Where it fits, as before: one table, every column
    CELL_W. Else each column as wide as its widest text (fit estimates, upper bounds: "sector" or a sector name, a zone
    name or "100 %") plus an equal share of the room left, at most CELL_W; and when even that is too wide, the zones go
    into more than one table, one under the other, each with its sector column (fit.pack_rows). Nothing is cut or
    shortened. -> [(sector column width, [(zone, column width), ...]), ...], one entry per table.
    Bug 65 (the review of round 1, F4): the one table of CELL_W columns wherever it fits after its 8 px inset, as
    97d3092 drew it (8 + 4 x 66 = 272 px flush at pages of 272-279 px; the inset after it is the card's margin only)."""
    room = page_px - 2 * TABLE_INSET
    if CELL_W * (1 + len(zones)) <= page_px - TABLE_INSET:
        return [(CELL_W, [(z, CELL_W) for z in zones])]
    first = math.ceil(max([fit.text_px("sector", "caption")] + [fit.text_px(t, "body") for t in SECTORS]))
    value = fit.text_px("100 %", "body")                    # the widest value: the colour tones share the body size
    needs = [math.ceil(max(fit.text_px(z, "caption"), value)) for z in zones]
    rows = fit.pack_rows(needs, room - first, 0) or [[]]
    extra = min(max(0.0, room - first - sum(needs[i] for i in row)) / (len(row) + 1) for row in rows)   # columns line up
    return [(min(CELL_W, first + extra), [(zones[i], min(CELL_W, needs[i] + extra)) for i in row]) for row in rows]


def title_name(name: str, page_px: float) -> str:
    """Bug 62 (the review of round 1, F2): the rig's name in the page's title "Coverage of rig <name>" (title size,
    wrapped at its blanks by Kit) on a page `page_px` wide. A name wider than the page was split inside (or68_first_drive
    is about 141.5 pt, the page at 1420x686 / 1440x776 @200 % 125 / 130 pt): then it is shortened in the middle with
    three dots to fit the page, and the whole title is the label's tooltip (the owner's B5: "A shortened name is fine
    if the full name is in its tooltip"). The name itself wherever it fits (no change there)."""
    if fit.text_px(name, "title") <= page_px:
        return name
    return fit.shorten_text(name, page_px, "title") or name


def choice_text(text: str, page_px: float):
    """Q19 (owner: "Everything must fit in the real window, 1420x686", at every offered scale): an option of a joined
    row as shown on a page `page_px` wide. -> (shown text, tooltip): the text itself and no tooltip wherever its
    segment fits (every option at 100 to 175 %); else shortened in the middle with three dots, the full text in the
    tooltip (the owner's rule for long names, UI pass 3.7): "Calibration turntable" (152 px) on the 125 / 130 px page
    of the 1420 / 1440 windows at 200 %."""
    if fit.choice_px(text) <= page_px:
        return text, ""
    return fit.shorten_text(text, page_px - fit.CHOICE_PAD_PX, "label") or text, text


def _fit_option(button, text: str, page_px: float):
    """The option's button shows choice_text (its own text where it fits)."""
    shown, tip = choice_text(text, page_px)
    if tip:
        button.text = shown
        button.set_tooltip(tip)


def beside_chip(text: str, page_px: float) -> bool:
    """Q19: the Approximation text beside its chip (UI pass D, 3.1 c) where its longest word fits beside the chip; else
    under it. Beside a 103 px chip a 125 to 196 px page (175 and 200 %) left too little for "measured" or "estimate);"
    (Kit broke the words inside)."""
    word = max((fit.text_px(w, "caption") for w in text.split()), default=0.0)
    return fit.chip_px("Approximation") + theme.SPACE["s2"] + word <= page_px


def approximation_text(has_profile: bool, dev: bool = False) -> str:
    """UI pass step D (the user's 3.1 c: "Approximation" once, next to its text): core/coverage_words.body_text
    without its leading "Approximation: ", shown beside the Approximation chip (both UIs)."""
    return CVW.body_text(has_profile, dev).removeprefix("Approximation: ")


def panel(v, defer):
    """`defer`: views.defer (a rebuild one frame after the click, never inside it)."""
    st = v.state
    fovs, cm = v.model.get()
    C = theme.SIZE["control"]
    with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF), W.page_right_margin():
        with ui.VStack(spacing=theme.SPACE["s2"], height=0):
            ui.Spacer(height=theme.SPACE["s1"])
            shown = title_name(rig_display_name(st), fit.page_now_px())
            if shown == rig_display_name(st):
                ui.Label(f"Coverage of rig {rig_display_name(st)}", name="title", height=0, word_wrap=True)
            else:                                            # Bug 62: shortened, never split; the title in the tooltip
                ui.Label(f"Coverage of rig {shown}", name="title", height=0, word_wrap=True,
                         tooltip=f"Coverage of rig {rig_display_name(st)}")
            with ui.VStack(height=0, spacing=LABEL_GAP):     # UI pass D: the label above its row
                ui.Label("Scope", name="label", height=0)
                scopes = (("all", "All sensors"), ("selected", "Selected sensor"))
                # Q19 (fix round 2026-12-26): one row where both fit (as before), else one under the other (the two
                # need 207 px and the row's 4 px before its Spacer; the page is 125 to 201 px at 150 to 200 % in the
                # smaller windows)
                for row in fit.pack_rows([fit.choice_px(t) for _s, t in scopes], fit.page_px() - theme.SPACE["s1"],
                                         fit.CHOICE_GAP_PX):
                    with ui.HStack(height=C, spacing=theme.SPACE["s1"]):
                        with W.choice_row():                 # UI pass C (3.6): a pick-one choice in one joined row
                            for sc_, txt in (scopes[i] for i in row):
                                with ui.VStack(width=0):
                                    b = ui.Button(txt, name="choice", width=0, clicked_fn=lambda _v=sc_: st.set_coverage(scope=_v))
                                    b.selected = st.coverage_scope == sc_
                                    W.choice_line(b)
                        ui.Spacer()
            # UI pass step D (the user's 1420x686 window, the lead's (Z)): the "Side view" check box on its own line
            # under the Scope row; beside it the row needed about 298 px, the page there has 283
            with ui.HStack(height=theme.SIZE["icon"] + 2, spacing=theme.SPACE["s1"]):
                with ui.VStack(width=18):
                    ui.Spacer()
                    cb = W.checkbox()
                    cb.model.set_value(st.side_view)
                    cb.model.add_value_changed_fn(lambda m: st.set_coverage(side_view=m.get_value_as_bool()))
                    ui.Spacer()
                ui.Label("Side view", name="caption", width=0)
                ui.Spacer()
            if cm is None:
                ui.Label("No sensors in scope.", name="muted", height=0, word_wrap=True)
                return
            seen = "Seen area per zone and sector (0.5 m above ground; geometry from the profiles)"
            fit.keep_whole(ui.Label(seen, name="muted", word_wrap=True, height=0), seen, "caption")   # Bug 61: "0.5 m"
            stats = cm.stats.get(0.5, {})
            for first, cols in sector_tables(list(stats), fit.page_px()):   # Bug 25: one table where it fits
                with ui.ZStack(height=0):
                    ui.Rectangle(name="card")
                    with ui.VStack(height=0, spacing=theme.SPACE["s0"]):
                        ui.Spacer(height=theme.SPACE["s1"])
                        with ui.HStack(height=theme.SIZE["icon"]):
                            ui.Spacer(width=TABLE_INSET)
                            ui.Label("sector", name="column", width=first)
                            for z, w in cols:
                                ui.Label(z, name="column_right", width=w)
                            ui.Spacer()
                        for sect in ("front", "left", "right", "rear"):      # SECTORS (the inventory reads them here)
                            with ui.HStack(height=theme.SIZE["icon"] + 2):
                                ui.Spacer(width=TABLE_INSET)
                                ui.Label(sect, name="body", width=first)
                                for z, w in cols:
                                    val = stats[z][sect]
                                    with ui.HStack(width=w):
                                        ui.Spacer()
                                        ui.Label(f"{val:.0f} %", name="ok" if val >= 80 else ("warning" if val >= 20 else "error"),
                                                 width=0)
                                ui.Spacer()
                        ui.Spacer(height=theme.SPACE["s1"])
            dev = CVW.developer(st)                          # brand pass part B (C1-C6): plain words; Developer mode as before
            # UI pass D (3.1 c): the chip beside its text (at the first line), "Approximation" shown once
            with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
                with ui.VStack(width=0, height=0):
                    W.chip("Approximation", "approximation")
                approx = approximation_text(bool(st.vehicle.geometry.get("body_profile_m")), dev)
                beside = beside_chip(approx, fit.page_px())     # Q19: else under the chip
                if beside:
                    ui.Label(approx, name="muted", word_wrap=True, width=ui.Fraction(1), height=0)
            if not beside:
                ui.Label(approx, name="muted", word_wrap=True, height=0)
            v._live()                                        # -> live() below, through the classic method (the
            # one allowed live-view start site, tests/unit/test_ui_display_lighting.py)
            warns = cov.coverage_warnings(cm)
            b = sideview.ground_blind(cm)
            W.group_gap()
            ui.Label(CVW.warnings_heading(dev), name="heading", height=0, word_wrap=True)
            fb = b.get("front"); rb = b.get("rear")
            # UI pass C (3.1 b): each warning with its drawn sign, not a typed "! " (widgets.signed)
            W.signed(CVW.ground_line("front", fb, dev), "warning")
            W.signed(CVW.ground_line("rear", rb, dev), "warning")
            for w in warns[:4]:
                W.signed(w, "warning", always=True)
            if len(warns) > 4:
                ui.Label(f"... {len(warns) - 4} more", name="muted", height=0, word_wrap=True)
            # Bug 29 (fix round 2026-12-26): the page's last line ("... N more") could be half hidden at the panel's
            # bottom; 16 points under it (the panel's side margin, PANEL_MARGIN_PX), so scrolled to the end it is whole
            ui.Spacer(height=theme.SPACE["s4"])


def live(v, defer, start):
    """The live view of one sensor at the car's place: started only on request (real RTX output, in-process).
    `start`: the classic start call (``CoveragePanel._live`` passes it, so the Studio keeps exactly one live-view start
    site and the display-lighting allow-list of tests/unit/test_ui_display_lighting.py is unchanged)."""
    st, lv = v.state, v.state.live_view
    C = theme.SIZE["control"]
    ui.Label(CVW.live_heading(CVW.developer(st)), name="heading", height=0, word_wrap=True)
    sensors = [s for s in st.rig.sensors if s.type in ("camera", "lidar")]
    cur = (lv or {}).get("sensor_id") or (st.sensor_on(st.selected_mount).id if st.selected_mount and st.sensor_on(st.selected_mount) else
                                          (sensors[0].id if sensors else None))
    if getattr(v, "choice", None) not in [s.id for s in sensors]:      # none yet, or a sensor of the previous rig
        v.choice = cur
    # one row per as many sensor buttons as fit in the page (2026-12-22, step 2: a rig with many cameras made one row
    # wider than the panel); UI pass D: the label above the rows, and no gaps counted (a joined row has none); packed
    # for the page at 1600x900 (fit.PAGE_MIN_PX), so a row fits there too
    page = fit.page_px()                                     # (Y): the drawn page, at most PAGE_MIN_PX
    rows = fit.pack_rows([fit.choice_px(s.id) for s in sensors], page, fit.CHOICE_GAP_PX) or [[]]   # section 3: gaps
    with ui.VStack(height=0, spacing=LABEL_GAP):
        ui.Label("Sensor", name="label", height=0)
        for row in rows:
            with ui.HStack(height=C):
                with W.choice_row():                         # UI pass C (3.6): a pick-one choice in one joined row
                    for s in (sensors[i] for i in row):
                        with ui.VStack(width=0):
                            b = ui.Button(s.id, name="choice", width=0,
                                          clicked_fn=lambda i=s.id: (setattr(v, "choice", i), defer(lambda: st._emit("display"))))
                            _fit_option(b, s.id, page)       # Q19: a name wider than the page, in the middle
                            b.selected = v.choice == s.id
                            W.choice_line(b)
                ui.Spacer()
    # UI pass step B: the car places as the sensor buttons (18 px text); UI pass D: one row under its label
    places = fit.pack_rows([fit.choice_px(name) for _key, name in CAR_PLACES], page, fit.CHOICE_GAP_PX) or [[]]
    with ui.VStack(height=0, spacing=LABEL_GAP):
        ui.Label("Car at", name="label", height=0)
        for row in places:
            with ui.HStack(height=C):
                with W.choice_row():                         # UI pass C (3.6): a pick-one choice in one joined row
                    for key, name in (CAR_PLACES[i] for i in row):
                        with ui.VStack(width=0):
                            b = ui.Button(name, name="choice", width=0, clicked_fn=lambda k=key: st.set_car_place(k))
                            _fit_option(b, name, page)       # Q19: "Calibration turntable" at 200 % in 1420 / 1440
                            b.selected = st.car_place == key
                            W.choice_line(b)
                ui.Spacer()
    running = lv and lv.get("state") in ("starting", "running")
    with ui.ZStack(height=LIVE_H):
        well = ui.Rectangle(name="well")
        well.selected = bool(running)
        if lv and lv.get("state") == "running" and v.live.last_image is not None:
            with ui.VStack():
                ui.ImageWithProvider(v.live.provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)
        else:
            with ui.VStack():
                ui.Spacer()
                msg = {None: "Starts only on request: renders the selected sensor at the car's position.",
                       "starting": f"Starting {(lv or {}).get('sensor_id')} ...",
                       "failed": CVW.live_failed((lv or {}).get('error'), CVW.developer(st)),
                       "stopped": "Stopped."}.get((lv or {}).get("state"), "")
                with ui.HStack(height=0):
                    ui.Spacer(width=theme.SPACE["s3"])
                    lab = ui.Label(msg, name="error" if (lv or {}).get("state") == "failed" else "muted", word_wrap=True)
                    fit.keep_whole(lab, msg, "body" if (lv or {}).get("state") == "failed" else "caption")   # Bugs 19 / 20
                    ui.Spacer(width=theme.SPACE["s3"])
                ui.Spacer()
    if lv and lv.get("state") == "running":
        lab = ui.Label(f"{lv['sensor_id']} live - {lv.get('summary', '')}", name="secondary", word_wrap=True, height=0)
        fit.keep_whole(lab, lab.text, "body")               # Bugs 19 / 20: "first frame 0.73 s" kept whole
    with ui.HStack(height=C):                                # Q19: no 8 px before the Spacer (a page-wide button
        if running:                                          # went 8 px past the page)
            ui.Button("Stop live view", name="secondary", width=min(150, fit.page_px()), clicked_fn=v.live.stop)   # Q19
        else:
            text = f"Start live view: {v.choice}" if v.choice else "Start live view"
            start_w = min(fit.page_px(), max(240, fit.button_px(text)))   # UI pass step B: the whole text (D: 1600x900)
            b = ui.Button(text, name="primary", width=start_w, enabled=bool(v.choice), clicked_fn=start,
                          tooltip=text)                      # the full text on hover
            if fit.button_px(text) > start_w:                # Q19 (was cut by the button): "Start live view", the sensor
                b.text = ("Start live view" if fit.button_px("Start live view") <= start_w else   # chosen right above
                          fit.shorten_text(text, start_w - fit.BUTTON_PAD_PX, "label") or text)
            theme.dim_if_unavailable(b)
        ui.Spacer()
