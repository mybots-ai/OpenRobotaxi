"""The Drive screen in the theme (user request 2026-12-21: restyle the remaining screens; UI only).

Same content and the same actions as the classic ``drive_view.DriveView`` builders, word for word; only the look
changes (style names from ``ui/theme.py``). ``v`` is the ``DriveView``: its state, its ``RunController`` (``v.run``),
its image providers and its helpers (``load_routes``, ``_set_image``, ``_load_file_image``) are used as they are.

Nothing of the run path is here: the run command, its environment, the release hook, the monitor and the keyboard
file stay in ``drive_view.RunController`` (unchanged; ``drive_view.py`` is a known gap of the UI-only file check,
``ui_proof_compare.UI_DIFF_KNOWN_GAPS``, so this module only reads what the controller publishes).

| classic builder | here |
|---|---|
| ``DriveView.build_panel`` (right panel) | ``panel`` |
| ``_panel_setup`` / ``_panel_running`` / ``_panel_finished`` | ``setup`` / ``running`` / ``finished`` |
| ``_runtime_mode_notice`` | ``runtime_mode_notice`` |
| ``DriveView.build_overlay`` (over the 3D view) | ``overlay`` |
| ``_overlay_map`` / ``_overlay_run`` / ``_overlay_preview`` | ``overlay_map`` / ``overlay_run`` / ``overlay_preview`` |
| ``_banner`` / ``_log_tail`` | ``banner`` / ``log_tail`` |

The campus map (``core/drive_core.render_map``) is shown in the theme's map colours (``theme.recolor_map``, UI pass
2026-12-25: selected route orange, other routes warm grey, driven path cream, start green, end red). Not restyled
(a data picture with its own colours): the lidar top-down picture (``lidar_topdown``).
"""
from __future__ import annotations

import contextlib
import json
import shutil
from pathlib import Path

import numpy as np
import omni.ui as ui

from ..core import active_runs as AR
from ..core import drive_core as D
from ..core import run_mode as RM
from ..core import run_words as RW
from ..core.paths import repo_root
from . import fit
from . import theme
from . import widgets as W
from ..core.rig_words import rig_display_name  # screen fix 1: the file name, as the top bar

LABEL_W = 90
KEY_W = 130
TWO_LINES = 2 * theme.SIZE["icon"] + theme.SPACE["s2"]
TONE = {"warn": "warning", "err": "error", "ok": "ok", "dim": "muted", "text": "body", "accent": "secondary"}


def fitted_text(text: str, width: float, avail: float, token: str = "label") -> str:
    """Q19 / B5 (round 2 B2, bug 88): the text of a `width` px button - as it is where that fits `avail` px (as
    before), else its words on as many lines as a button `avail` px wide needs (fit.lines: at spaces only, a number
    kept with its unit; a word is never cut)."""
    return text if width <= avail else fit.lines(text, avail - fit.BUTTON_PAD_PX, token)


def fitted_width(shown: str, width: float, avail: float, token: str = "label") -> float:
    """The width of that button: `width` where that fits `avail` px (as before), else `avail` px, or its widest line
    and the padding where that is wider (a word is never cut)."""
    if width <= avail:
        return width
    return float(max(int(avail), int(max(fit.text_px(r, token) for r in shown.split("\n")) + fit.BUTTON_PAD_PX) + 1))


def extra_px(shown: str, token: str = "label") -> int:
    """The height a button's text needs more than one line: one text line (4/3 of its font size, as Kit draws it) per
    added line."""
    return shown.count("\n") * round(theme.TYPE[token][0] * 4 / 3)


def fitted_button(text: str, width: float, avail: float, token: str = "label") -> dict:
    """fitted_text, fitted_width and extra_px together -> dict(text, width, extra)."""
    shown = fitted_text(text, width, avail, token)
    return dict(text=shown, width=fitted_width(shown, width, avail, token), extra=extra_px(shown, token))


def key_column(keys, values, key_token: str = "label", value_token: str = "body") -> float:
    """Q19 / B5 (round 2 B2; "a number never shortened"): the key column of a running table. KEY_W where every value
    keeps its widest group (a number with its unit, fit.lines) whole beside it - every listed size at 100 % -, else
    what the page leaves beside that group; 0 where that is narrower than the widest word of a key: then each key is
    above its value, both on the page's width."""
    group = max((fit.text_px(g, value_token) for v in values for g in fit.lines(v, 1.0, value_token).split("\n")),
                default=0.0)
    word = max((fit.text_px(x, key_token) for k in keys for x in str(k).split()), default=0.0)
    w = min(float(KEY_W), fit.page_now_px() - theme.SPACE["s2"] - group)
    return w if w >= word else 0.0


def choice_fit(label_w: float, segments, room: float) -> tuple:
    """Q19 / B5 (round 2 B2): a labelled pick-one row in `room` px: -> (beside, joined). beside: the label beside its
    joined options with the row's s1 gaps (as before) where that fits; else the label above them. joined: the options
    in one joined row where it fits, else one option per row (each a joined row of one, the same buttons)."""
    s1, row = theme.SPACE["s1"], sum(segments) + fit.CHOICE_GAP_PX * (len(segments) - 1)
    beside = label_w + 2 * s1 + row <= room
    return beside, beside or row + s1 <= room


def key_row(kw: float):
    """A running table's row (key_column): the key and its value side by side, or the key above its value."""
    return ui.HStack(height=0, spacing=theme.SPACE["s2"]) if kw else ui.VStack(height=0)


def start_handler(state, run):
    """D4 (fix round 2026-12-25): what the Drive Start calls. The extension puts it in place of
    ``run_controller.start``, so the button (``clicked_fn=v.run.start``, both UIs) and every other caller go through
    it: an unsaved rig gets the question "Save and start" / "Cancel" first (ui/question.save_first); a saved rig, or a
    Re-run with its recording's own rig copy, starts at once."""
    from .question import save_first
    return save_first(state, run.start, "drive")


def runtime_mode_notice(manifest: dict, dev: bool = False):
    """No silent fallback (owner rule): say when the runtime kept its viewport render on, and why (D19: plain words;
    the raw reason in Developer mode)."""
    text = RW.viewport_render_text(manifest, dev)
    if text:
        W.signed(text, "warning", always=True)      # UI pass D (3.6): a signed line, not a yellow paragraph


# ------------------------------------------------------------------------------------------------ right panel
def panel(v):
    st = v.state
    footer = None
    # UI pass step D (the user's PART3 3.8): Start and its line under it are the panel's footer, below the scroll area,
    # so they are always visible; what they show and do is setup's (setup returns the footer's builder)
    with ui.VStack(spacing=0):
        with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF):
            with ui.HStack(height=0):
                with ui.VStack(spacing=theme.SPACE["s2"], height=0):
                    ui.Spacer(height=theme.SPACE["s1"])
                    if st.run and st.run.get("state") in ("releasing", "starting", "running"):
                        running(v)
                    elif st.run and st.run.get("state") in ("finished", "failed") and rig_refused_now(v):
                        # A (2026-12-25): no old result under a refused rig; item 10: a long refusal at the top
                        footer = setup(v, refusal_above=refusal_on_top_when_long(v))
                    elif st.run and st.run.get("state") in ("finished", "failed") and not v.refusal_shown_live():
                        on_top = refusal_on_top(v)               # C1: the current refusal above the old result
                        finished(v)
                        ui.Spacer(height=theme.SPACE["s2"])
                        ui.Rectangle(name="divider", height=1)
                        footer = setup(v, refusal_above=on_top)
                    else:
                        footer = setup(v, refusal_above=refusal_on_top_when_long(v))   # item 10 (message 3 D3)
                    ui.Spacer(height=theme.SPACE["s2"])
                ui.Spacer(width=theme.SPACE["s3"])
        if footer is not None:
            ui.Rectangle(name="divider", height=1)
            with ui.HStack(height=0):
                with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
                    ui.Spacer(height=theme.SPACE["s2"])
                    footer()
                    ui.Spacer(height=theme.SPACE["s2"])
                ui.Spacer(width=theme.SPACE["s3"])


def _folder_line(r, dev: bool = False):
    """The run folder, only when the run has one: a refused Start or Re-run stores a failed run without a folder
    (drive_view._folder_line, run guard 2026-12-22), and the screen must still draw the refusal and Start. Brand pass B2
    (D33, decision 9 (b)): shown in Developer mode only (the recording is on the Recordings screen)."""
    if r.get("run_dir") and dev:
        ui.Label(f"Folder: {Path(r['run_dir']).relative_to(repo_root())}", name="muted", word_wrap=True, height=0)


def _tail(text: str, n: int) -> str:
    """The last n characters, marked when the start was cut (a cut is never silent)."""
    return text if len(text) <= n else "... " + text[-n:]


def _route_row(name: str, r: dict):
    with ui.VStack():
        ui.Spacer(height=theme.SPACE["s1"])
        with ui.HStack(height=theme.SIZE["icon"]):
            ui.Spacer(width=theme.SPACE["s2"])
            ui.Label(f"{RW.route_label(name)}   {r['length_m']:.0f} m", name="body", elided_text=True,   # D5 / D34
                     tooltip=f"{name}   {r['length_m']:.0f} m")
        with ui.HStack(height=0):                        # the whole description, wrapped (it was cut at 80 characters)
            ui.Spacer(width=theme.SPACE["s2"])
            ui.Label(RW.route_description(r.get("description", "")), name="muted", word_wrap=True, height=0)


def _mode_card(selected: bool, on_click, build):
    """A mode card: selected border, the whole header clickable (the classic InvisibleButton over the top 30 px)."""
    with ui.ZStack(height=0):
        bg = ui.Rectangle(name="card")
        bg.selected = bool(selected)
        with ui.HStack(height=0):
            bar = ui.Rectangle(name="selection_bar", width=theme.BORDER["selection_bar"])
            bar.visible = bool(selected)
            with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
                ui.Spacer(height=theme.SPACE["s2"])
                build()
                ui.Spacer(height=theme.SPACE["s2"])
        ui.InvisibleButton(height=theme.SIZE["row"] + theme.SPACE["s1"], clicked_fn=on_click)


def setup(v, refusal_above: bool = False):
    st, dv = v.state, v.state.drive
    routes = v.load_routes()["routes"]
    C, S3 = theme.SIZE["control"], theme.SPACE["s3"]
    # UI pass D (3.1 a): no second "Drive" title under the panel's title bar "Drive"
    enabled = [s for s in st.rig.sensors if s.enabled]
    with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
        ui.Label("Rig", name="label", width=LABEL_W)
        W.signed(f"{rig_display_name(st)}  ({len(enabled)} sensors: {', '.join(s.id for s in enabled)})" + ("  - unsaved, will be saved" if st.dirty else ""),
                 "warning" if st.dirty else "body", always=st.dirty)      # UI pass D (3.6): a signed line, not a yellow paragraph
    ui.Label("Route", name="label", height=0)
    for n, r in routes.items():
        W.click_row(TWO_LINES, n == dv["route"], lambda _n=n: st.set_drive(route=_n),
                    build=lambda _n=n, _r=r: _route_row(_n, _r))
    beside, joined = choice_fit(LABEL_W, (70, 70), fit.page_now_px())   # Q19 / B5: as before where it fits
    with (ui.HStack(height=C, spacing=theme.SPACE["s1"]) if beside else ui.VStack(height=0, spacing=theme.SPACE["s1"])):
        ui.Label("Time", name="label", **(dict(width=LABEL_W) if beside else dict(height=0)))
        for group in ((("day", "night"),) if joined else (("day",), ("night",))):
            with (contextlib.nullcontext() if beside else ui.HStack(height=C)):
                with W.choice_row():                         # UI pass C (3.6): a pick-one choice in one joined row
                    for t in group:
                        with ui.VStack(width=0):
                            b = ui.Button(t, name="choice", width=70, clicked_fn=lambda _t=t: st.set_drive(time_of_day=_t))
                            b.selected = dv["time_of_day"] == t
                            W.choice_line(b)
                ui.Spacer()
    W.group_gap()
    ui.Label("Mode", name="heading", height=0)
    run_sel, prev_sel = dv["mode"] == "run", dv["mode"] == "preview"
    est = D.expected_disk(st.rig, st.profiles, routes.get(dv["route"], {}).get("length_m", 100.0))
    free = shutil.disk_usage(str(repo_root())).free

    def run_card():
        # UI pass step D (the user's 1420x686 window, the lead's (Z)): the title wraps when the card is narrower than
        # it ("Preview drive (no sensor data)" needs about 300 px with its radio there); the row stays a row high
        with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
            ui.Spacer(width=S3 - theme.SPACE["s2"], height=theme.SIZE["row"])
            W.radio(run_sel)                                 # UI pass C (3.1 b): drawn, not a typed "(o)" / "( )"
            ui.Label("Run with rig", name="heading", word_wrap=True)
        with ui.HStack(height=0):
            ui.Spacer(width=S3)
            ui.Label(f"All {len(enabled)} sensors of the rig are active and produce real data. What you see is what is recorded.",
                     name="body", word_wrap=True)
            ui.Spacer(width=S3)
        with ui.HStack(height=theme.SIZE["icon"] + 2, spacing=theme.SPACE["s2"]):
            ui.Spacer(width=S3)
            with ui.VStack(width=18):
                ui.Spacer()
                cb = W.checkbox()
                cb.model.set_value(bool(dv["record"]))
                cb.model.add_value_changed_fn(lambda m: st.set_drive(record=m.get_value_as_bool()))
                ui.Spacer()
            ui.Label("Record sensor data (on by default)", name="body", elided_text=True,
                     tooltip="Record sensor data (on by default)")
        with ui.HStack(height=0):
            ui.Spacer(width=S3 + 18 + theme.SPACE["s2"])
            W.signed(D.expected_head(est)                    # Q20: "up to about"; B.c: a size not known is said so
                     + ", ".join(f"{k} {D.size_text(val)}" for k, val in est["per_sensor"].items())
                     + f"   -   free on disk {D.human_bytes(free)}" + ("" if dv["record"] else "   (not kept: deleted after the run)"),
                     "muted" if dv["record"] else "warning", always=not dv["record"])      # UI pass D (3.6): a signed line, not a yellow paragraph
            ui.Spacer(width=S3)
        with ui.HStack(height=0):
            ui.Spacer(width=S3)
            # UI pass step D (3.6): the yellow sign and the text in the normal colour (was a yellow paragraph)
            W.signed("Slower than real time with RTX sensors (about 0.1x; shown live).", "warning", always=True)
            ui.Spacer(width=S3)

    def preview_card():
        # UI pass step D (the user's 1420x686 window, the lead's (Z)): the title wraps when the card is narrower than
        # it ("Preview drive (no sensor data)" needs about 300 px with its radio there); the row stays a row high
        with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
            ui.Spacer(width=S3 - theme.SPACE["s2"], height=theme.SIZE["row"])
            W.radio(prev_sel)                                # UI pass C (3.1 b): drawn, not a typed "(o)" / "( )"
            ui.Label("Preview drive (no sensor data)", name="heading", word_wrap=True)
        with ui.HStack(height=0):
            ui.Spacer(width=S3)
            # point-2 find 12 (2026-12-27): the last sentence (that only Keyboard shows the picture) is removed, false
            # since Bug 21's fix (the route follower's preview streams the chase-camera picture too)
            ui.Label("Chase camera only. Sensors are OFF. Nothing is recorded. About 0.4x to 0.8x of real time.",
                     name="body", word_wrap=True)
            ui.Spacer(width=S3)
        drivers = (("keyboard", "Keyboard"), ("route", "Route follower"))
        room = fit.page_now_px() - theme.BORDER["selection_bar"] - S3 - theme.SPACE["s1"]   # Q19 / B5: the card's row
        beside, joined = choice_fit(56, [fit.choice_px(t) for _d, t in drivers], room)
        with (ui.HStack(height=C, spacing=theme.SPACE["s1"]) if beside else ui.VStack(height=0, spacing=theme.SPACE["s1"])):
            if beside:
                ui.Spacer(width=S3)
            with (contextlib.nullcontext() if beside else ui.HStack(height=0, spacing=theme.SPACE["s1"])):
                if not beside:
                    ui.Spacer(width=S3)
                ui.Label("Driver", name="label", **(dict(width=56) if beside else dict(height=0)))
            # section 3 (user 2026-12-25): the gap between the two where the card has room for it
            gap = fit.choice_gap(["Keyboard", "Route follower"], fit.page_px() - S3 - 56 - 2 * theme.SPACE["s1"]
                                 - theme.BORDER["selection_bar"]) if beside else fit.choice_gap(["Keyboard", "Route follower"], room)
            for group in ((drivers,) if joined else ((d,) for d in drivers)):
                with (contextlib.nullcontext() if beside else ui.HStack(height=C, spacing=theme.SPACE["s1"])):
                    if not beside:                           # the inset, less where the option alone needs it
                        ui.Spacer(width=max(0.0, min(S3, room + S3 - theme.SPACE["s1"]
                                                     - fit.choice_row_px([t for _d, t in group], gap))))
                    with W.choice_row(gap=gap):              # UI pass C (3.6): a pick-one choice in one joined row
                        for drv, txt in group:
                            with ui.VStack(width=0):
                                b = ui.Button(txt, name="choice", width=0, enabled=prev_sel, clicked_fn=lambda _d=drv: st.set_drive(driver=_d))
                                theme.dim_if_unavailable(b)
                                b.selected = bool(prev_sel and dv["driver"] == drv)
                                W.choice_line(b)
                    ui.Spacer()

    _mode_card(run_sel, lambda: st.set_drive(mode="run"), run_card)
    _mode_card(prev_sel, lambda: st.set_drive(mode="preview"), preview_card)
    blk = st.simulation_blockers
    can = not st.errors and not blk
    own = v.run.busy()                                       # one run at a time: this Studio's own run first (core/run_mode),
    busy = RM.busy_refusal(own) if own else v.run.refusal()  # then a run outside this Studio, shown before the click
    busy = RW.refusal_text(busy, RW.developer(st)) or None  # B2 (D6-D8): plain words; the details in Developer mode
    if busy and not refusal_above:
        with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
            W.chip("Refused", "refused")
            ui.Label(f"Refused: {busy}", name="error", word_wrap=True)
    if busy and not own and not refusal_above:               # a run outside this Studio, or a failed check (run guard 2026-12-22)
        ui.Label(AR.RECHECK_HINT, name="muted", word_wrap=True, height=0)
        again = fitted_button(AR.RECHECK_BUTTON, 130, fit.page_now_px())   # Q19 / B5: whole on a narrower page
        with ui.HStack(height=C + theme.SPACE["s1"] + again["extra"]):
            ui.Button(again["text"], name="secondary", width=again["width"], clicked_fn=v.run.recheck)
            ui.Spacer()

    def footer():                                            # UI pass D (3.8): built by panel() below the scroll area
        room = fit.page_now_px() + fit.SCROLLBAR_PX - S3      # Q19 / B5: whole in a narrower footer (no scroll bar)
        go_text = fitted_text(("Save and start: " if st.dirty else "Start: ") + ("Run with rig" if run_sel else "Preview drive"),
                              250, room)
        with ui.HStack(height=theme.SIZE["button_main"] + extra_px(go_text), spacing=theme.SPACE["s3"]):   # UI pass C (3.6): the footer's main button
            theme.dim_if_unavailable(ui.Button(go_text, name="primary", width=fitted_width(go_text, 250, room),
                                               enabled=can and not busy, clicked_fn=v.run.start))
            ui.Spacer()
        # UI pass step B: the line under Start, at the page's width (beside the button it had about 140 px, and two lines
        # of 18 px text did not fit the 32 px row)
        ui.Label("Refused: see the top of this panel" if refusal_above else RW.drive_can_line(can, blk, RW.developer(st), st),
                 name="error" if refusal_above else "ok" if can else "error", word_wrap=True, height=0)
    return footer


def _refusal_now(v):
    """(this click's refusal or None, whether it is a run outside this Studio, the simulation-refused line or None)."""
    st = v.state
    own = v.run.busy()
    busy = RM.busy_refusal(own) if own else v.run.refusal()
    busy = RW.refusal_text(busy, RW.developer(st)) or None  # B2 (D6-D8)
    blk = st.simulation_blockers
    sim = None if (not st.errors and not blk) else RW.drive_can_line(False, blk, RW.developer(st), st)
    return busy, bool(busy and not own), sim


def rig_refused_now(v) -> bool:
    """Last fixes 2026-12-25 (A): while the open rig is refused (errors or simulation blockers), the stored run's
    result is not drawn under the refusal when it is a finished drive with a run folder and no error that is not a
    Re-run - of any rig and whatever its checks; it stays in Recordings. Review fix S1 (2026-12-25): an error or
    failure, a refused click and a Re-run's result are always drawn (core/run_words.previous_result_hidden)."""
    st = v.state
    return RW.previous_result_hidden(st.run, bool(st.errors or st.simulation_blockers))   # S1: errors always drawn


# Item 10 (message 3 D3: "with the bottom panel open, the line 'Cannot start: ...' next to Start can be cut off") and
# Bug 81 (the review of item 10: a refusal of three lines moved to the top also at 1920x1080 and 1600x900 100 %, where
# it fitted under Start at 97d3092): the footer below the scroll area (Start and its line) stays as it was wherever it
# fits the page as small as the panel gets at this window without a rebuild - the bottom panel opened as far as it
# goes (core/ui_shell.fit stops it where the 3D view keeps 200 px; PANEL_LIMITS) -, and only where it does not, the
# refusal moves to the top of the panel. The footer: a divider, s2, the 40 px Start row, the line (about 24 px a line
# of the 18 px text: the font size x 1.33), s2 and three s1 gaps.
FOOTER_FIXED_PX = 1 + 2 * theme.SPACE["s2"] + theme.SIZE["button_main"] + 3 * theme.SPACE["s1"]   # 69
FOOTER_LINE_PX = 24
VIEWPORT_KNOWN_PX = 242          # core/ui_shell: MIN_CENTER_H + the bottom tab bar + a splitter; lower is not a layout


def footer_px() -> float:
    """The width of the footer's line: the page's build-time width (fit.page_px, at most the 1600x900 page; a page is
    not rebuilt when its panel's width changes) plus the scroll bar's, which the footer does not have."""
    return fit.page_px() + fit.SCROLLBAR_PX


def viewport_h():
    """Bug 81: the 3D view's height in points as the layout fits the panels with it (ui/layout.StudioLayout.
    viewport_size of the running Studio, extension._live), or None while it is not known (no running Studio or layout:
    unit tests, before the first layout) or not a usable height."""
    import sys
    try:
        layout = getattr(getattr(sys.modules.get("mybots.studio.extension"), "_live", None), "layout", None)
        if layout is None:
            return None
        h = float(layout.viewport_size()[1])
    except Exception:                                        # noqa: BLE001  (a closing window: not known)
        return None
    return h if h >= VIEWPORT_KNOWN_PX else None


def smallest_page_h(dev: bool) -> int:
    """Bug 81: the right panel's page height below its title bar with the bottom panel opened as far as it goes at the
    3D view's height (viewport_h) - the smallest the page gets at this window without a rebuild. While that height is
    not known: the 200 px side panel every 3D view from 242 to 806 points high gets so (core/ui_shell.fit), a page of
    155 px, 119 px in Developer mode (ui/layout.DEV_TOOLBAR_GAP); 327 px at 1920x1080 100 % (a 978 px 3D view)."""
    from ..core import ui_shell as SH
    from ..core.ui_state import PANEL_LIMITS
    from .layout import DEV_TOOLBAR_GAP
    vh = viewport_h()
    if vh is None:
        side = SH.MIN_CENTER_H
    else:
        sizes = {"left": 0, "right": 0, "bottom": PANEL_LIMITS["bottom"][1]}
        side = SH.side_panel_height(SH.fit(sizes, {"left": True, "right": True, "bottom": False}, 1000.0, vh), vh)
    return int(side - theme.SIZE["panel_title"] - theme.BORDER["hairline"] - (DEV_TOOLBAR_GAP if dev else 0))


def refusal_fits_under_start(line: str, dev: bool) -> bool:
    """Bug 81: whether Start and `line` under it - its lines at the footer's build-time width (footer_px; ui/fit.py
    estimates) - fit the smallest page (smallest_page_h)."""
    return FOOTER_FIXED_PX + FOOTER_LINE_PX * len(fit.wrapped_lines(line, footer_px())) <= smallest_page_h(dev)


def refusal_on_top_when_long(v) -> bool:
    """Item 10 and Bug 81: a "Cannot start: ..." line that does not fit under Start at this window and UI scale
    (refusal_fits_under_start) is drawn at the top of the panel instead, where the page scrolls and nothing is cut
    (refusal_on_top, as with an old result on screen, C1); the footer then says "Refused: see the top of this panel".
    Where it fits it stays under Start, as at 97d3092. True when drawn."""
    _busy, _outside, sim = _refusal_now(v)
    if not sim or refusal_fits_under_start(sim, RW.developer(v.state)):
        return False
    return refusal_on_top(v)


def refusal_on_top(v) -> bool:
    """C1 (user 2026-12-23): with an old result on screen, the current refusal was pushed below the visible area (48).
    Drawn at the top of the panel, once; the setup below then points up to it. True when drawn."""
    busy, outside, sim = _refusal_now(v)
    if not busy and not sim:
        return False
    with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
        W.chip("Refused", "refused")
        ui.Label(f"Refused: {busy}" if busy else sim, name="error", word_wrap=True)
    if busy and sim:
        ui.Label(sim, name="error", word_wrap=True, height=0)
    if outside:
        ui.Label(AR.RECHECK_HINT, name="muted", word_wrap=True, height=0)
        again = fitted_button(AR.RECHECK_BUTTON, 130, fit.page_now_px())   # Q19 / B5 (review L5): as the setup's copy
        with ui.HStack(height=theme.SIZE["control"] + theme.SPACE["s1"] + again["extra"]):
            ui.Button(again["text"], name="secondary", width=again["width"], clicked_fn=v.run.recheck)
            ui.Spacer()
    ui.Spacer(height=theme.SPACE["s2"])
    return True


LIVE_TONE = dict(ok="ok", waiting="secondary", error="error")   # run_words.sensor_live_line's tones (Q9)


def running(v):
    st, r = v.state, v.state.run
    snap = v.run.snapshot or {}
    preview = r.get("mode") == "preview"
    head = "PREVIEW DRIVE - NO SENSOR DATA" if preview else "RUN WITH RIG - RECORDING" if r.get("record") else "RUN WITH RIG"
    if preview:                                              # Q19 / B5: the chip's two parts on lines of their own
        for part in ([head] if fit.chip_px(head) <= fit.page_now_px() else head.split(" - ")):   # on a narrow page
            with ui.HStack(height=theme.SIZE["icon"] + 2):
                W.chip(part, "no_sensor_data")
                ui.Spacer()
    else:
        ui.Label(head, name="heading", height=0, word_wrap=True)   # Q19 / B5: wraps on a page narrower than it
    dev = RW.developer(st)
    ui.Label(RW.running_subtitle(r, st.drive['time_of_day']), name="muted", height=0, word_wrap=True)
    runtime_mode_notice(snap.get("manifest") or {}, dev)
    if not preview:
        W.group_gap()
        ui.Label("Sensors", name="heading", height=0)
        from mybots_runtime.rig.validate import sensor_rate_hz
        on = [s for s in st.rig.sensors if s.enabled]
        want = [s.id for s in on]
        live = [snap.get("sensors", {}).get(sid) for sid in want]
        # Q9 (owner's answer, message 3): a sensor without a frame says "waiting for the first frame" in the neutral
        # colour (secondary: the size of the other lines) until its first frame is due (run_words.first_frame_waiting);
        # late, or the run ended: the red "no data". A sensor with frames keeps its line and tone (bug 69: an age that
        # is not a number is not good)
        lines = [RW.sensor_live_line(si, si.get("age_s") if si else None, snap, r, sensor_rate_hz(s, st.profiles))
                 for s, si in zip(on, live)]
        kw = key_column(want, [line for line, _tone in lines])  # Q19 / B5
        for sid, (line, tone) in zip(want, lines):
            with key_row(kw):
                ui.Label(sid, name="label", elided_text=True, tooltip=sid, **(dict(width=kw) if kw else dict(height=0)))
                # fix round 2026-12-25: the line whole, never "last 0.3...go"
                lab = ui.Label(fit.lines(line, fit.page_now_px() - (kw + theme.SPACE["s2"] if kw else 0)),
                               name=LIVE_TONE.get(tone, "error"), word_wrap=True, height=0, tooltip=line)
                fit.keep_whole(lab, line)                   # bugs 19 / 20: broken again for its drawn width
    ev = snap.get("events")
    W.group_gap()
    ui.Label("Vehicle", name="heading", height=0)
    if ev:
        vals = (f"{ev['v']:.2f} m/s", f"{ev.get('steer_fl', 0):.3f} rad", f"{snap.get('sim_s', 0):.1f} s",
                f"{snap.get('rtf') or 0:.2f}x real time")
        kw = key_column(RW.LIVE_LABELS, vals, "label", "value")                                          # Q19 / B5
        for k, val in zip(RW.LIVE_LABELS, vals):
            with key_row(kw):                                        # B2 (D15): the longer labels wrap
                ui.Label(k, name="label", word_wrap=True, height=0, **(dict(width=kw) if kw else {}))
                lab = ui.Label(fit.lines(val, fit.page_now_px() - (kw + theme.SPACE["s2"] if kw else 0), "value"),
                               name="value_left", word_wrap=True, height=0, tooltip=val)   # the unit is part of the text
                fit.keep_whole(lab, val, "value")           # fix round: whole; bugs 19 / 20: also as drawn
    else:
        ui.Label(RW.STARTING, name="muted", height=0, word_wrap=True)
    if preview and r.get("driver") == "keyboard":
        W.group_gap()
        ui.Label(RW.KEYBOARD_HEAD, name="heading", height=0, word_wrap=True)
        keys = (("W / Up", "accelerate"), ("S / Down", "brake"), ("A D / Left Right", "steer"), ("Space", RW.ESTOP_KEY), ("R", "reset to spawn"))
        kw = key_column([k for k, _v in keys], [val for _k, val in keys], "body", "caption")              # Q19 / B5
        for k, val in keys:
            with key_row(kw):                                        # B2 (D39): the longer text wraps
                ui.Label(k, name="body", word_wrap=True, height=0, **(dict(width=kw) if kw else {}))
                ui.Label(val, name="muted", word_wrap=True, height=0)
        ui.Label("held now: " + (", ".join(sorted(v.run.keys)) or "-"), name="secondary", height=0, word_wrap=True)
    if r.get("state") == "releasing":
        ui.Label(RW.releasing_text(dev), name="muted", word_wrap=True, height=0)   # B row 6 (D12)
        return
    for text, col in RM.monitor_lines(r.get("studio_context"), dev):
        ui.Label(text, name=TONE.get(col, "muted"), word_wrap=True, height=0)
    sg = r.get("studio_gpu") or {}
    if sg.get("before_mib") and dev:                         # B row 7 (D13): Developer mode; the restart warning stays
        ui.Label(RW.own_gpu_text(sg), name="muted", height=0, word_wrap=True)
    _folder_line(r, dev)
    with ui.HStack(height=theme.SIZE["control"]):
        theme.dim_if_unavailable(
            ui.Button("Stopping ..." if r.get("stopping") else "Stop", name="danger", width=120, enabled=not r.get("stopping"),
                  clicked_fn=v.run.stop))
        ui.Spacer()
    ui.Label(RW.STOP_NOTE + (RW.STOP_NOTE_DEV if dev else ""), name="muted", word_wrap=True, height=0)


def finished(v):
    r = v.state.run
    if r.get("refused"):                                     # B1 (user 2026-12-23): a refused click is not a failed run
        with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
            W.chip("Refused", "refused")
            ui.Label("Refused: " + RW.refusal_text(r["refused"], RW.developer(v.state)), name="error", word_wrap=True)   # the whole message, never cut
        return
    snap = v.run.snapshot or {}
    s = snap.get("summary") or {}
    ok = r.get("state") == "finished"
    dev = RW.developer(v.state)
    head = RW.last_drive_heading(r)                       # A (2026-12-25): rig and UTC time; M3: only for a drive
    if head:                                              # that happened (a run folder), never over a start failure
        ui.Label(head, name="heading", height=0, word_wrap=True)
    if ok and s.get("mode") == "keyboard":                # free driving: no route verdict, collisions are information
        hits = (s.get("checks", {}).get("no_body_contact", {}).get("measured") or {}).get("contacts", [])
        ui.Label(f"Preview drive ended - {len(hits)} collision(s)" if hits else "Preview drive ended - no collisions",
                 name="warning" if hits else "ok", height=0, word_wrap=True)
        for h in hits[:4]:
            ui.Label("  " + h.split(" <-> ")[-1].split("/")[-1], name="warning", height=0, word_wrap=True)
    else:                                                 # one status vocabulary with Recordings (core/run_words, P1)
        heading, tone = RW.drive_heading(r, snap)
        ui.Label(heading, name=tone, height=0, word_wrap=True)
    if r.get("error"):                                    # D24: plain words; the raw error in Developer mode
        ui.Label(RW.run_error_text(r, snap), name="error", word_wrap=True, height=0)
        if dev:
            ui.Label(_tail(str(r["error"]), 400), name="error", word_wrap=True, height=0)
    if s:
        lab = ui.Label(fit.lines(RW.drive_time_line(s, r), fit.page_now_px()), name="body", height=0, word_wrap=True)   # P13 / D25: each time labelled
        fit.keep_whole(lab, RW.drive_time_line(s, r))       # bugs 19 / 20: broken again for its drawn width
        if dev:
            ui.Label(RW.drive_time_raw(s, r), name="muted", height=0, word_wrap=True)
        for k, c in (s.get("checks") or {}).items():
            with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
                ui.Label(RW.check_word(c["passed"]), name="ok" if c["passed"] else "error", width=64)
                lab = ui.Label(fit.lines(RW.check_text(k, c), fit.page_now_px() - 64 - theme.SPACE["s2"]),   # fix round:
                               name="secondary", word_wrap=True, height=0)   # D27-D31; numbers kept with their units
                fit.keep_whole(lab, RW.check_text(k, c))    # bugs 19 / 20: broken again for its drawn width
            if dev:
                ui.Label(f"{k}  {json.dumps(c.get('measured'))}", name="muted", word_wrap=True, height=0)
        an = s.get("rtx_anomalies") or {}
        for sid, a in an.items():                         # P3: very few points, incomplete, missing sections too
            text, warn = RW.lidar_line(sid, a, RW.stream_anomalies(r.get("run_dir"), sid))   # review item 3
            text = W.signed_text(text, "warning" if warn else "muted", warn, fit.page_now_px())   # fix round: numbers whole
            W.signed(text, "warning" if warn else "muted", always=warn)      # UI pass D (3.6): a signed line, not a yellow paragraph
        m = snap.get("manifest") or {}
        runtime_mode_notice(m, dev)
        if m.get("streams"):
            ui.Label("Recorded: " + ", ".join(f"{k} {val['frames']} frames" for k, val in m["streams"].items())
                     + (" - sensor data deleted (recording off)" if r.get("sensors_deleted") else ""), name="body",
                     height=0, word_wrap=True)
        if not m.get("produces_sensor_data", True):
            W.signed("Preview drive: no sensor data was produced.", "warning", always=True)      # UI pass D (3.6): a signed line, not a yellow paragraph
    _folder_line(r, dev)


# ------------------------------------------------------------------------------------------------ over the 3D view
def overlay(v):
    st = v.state
    r = st.run
    with ui.ZStack():
        ui.Rectangle(name="window")
        if r and r.get("state") == "releasing":
            with ui.VStack():
                ui.Spacer()
                with ui.HStack(height=0):
                    ui.Spacer(width=theme.SPACE["s3"])
                    ui.Label(RW.RELEASING_SHORT, name="muted")
                ui.Spacer()
        elif r and r.get("state") in ("starting", "running"):
            if r.get("mode") == "preview":
                overlay_preview(v)
            else:
                overlay_run(v)
        else:
            overlay_map(v)


def overlay_map(v, size=(860, 600)):
    st = v.state
    routes = v.load_routes()
    car = None
    if v.run.trail:
        car = v.run.trail[-1]
    rgb = D.render_map(routes, st.drive["route"], size=size, car_xy=car, trail=v.run.trail if st.run else None)
    v._set_image(v.map_provider, "map", theme.recolor_map(rgb))     # drawn only when the map is built (no run)
    with ui.VStack(spacing=theme.SPACE["s1"]):
        with ui.HStack(height=theme.SIZE["row"]):
            ui.Spacer(width=theme.SPACE["s3"])
            ui.Label(f"Campus map (Lanelet2, campus {st.pins_info['campus_tag']}) - selected route highlighted, start green, end red",
                     name="muted")
        ui.ImageWithProvider(v.map_provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT, alignment=ui.Alignment.CENTER_TOP)


def banner(text: str, warning: bool, right=None):
    """The line over a run picture. `warning`: the Preview drive banner (NO SENSOR DATA), in the warning tint."""
    with ui.ZStack(height=theme.SIZE["control"] + theme.SPACE["s2"]):
        ui.Rectangle(name="banner_warning" if warning else "banner")
        with ui.HStack():
            ui.Spacer(width=theme.SPACE["s3"])
            if warning:
                ui.Label(text, name="warning")
            else:
                ui.Label(text, name="heading")
            ui.Spacer()
            if right:
                ui.Label(right, name="warning", width=0)      # classic: the warning colour (slower than real time)
            ui.Spacer(width=theme.SPACE["s3"])


def overlay_run(v):
    st = v.state
    snap = v.run.snapshot or {}
    rtf = snap.get("rtf")
    n = len([s for s in st.rig.sensors if s.enabled])
    # bug 27 (R-E1), as the player (67d21d9): the rows in a scrolling frame. The middle (ui/layout.py) clips only
    # across; rows taller than the middle (72 % of it for the pictures, the banner, the route row and, in Developer
    # mode, up to 5 log lines) made it taller and pushed the bottom panel down. Where they fit, nothing changes
    with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF), \
            ui.VStack(spacing=theme.SPACE["s1"]):
        banner(f"RUN WITH RIG  -  {rig_display_name(st)}  -  {n} sensors active" + ("  -  RECORDING" if st.run.get("record") else ""),
               False, f"{rtf:.2f}x real time" if rtf else "starting ...")
        sens = snap.get("sensors", {})
        with ui.HStack(spacing=theme.SPACE["s2"], height=ui.Percent(72)):
            cam = next((s for s in st.rig.sensors if s.type == "camera" and s.enabled), None)
            lid = next((s for s in st.rig.sensors if s.type == "lidar" and s.enabled), None)
            with ui.VStack(spacing=theme.SPACE["s0"]):
                if cam and cam.id in sens and v._load_file_image(v.cam_provider, "cam", sens[cam.id]["file"], max_w=640):
                    ui.Label(f"{cam.id} - camera (recorded frame {sens[cam.id]['frames']})", name="sensor_camera", height=0)
                    ui.ImageWithProvider(v.cam_provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT, alignment=ui.Alignment.CENTER_TOP)
                else:
                    ui.Label("camera: waiting for the first frame ...", name="muted", height=0)
            with ui.VStack(spacing=theme.SPACE["s0"], width=ui.Percent(42)):
                if lid and lid.id in sens:
                    src = (sens[lid.id]["file"], sens[lid.id]["frames"])
                    if v._img_cache.get("lid:src") != src:
                        try:
                            pts = np.load(sens[lid.id]["file"])[:, :3]
                            sector = D.lidar_sector(st.profiles, st.profile_of(lid))     # the profile's angle, sensor in the middle
                            v._set_image(v.lidar_provider, "lid", D.lidar_topdown(pts, sector=sector))
                            v._img_cache["lid:src"] = src
                        except Exception:               # noqa: BLE001
                            pass
                    ui.Label(RW.lidar_top_text(lid.id, sens[lid.id].get('n')), name="sensor_lidar", height=0)
                    ui.ImageWithProvider(v.lidar_provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT, alignment=ui.Alignment.CENTER_TOP)
                else:
                    ui.Label("lidar: waiting for the first scan ...", name="muted", height=0)
        routes = v.load_routes()["routes"]
        ev = snap.get("events")
        with ui.HStack(height=theme.SIZE["row"], spacing=theme.SPACE["s2"]):
            ui.Spacer(width=theme.SPACE["s2"])
            if ev and st.run.get("route") in routes:
                pts = routes[st.run["route"]]["points"]
                s = D.route_progress(pts, (ev["x"], ev["y"]))
                L = routes[st.run["route"]]["length_m"]
                ui.Label(f"route progress {s:.0f} / {L:.0f} m", name="label", width=220)
                with ui.VStack():
                    ui.Spacer()
                    ui.ProgressBar(height=theme.SIZE["icon_small"]).model.set_value(min(1.0, s / max(L, 1)))
                    ui.Spacer()
            ui.Spacer(width=theme.SPACE["s2"])
        log_tail(v)


def overlay_preview(v):
    snap = v.run.snapshot or {}
    with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF), \
            ui.VStack(spacing=theme.SPACE["s1"]):     # bug 27 (R-E1): as overlay_run (an 80 % picture row)
        banner("PREVIEW DRIVE  -  NO SENSOR DATA  -  sensors are off, nothing is recorded", True,
               f"{snap.get('rtf'):.2f}x real time" if snap.get("rtf") else "starting ...")
        stt = getattr(v.run, "stream_stats", None) or {}
        if getattr(v.run, "stream_path", None) is not None and stt.get("frames"):
            from ..drive_view import fps_text
            v.run.fps_label = ui.Label(fps_text(stt.get("fps")), name="warning", height=0)
            with ui.HStack(height=ui.Percent(80)):
                ui.ImageWithProvider(v.run.stream_provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT, alignment=ui.Alignment.CENTER_TOP)
        elif snap.get("live_image") and v._load_file_image(v.chase_provider, "chase", snap["live_image"], max_w=900):
            W.signed(RW.CHASE_VIEWPORT, "warning", always=True)      # UI pass D (3.6): a signed line, not a yellow paragraph
            with ui.HStack(height=ui.Percent(80)):
                ui.ImageWithProvider(v.chase_provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT, alignment=ui.Alignment.CENTER_TOP)
        else:
            ui.Label("starting ... (chase camera)", name="muted", height=0)
        log_tail(v, 4)


def log_tail(v, n=5):
    """The raw run.log lines: Developer mode only (D21, user 2026-12-24)."""
    r = v.state.run or {}
    if not r.get("run_dir") or not RW.developer(v.state):
        return
    p = Path(r["run_dir"]) / "run.log"
    lines = []
    try:
        lines = [ln for ln in p.read_text(errors="replace").splitlines() if ln.startswith(("[route]", "[session]", "[watchdog]"))][-n:]
    except OSError:
        pass
    with ui.VStack(height=0):
        for ln in lines:
            ui.Label(ln, name="muted", word_wrap=True, height=0)
