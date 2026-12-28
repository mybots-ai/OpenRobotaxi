"""The Calibration room screen (setup, progress, result tables) in the theme (user request 2026-12-21: "Restyle the
remaining screens ... calibration room ..."; UI only). v0.2.0 (user decision 2026-12-22): the room records
cameras and the lidar only, so the setup has no ultrasonic choice.

Same content and the same actions as the classic ``calibration_view.CalibrationView`` builders, word for word; only
the look changes (style names from ``ui/theme.py``, without dots). ``v`` is the ``CalibrationView``: its state and its
controller (``v.ctl.plan``, ``v.ctl.start``, ``v.ctl.stop``) are used as they are. Every decision (start refusals, the
options, the expected disk and minutes, the Stop button, the result rows, the state kinds) stays in
``core/calibration_core.py`` (unchanged); nothing is computed or written here.

| classic builder | here |
|---|---|
| ``build_panel`` | ``panel`` |
| ``_setup`` | ``setup`` |
| ``_progress`` | ``progress`` |
| ``_finished`` | ``finished`` |

What the theme adds (a text the classic screen does not have is listed here, nothing is replaced): an "ESTIMATE" chip
next to the expected disk / minutes line (normal view only: the Developer mode line ends with "(ESTIMATE)" itself, so
the word is shown once; UI pass step D, the user's 3.1 c), a "Refused" chip in front of every refusal, an "unsaved" chip while the rig
is unsaved, a "NOT JUDGED" chip next to a result title whose kind is not judged (rehearsal, NVIDIA crash, not used),
cards around the option groups and the tables, and fixed table columns. How it looks is NOT CONFIRMED until a Kit run.
"""
from __future__ import annotations

import omni.ui as ui

from ..core import run_words as RW
from ..core import active_runs as AR
from ..core import calibration_core as K
from ..core import calibration_words as CW              # brand pass part B (CAL1-CAL43): plain words; Developer mode as before
from ..core.plain_words import plain                      # C4: plain words on screen only
from . import fit
from . import theme
from . import widgets as W
from ..core.rig_words import rig_display_name  # screen fix 1: the file name, as the top bar
from .drive_screen import extra_px, fitted_button, fitted_text, fitted_width   # Q19 / B5: a button's words on lines

RUNNING_STATES = ("releasing", "starting", "running", "stopping")
# check state kind (calibration_core.STATE_KIND) -> the theme Label name with the same tone as the classic
# "calibration.state.<kind>" (theme.EXTERNAL_LABELS): pass good, fail error, not judged / rehearsal / stopped warning
STATE_NAME = {k[len("calibration.state."):]: theme.plain_name(k) for k in theme.EXTERNAL_LABELS
              if k.startswith("calibration.state.")}
NOT_JUDGED_KINDS = ("not_judged", "rehearsal")
# The result tables: the first columns side by side, the long values below them, each on a full-width line under
# its name (real Studio 2026-12-23, shot 38: six columns side by side left about 50 px per value column and the values
# broke inside their words, e.g. "basis=es / timate")
# Check: as wide as the longest check id, one word that cannot wrap ("CAL-U1:b01_us_slot" at 18 px, UI pass step B);
# Part shares the free width (plain part names, CAL36; their words wrap)
CHECK_COLUMNS = (("Check", 144), ("Part", 0), ("State", 96))
CHECK_LINES = ("Measured", "Limit", "Reason")
P2_COLUMNS = (("Lidar", 0), ("Target", 0))
P2_LINES = ("Dominant matId", "Share", "Expected", "OK")
LINE_NAME_PX = 112                                          # the name column of a value line ("Dominant matId")


def start_handler(state, ctl):
    """D4 (fix round 2026-12-25): what the Calibration Start calls. The extension puts it in place of
    ``calibration_controller.start``, so the button (``clicked_fn=v.ctl.start``, both UIs) and every other caller go
    through it: an unsaved rig gets the question "Save and start" / "Cancel" first (ui/question.save_first); a saved
    rig starts at once."""
    from .question import save_first
    return save_first(state, ctl.start, "calibration run")


def _state_name(kind) -> str:
    return STATE_NAME.get(str(kind), STATE_NAME["other"])


def panel(v, log_name):
    """`log_name`: calibration_view.LOG_NAME (the log file name)."""
    r = v.state.cal_run
    with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF):
        with ui.HStack(height=0):
            with ui.VStack(spacing=theme.SPACE["s2"], height=0):
                ui.Spacer(height=theme.SPACE["s1"])
                ui.Label("Calibration room", name="title", height=0, word_wrap=True)   # Q19 / B5: wraps when narrower
                if r and r.get("state") in RUNNING_STATES:
                    progress(v, r)
                else:
                    on_top = False
                    if r and r.get("state") not in (None,):
                        on_top = refusal_on_top(v)                # C1: the current refusal above the old result (35)
                        finished(v, r, log_name)
                        ui.Spacer(height=theme.SPACE["s2"])
                        ui.Rectangle(name="divider", height=1)
                    setup(v, refusal_above=on_top)
            ui.Spacer(width=theme.SPACE["s3"])


def _card(build):
    with ui.ZStack(height=0):
        ui.Rectangle(name="card")
        with ui.HStack(height=0):
            ui.Spacer(width=theme.SPACE["s3"])
            with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
                ui.Spacer(height=theme.SPACE["s2"])
                build()
                ui.Spacer(height=theme.SPACE["s2"])
            ui.Spacer(width=theme.SPACE["s3"])


def refusal_on_top(v) -> bool:
    """C1 (user 2026-12-23): with an old result on screen, a new refusal was pushed below the visible area (35). The
    current refusals and Check again are drawn at the top of the panel, once. True when drawn."""
    p = v.ctl.plan()
    if not p["refusals"]:
        return False
    for msg in p["refusals"]:
        with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
            W.chip("Refused", "refused")
            ui.Label(plain(f"Refused: {CW.refusal(msg, RW.developer(v.state))}"), name="error", word_wrap=True)
    if p.get("outside"):
        ui.Label(AR.RECHECK_HINT, name="muted", word_wrap=True, height=0)
        again = fitted_button(AR.RECHECK_BUTTON, 130, fit.page_now_px())   # Q19 / B5: whole on a narrower page
        with ui.HStack(height=theme.SIZE["control"] + theme.SPACE["s1"] + again["extra"]):
            ui.Button(again["text"], name="secondary", width=again["width"], clicked_fn=v.ctl.recheck)
            ui.Spacer()
    ui.Spacer(height=theme.SPACE["s2"])
    return True


# ------------------------------------------------------------------------------------------------ setup
def setup(v, refusal_above: bool = False):
    st, opts = v.state, v.state.calibration
    C = theme.SIZE["control"]
    p = v.ctl.plan()
    with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
        ui.Label(f"Rig: {rig_display_name(st)} ({', '.join(s['id'] for s in p['sensors']) or 'no sensors'})"
                 + ("  - unsaved, will be saved" if st.dirty else ""), name="body", word_wrap=True)
        if st.dirty:
            W.chip("unsaved", "unsaved")
    dev = CW.developer(st)
    ui.Label(CW.room_line(st, dev), name="body", word_wrap=True, height=0)
    for line in K.lidar_room_lines(p["lidars"]):             # every lidar, disabled too: its room rule, or why none
        ui.Label(plain(CW.lidar_line(line, st, dev)), name=theme.plain_name(line["style"]), word_wrap=True, height=0)

    def run_card():
        ui.Label("Run", name="heading", height=0)
        shown = [o["text"] for o in K.run_options() if o["enabled"]]   # Q19 / B5: the options in the card's width
        room = fit.page_now_px() - fit.CARD_INSET_PX - theme.SPACE["s1"] * len(shown)
        room = room if sum(fit.button_px(t) for t in shown) <= room else room / max(1, len(shown))   # else equal shares
        with ui.HStack(height=C + max([fitted_button(t, fit.button_px(t), room)["extra"] for t in shown] + [0]),
                       spacing=theme.SPACE["s1"]):
            for o in [o for o in K.run_options() if o["enabled"]]:     # user 2026-12-23: no closed judged option shown
                f = fitted_button(o["text"], fit.button_px(o["text"]), room)
                b = ui.Button(f["text"], name="segment", width=0 if f["text"] == o["text"] else f["width"],
                              enabled=o["enabled"], clicked_fn=lambda val=o["rehearsal"]: st.set_calibration(rehearsal=val))
                theme.dim_if_unavailable(b)
                b.selected = opts["rehearsal"] == o["rehearsal"]
            ui.Spacer()
        if K.run_scope_text():
            ui.Label(K.run_scope_text(), name="body", word_wrap=True, height=0)

    _card(run_card)
    e = p["expected"]
    # B fix 2 (the lead's step B pictures, shot 34): a wider gap before the chip, so at 1920 the line (about 271 px)
    # breaks before "29 min." and never between "29" and "min."
    # UI pass step D (3.1 c; the lead's text check of c4c9e31): in Developer mode the chip is not drawn, and its tooltip
    # (the basis) stays on the line, as the row's tooltip; the normal view keeps it on the chip (the row has none)
    # Fix round 2026-12-25 (the review of e382959: "about 29" / "min." at 1440 and in Developer mode; the user: "keep
    # a number and its unit on the same line"): the line's source is a planted-loss pin, so it cannot be given line
    # breaks itself; it gets a width at which Kit's own word wrap breaks only between groups (fit.kit_width). The chip
    # stays beside it when that leaves the line most of its room, else it goes under the line
    est = CW.expected_line(e) if not dev else f"Expected: {e['total_gb']:.1f} GB written, about {e['minutes']} min (ESTIMATE)"
    gap, chip_w = theme.SPACE["s6"] + theme.SPACE["s4"], (0.0 if dev else fit.chip_px("ESTIMATE"))

    def est_chip():
        W.chip("ESTIMATE", "estimate", CW.basis_text(e["basis"], dev))

    def est_rows(page):
        """The line (and the chip under it) planned for a page `page` px wide (bugs 19 / 20: built again below when
        the page is drawn at another width - a first start builds for 324 px while drawing 287, or a dragged panel)."""
        avail = page - gap - chip_w
        beside = fit.kit_width(est, avail) if not dev else None
        beside = beside if beside and beside >= 0.75 * avail else None
        est_w = beside or fit.kit_width(est, page)
        row_w = {} if est_w is None else {"width": est_w + ((gap + chip_w) if beside else 0.0)}
        with ui.VStack(spacing=theme.SPACE["s2"], height=0):      # the page's own spacing between the two rows
            with ui.HStack(height=0, spacing=theme.SPACE["s6"] + theme.SPACE["s4"],
                           tooltip=CW.basis_text(e["basis"], dev) if dev else "", **row_w):
                ui.Label(CW.expected_line(e) if not dev else f"Expected: {e['total_gb']:.1f} GB written, about {e['minutes']} min (ESTIMATE)",
                 name="body", word_wrap=True)                # B row 3 (CAL7): the old line in Developer mode
                if not dev and (beside or est_w is None):    # UI pass D (3.1 c): "(ESTIMATE)" once in Developer mode
                    est_chip()
            if not dev and not (beside or est_w is None):    # fix round: under the line
                with ui.HStack(height=theme.SIZE["icon"] + 2):
                    est_chip()
                    ui.Spacer()

    est_frame = ui.Frame(height=0)                          # bugs 19 / 20: the rows for the page as drawn
    built = [fit.page_now_px()]
    with est_frame:
        est_rows(built[0])

    def est_again():
        try:
            w = float(est_frame.computed_width)
        except Exception:                                    # noqa: BLE001  (a frame that is gone: nothing to fit)
            return
        if w <= 0 or abs(w - built[0]) < 1.0:               # drawn as built (every listed size where it fits): as is
            return
        built[0] = w
        est_frame.set_build_fn(lambda: est_rows(w))
        est_frame.rebuild()

    est_frame.set_computed_content_size_changed_fn(est_again)
    ui.Label(CW.basis_text(e["basis"], dev), name="muted", word_wrap=True, height=0)
    if CW.turntable_line(dev):                               # B row 2 (CAL8): Developer mode only
        ui.Label(CW.turntable_line(dev), name="muted", word_wrap=True, height=0)
    for msg in ([] if refusal_above else p["refusals"]):
        with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
            W.chip("Refused", "refused")
            ui.Label(plain(f"Refused: {CW.refusal(msg, dev)}"), name="error", word_wrap=True)
    if refusal_above:
        ui.Label("Refused: see the top of this panel", name="error", word_wrap=True, height=0)
    go_text = fitted_text("Save and start" if st.dirty else "Start", 190, fit.page_now_px())   # Q19 / B5: whole on a page
    with ui.HStack(height=theme.SIZE["button_main"] + extra_px(go_text)):   # UI pass C (3.6): the main button, 40 px
        theme.dim_if_unavailable(ui.Button(go_text, name="primary", width=fitted_width(go_text, 190, fit.page_now_px()),
                  enabled=not p["refusals"], clicked_fn=v.ctl.start))
        ui.Spacer()
    if p.get("outside") and not refusal_above:               # a run outside this Studio, or a failed check (run guard 2026-12-22)
        ui.Label(AR.RECHECK_HINT, name="muted", word_wrap=True, height=0)
        again = fitted_button(AR.RECHECK_BUTTON, 130, fit.page_now_px())   # Q19 / B5: whole on a narrower page
        with ui.HStack(height=C + theme.SPACE["s1"] + again["extra"]):
            ui.Button(again["text"], name="secondary", width=again["width"], clicked_fn=v.ctl.recheck)
            ui.Spacer()


# ------------------------------------------------------------------------------------------------ progress
def status_line(r, dev):
    """The "Status: ..." heading. Q10 (owner, message 3: "Yes, use the existing warning colour. A real failure stays
    red."): a run that did not stop within the time after Stop (CAL17) has the theme's warning sign (widgets.sign, in
    the warning colour) before the heading, as every warning line of the theme has; the heading keeps its size and
    colour (the theme has no heading style in the warning colour)."""
    text = f"Status: {CW.status_text(r, dev)}"
    if not CW.status_is_warning(r):
        ui.Label(text, name="heading", word_wrap=True, height=0)
        return
    with ui.HStack(height=0):
        rest = ui.Fraction(1)                               # the words' width, given explicitly (as widgets.signed)
        W.sign("warning")
        ui.Spacer(width=theme.SPACE["s1"])
        ui.Label(text, name="heading", width=rest, word_wrap=True, height=0)


def progress(v, r):
    dev = CW.developer(v.state)
    status_line(r, dev)
    for n in r.get("notes") or []:                          # Q10: "no progress", "unexpected format": a warning line
        if CW.note_is_warning(n):                           # (3.6: the yellow sign, the words in the normal colour)
            W.signed(plain(CW.note_text(n, dev)), "warning", always=True)
        else:
            ui.Label(plain(CW.note_text(n, dev)), name="secondary", word_wrap=True, height=0)
    if r.get("message"):
        ui.Label(plain(CW.message_text(r["message"], dev)), name="body", word_wrap=True, height=0)

    def deck_card():
        a = r.get("angle_deg")
        ui.Label("Deck angle: " + (f"{a:.1f} of 360 deg (measured)" if a is not None else "not turning yet"),
                 name="value_left", height=0, word_wrap=True)
        bar = ui.ProgressBar(height=theme.SIZE["icon"])
        bar.model.set_value(r.get("turn_fraction") or 0.0)
        if r.get("speed_dps") is not None:
            ui.Label(f"Deck speed: {r['speed_dps']:.2f} deg/s (measured)", name="value_left", height=0, word_wrap=True)
        if r.get("t_sim_s") is not None:
            ui.Label(f"Simulated time since the turn started: {r['t_sim_s']:.1f} s", name="value_left", height=0,
                     word_wrap=True)
        ui.Label(CW.wall_line(r.get('wall_s', 0), dev), name="muted", height=0, word_wrap=True)

    _card(deck_card)
    frames = r.get("frames") or {}
    if frames:
        W.group_gap()
        ui.Label("Frames per sensor", name="heading", height=0, word_wrap=True)   # Q19 / B5: wraps when narrower
        for sid, n in frames.items():
            ui.Label(f"{sid}: {n}", name="value_left", height=0, word_wrap=True)
    text, enabled = K.stop_button(r)
    stop_w = max(190, fit.button_px(CW.stop_text(text, dev)))   # UI pass step B: the whole text (was cut at 190 px)
    stop = fitted_button(CW.stop_text(text, dev), stop_w, fit.page_now_px())   # Q19 / B5: whole on a narrower page
    with ui.HStack(height=theme.SIZE["control"] + theme.SPACE["s1"] + stop["extra"]):
        theme.dim_if_unavailable(
            ui.Button(stop["text"], name="danger", width=stop["width"], enabled=enabled, clicked_fn=v.ctl.stop))
        ui.Spacer()
    if r.get("run_dir") and dev:                             # CAL24 (decision 9): Developer mode only
        ui.Label(f"Run folder: {r['run_dir']}", name="muted", word_wrap=True, height=0)


# ------------------------------------------------------------------------------------------------ result
def _widest(texts, token: str = "body") -> float:
    """The widest group of `texts` (a word, or a number with its unit: fit.lines), as drawn in `token`."""
    return max((fit.text_px(g, token) for t in texts for g in fit.lines(str(t), 1.0, token).split("\n")), default=0.0)


def table_plan(columns, cell_rows, line_rows) -> tuple:
    """Q19 / B5 (round 2 B2; "whole, a number never shortened"): how a result table fits the card on the page as drawn.
    -> (side, name_w): side - the cells side by side under the header, as before, where the header row (its fixed
    columns, the shared columns' titles and the gaps) fits the card (every listed size down to 1600x900 100 %); else
    each cell is a line under its name, as the long values (it was cut at the card's right edge). name_w - the name
    column of those lines, LINE_NAME_PX where the widest number of the values (with its unit) fits beside it, as
    before, else 0: the name above its value, both on the card's width."""
    room, S2 = fit.page_now_px() - fit.CARD_INSET_PX, theme.SPACE["s2"]
    side = (sum(w if w else fit.text_px(h, "caption") for h, w in columns) + S2 * (len(columns) - 1)) <= room
    values = [t for r in line_rows for _n, t, _l in r] + ([] if side else [t for r in cell_rows for _n, t, _l in r])
    numbers = [g for t in values for g in fit.lines(str(t), 1.0).split("\n") if any(ch.isdigit() for ch in g)]
    name_w = LINE_NAME_PX if LINE_NAME_PX + S2 + _widest(numbers) <= room else 0
    return side, name_w


def _value_line(name, text, label, name_w):
    """A value under its name's column (name_w px), or the name above it (name_w 0); its numbers kept whole for its
    drawn width (fit.keep_whole, bugs 19 / 20)."""
    room = fit.page_now_px() - fit.CARD_INSET_PX - ((name_w + theme.SPACE["s2"]) if name_w else 0)
    with (ui.HStack(height=0, spacing=theme.SPACE["s2"]) if name_w else ui.VStack(height=0)):
        ui.Label(name, name="column", word_wrap=True, **(dict(width=name_w) if name_w else dict(height=0)))
        fit.keep_whole(ui.Label(fit.lines(text, room), name=label, word_wrap=True, **({} if name_w else dict(height=0))),
                       text)


def _table(columns, rows, cells, lines=None, cell_lines=None):
    """A table in a card: a header row, a hairline, one entry per row. `cells(row)` draws the row's cells side by side
    (a column width of 0 shares the free width); `lines(row)` gives (name, text, label name) of the values drawn below
    them, one full-width line each (also when empty: the name stays, as the classic table's column title).
    `cell_lines(row)`: the cells as such lines, used where table_plan says the cells do not fit side by side."""
    side, name_w = table_plan(columns, [cell_lines(r) for r in rows] if cell_lines else [[("", "", "")] * len(columns)],
                              [lines(r) for r in rows] if lines else [])
    side = side or cell_lines is None

    def build():
        if side:
            with ui.HStack(height=theme.SIZE["icon"], spacing=theme.SPACE["s2"]):
                for h, w in columns:
                    ui.Label(h, name="column", **(dict(width=w) if w else {}))
            ui.Rectangle(name="divider", height=1)
        for i, row in enumerate(rows):
            if i:
                ui.Rectangle(name="divider", height=1)
            if side:
                with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
                    cells(row)
            else:                                            # Q19 / B5: each cell a line under its name
                for name, text, label in cell_lines(row):
                    _value_line(name, text, label, name_w)
            for name, text, label in (lines(row) if lines else ()):
                _value_line(name, text, label, name_w)
    _card(build)


def _cell(text, col, name="body"):
    w = col[1]
    ui.Label(text, name=name, word_wrap=True, **(dict(width=w) if w else {}))


def check_columns(check_texts, page: float = None) -> tuple:
    """UI pass step D (the lead's (Z), the user's 1420x686 window): the checks table's columns, chosen at build time.
    With Check 144 px and State 96 px, Part had 44 px of the card at 1600x900 (its words, such as "Reflectance", were
    cut) and 3 px at 1420x686. Check and Part share the free width when every word of the shown Check texts fits
    half of it on the page `page` (fit.PAGE_MIN_PX: 94 px each at 1600x900, 130 at 1920x1080); a check shown by its
    raw name ("CAL-U1:b01_us_slot", about 139 px, one word that cannot wrap) keeps CHECK_COLUMNS, as before."""
    page = fit.page_px() if page is None else page            # (Y): the drawn page, at most PAGE_MIN_PX
    check, part, state = CHECK_COLUMNS
    share = (page - fit.CARD_INSET_PX - state[1] - 2 * theme.SPACE["s2"]) / 2
    widest = max((fit.text_px(w, "body") for t in check_texts for w in str(t).split()), default=0.0)
    return ((check[0], 0), part, state) if widest <= share else CHECK_COLUMNS


def finished(v, r, log_name):
    dev = CW.developer(v.state)
    status_line(r, dev)                                     # Q10: "did not stop within 60 s of Stop" with the warning sign
    for n in r.get("notes") or []:
        if CW.note_is_warning(n) and r.get("state") != "refused":     # Q10: a warning line; a refusal stays red
            W.signed(plain(CW.note_text(n, dev)), "warning", always=True)
            continue
        ui.Label(plain(CW.note_text(n, dev)), name="error" if r.get("state") == "refused" else "secondary",
                 word_wrap=True, height=0)
    t = r.get("table")
    if not t:
        return
    with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
        ui.Label(CW.title_text(t["title"], dev), name=_state_name(t["kind"]), word_wrap=True)
        if t["kind"] in NOT_JUDGED_KINDS:
            W.chip("NOT JUDGED", "warning")
    for text, kind in t["lines"]:
        shown = CW.result_line(text, kind, dev)
        if shown is not None:
            ui.Label(shown, name=theme.plain_name(f"calibration.{kind}"), word_wrap=True, height=0)
    if t["rows"]:
        W.group_gap()
        ui.Label("Checks", name="heading", height=0)

        cols = check_columns([CW.check_text(row["check"], dev) for row in t["rows"]])   # UI pass step D (Z)

        def check_cells(row):
            c = cols
            _cell(CW.check_text(row["check"], dev), c[0])
            _cell(CW.part_text(row["part"], dev), c[1])
            _cell(CW.state_text(row["state"], dev), c[2], _state_name(row["kind"]))

        def check_lines(row):
            words = dict(measured=CW.measured_text(row, dev), limit=CW.limit_line(row, dev),
                         reason=CW.reason_text(row["reason"], dev))
            return [(n, words[n.lower()], "secondary" if n == "Reason" else "body") for n in CHECK_LINES]

        def check_cell_lines(row):                           # Q19 / B5: the same cells as lines (table_plan)
            return [(cols[0][0], CW.check_text(row["check"], dev), "body"), (cols[1][0], CW.part_text(row["part"], dev), "body"),
                    (cols[2][0], CW.state_text(row["state"], dev), _state_name(row["kind"]))]
        _table(cols, t["rows"], check_cells, check_lines, check_cell_lines)
    if t["p2"]:
        W.group_gap()
        ui.Label(CW.p2_heading(dev), name="heading", height=0, word_wrap=True)
        for cid, state in K.p2_states(t["p2"]):           # review item 4: the check's state once, not on every row
            ui.Label(CW.p2_state_line(cid, state, dev), name="secondary", height=0, word_wrap=True)

        def p2_cells(row):
            c = P2_COLUMNS
            _cell(CW.p2_lidar(row["check"], dev), c[0])
            _cell(CW.p2_target(row["target"], dev), c[1])

        def p2_lines(row):
            return [(CW.p2_column("Dominant matId", dev), str(row["dominant_matid"]), "body"),
                    ("Share", K.fmt_measured(row["share"]), "body"), ("Expected", str(row["expected"]), "body"),
                    ("OK", CW.p2_ok(row["ok_text"], dev) + (f" ({row['reason']})" if row["reason"] else ""),
                     _state_name(row["kind"]))]
        _table(P2_COLUMNS, t["p2"], p2_cells, p2_lines,
               lambda row: [(P2_COLUMNS[0][0], CW.p2_lidar(row["check"], dev), "body"),   # Q19 / B5: as lines
                            (P2_COLUMNS[1][0], CW.p2_target(row["target"], dev), "body")])
    if r.get("run_dir") and dev:                             # CAL24 (decision 9): Developer mode only
        ui.Label(f"Run folder: {r['run_dir']} (result.json, runner.log, {log_name})", name="muted", word_wrap=True,
                 height=0)
