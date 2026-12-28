"""The Recordings screen (run list, trash, player / playback, details, delete confirmation) in the theme (user request
2026-12-21: restyle the remaining screens; UI only).

Same content and the same actions as the classic ``recordings_view.RecordingsView`` builders, word for word; only the
look changes (style names from ``ui/theme.py``). ``v`` is the ``RecordingsView``: its state, caches, image providers
and its actions (``copy``, ``_trash``, ``_permanent``, ``_restore``, ``_rerun``) are used as they are. Reading a
recording stays in ``core/recordings_core.py`` (unchanged); nothing is written here.

| classic builder | here |
|---|---|
| ``build_list`` / ``_trash_list`` (left panel) | ``run_list`` / ``trash_list`` |
| ``build_player`` / ``_player_images`` / ``_image_row`` / ``_strip`` (over the 3D view) | ``player`` / ``player_images`` / ``image_row`` / ``strip`` |
| ``build_details`` / ``_details_body`` / ``_confirm`` / ``_copy_button`` (right panel) | ``details`` / ``details_body`` / ``confirm`` / ``copy_button`` |

The anomaly-marker colours of the timeline are the classic ones, now defined in the theme (``theme.MARKER_COLOR``).
Not restyled (a data picture drawn by a core module with its own colours; open item in the design doc): the lidar
top-down picture (``core/drive_core.lidar_topdown``).

v0.2.0 (user decision 2026-12-22: cameras and the roof lidar only): there is no ultrasonic player. A stream of another
type in an old or internal recording is left out by ``recordings_core.timeline`` with a visible note, which the player
shows as a warning line (``tl["notes"]``), as the classic screen does.
"""
from __future__ import annotations

import contextlib
import json
from pathlib import Path

import numpy as np
import omni.ui as ui

from ..core import recordings_core as R
from ..core import rig_words as RGW
from ..core import run_words as RW
from ..core.plain_words import na, no_streams_text, no_summary_text
from ..core.drive_core import LIDAR_HEIGHT_LEGEND, human_bytes, lidar_sector, lidar_topdown
from ..core.paths import repo_root
from . import fit
from . import theme
from . import widgets as W
from .drive_screen import extra_px, fitted_button, fitted_text, fitted_width   # Q19 / B5: a button's words on lines

FOCUS_KEY = "recordings_view:"
# run status -> chip kind (the classic STATUS_COL: PASS ok, FAIL / ABORTED / ERROR error, PREVIEW / STOPPED warning)
STATUS_CHIP = dict(PASS="ok", FAIL="error", PREVIEW="warning", STOPPED="warning", INCOMPLETE="info", ABORTED="error",
                   ERROR="error")
RUN_ROW = 3 * theme.SIZE["icon"] + theme.SPACE["s2"]
TRASH_ROW = 2 * theme.SIZE["icon"] + theme.SIZE["control"] + theme.SPACE["s3"]
TRASH_BUTTONS_PX = theme.SPACE["s2"] + 80 + 150 + 3 * theme.SPACE["s2"]   # fix round: the Restore + Delete line
STRIP_H = 18
SCRUB_GAP = theme.SPACE["s2"]                    # between the step buttons, the slider and the time (player)
SCRUB_TIME_W = 90                                # the time right of the slider
TILE_PAD = theme.SPACE["s2"]                     # inside a picture's frame, left and right (image_row)
# Bug 73 (reopened at 1920x1080 150 %; writer P2R item 4, 2026-12-27): the run list's width less the left panel's
# width. The left panel holds its content between two 16 px margins (ui/layout.StudioLayout._side; fit.HOST_PAD_PX is
# the right panel's 16 + 4) in its own scroll frame (Bug 60), and the list scrolls in a frame of its own: two vertical
# scroll bars, each kept while nothing scrolls (fit.PANEL_VBAR_PX, fit.SCROLLBAR_PX). The list as drawn was planned
# 24 px too wide (243 px in a 219 px list at 1920x1080 150 %): a row planned to fit, the date with its chip, was wider
# than the list, and so was the whole list, whose right end was cut ("3 MB" read "3 M"; the Trash button tight).
LIST_PAD_PX = 2 * fit.PANEL_MARGIN_PX + fit.PANEL_VBAR_PX + fit.SCROLLBAR_PX     # 56


def heading_text(r: dict) -> str:
    """UI pass step D (the user's 3.1 c: "Completed" once): the player heading without the status word that its chip
    beside it shows: "<name>"; a passed run over the lidar limit: "<name>  -  drive checks passed, lidar scan quality
    over the limit". The words are core/run_words.player_heading's, shown without the repeated word."""
    word = RW.status_word(r.get("status"))
    head = RW.player_heading(r)
    if RW.lidar_warning(r.get("status"), r.get("lidar_over")):
        return head.replace(f"  -  {word} - ", "  -  ", 1)
    return head.removesuffix(f"  -  {word}")


def lidar_over_text() -> str:
    """The details line of a passed run over the lidar limit, under its "Completed" chip, without "Completed - "
    (core/run_words.COMPLETED_LIDAR_OVER). Beyond 3.1 c's words (the lead's text check of c4c9e31): needs the user's
    OK; reverting its commit brings the full line back."""
    return RW.COMPLETED_LIDAR_OVER.removeprefix(RW.STATUS_WORDS["PASS"][0] + " - ")


def _status_chip(status: str, lidar_over: bool = False):
    # B.a (2026-12-25): a passed run whose lidar scan quality is over the limit is drawn in the warning colour
    kind = "warning" if RW.lidar_warning(status, lidar_over) else STATUS_CHIP.get(status, "info")
    with ui.VStack(width=0):
        ui.Spacer()
        with ui.HStack(height=theme.SIZE["icon"] + 2):
            W.chip(RW.status_word(status), kind)            # the shown word (P1); the code stays
        ui.Spacer()


# ------------------------------------------------------------------------------------------------ left: run list
def run_list(v, workspace):
    """`workspace`: recordings_view.workspace (the function; the run folder is read exactly as before)."""
    W.FOCUS.clear(FOCUS_KEY)                                 # keyboard shortcuts: this view's fields are rebuilt
    st = v.state
    runs = v.runs(refresh=True)
    C = theme.SIZE["control"]
    with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF):
        with ui.VStack(spacing=theme.SPACE["s1"], height=0):
            ui.Spacer(height=theme.SPACE["s1"])
            # Bug 73 (reopened; writer P2R item 4): the heading line and the filter field are laid out in frames that
            # clip sideways. Where the list is narrower than either (Developer mode at 175 and 200 % in the 1600, 1440
            # and 1420 windows: a list of about 100 - 140 px; "Runs (13)" with "Trash (0)" about 155 px, the filter's
            # hint about 153 px) they made the whole list as wide and cut the right end of every row, the run's size
            # too; now only their own right end is cut, as before. Where the list is as wide, they are as before.
            with ui.Frame(horizontal_clipping=True, height=C), ui.HStack(height=C):
                nt = len(R.list_trash(workspace()))
                # section 3 (the user, 2026-12-25: "The Trash view has the heading "Runs (4)". It must say "Trash"
                # with the number of recordings in the trash")
                ui.Label(f"Trash ({nt})" if st.rec["show_trash"] else f"Runs ({len(runs)})", name="heading")
                ui.Spacer()
                ui.Button(f"Trash ({nt})" if not st.rec["show_trash"] else "Back to runs", name="secondary", width=0,
                          clicked_fn=lambda: st.set_rec(show_trash=not st.rec["show_trash"]))
            if st.rec["show_trash"]:
                trash_list(v, workspace)
                return
            q = st.rec.get("filter") or ""
            with ui.Frame(horizontal_clipping=True, height=C), ui.ZStack(height=C):
                f = ui.StringField(name="search")
                W.track(f, FOCUS_KEY + "filter")
                if not q:
                    ui.Label(RW.FILTER_HINT, name="muted")
            f.model.set_value(q)
            f.model.add_end_edit_fn(lambda m: st.set_rec(filter=m.get_value_as_string()))
            sel = (v.selected() or {}).get("path")
            dev = RW.developer(st)
            for r in runs:
                text = f"{r['name']} {r['route']} {r['rig']} {RW.status_search_text(r['status'])}".lower()
                if q and not all(t in text for t in q.lower().split()):
                    continue
                W.click_row(RUN_ROW + (theme.SIZE["icon"] if _run_plan(r, dev) == "own" else 0)
                            + (len(_run_date(r, dev)) - 1) * theme.SIZE["icon"], r["path"] == sel,   # Q19 / B5
                            lambda p=r["path"]: st.select_recording(p),
                            build=lambda _r=r: _run_row(_r, dev))


def run_list_px(dev: bool) -> float:
    """The Recordings list's content width its rows are planned for (fix round 2026-12-25, the lead's A and B): the
    narrowest first-start left panel of the mode, less the host padding and the scroll bar - the normal view at
    1440x776 (310 px: 278) and Developer mode (the 240 px floor of PANEL_LIMITS: 208). Chosen when the list is built:
    rows planned for it fit every wider panel of the mode (1920, 1600, 1440; Developer mode at 1920 and 1440). Bug 73
    (reopened): the list Kit draws in those panels is 24 px narrower (LIST_PAD_PX); the plan takes trash_list_px there
    (the narrower of the two), so this width now only caps the plan where the drawn list is wider (unchanged)."""
    from ..core import ui_shell as SH
    from ..core.ui_state import PANEL_LIMITS
    left = PANEL_LIMITS["left"][0] if dev else SH.default_sizes(1440, 776)["left"]
    return float(left - fit.HOST_PAD_PX - fit.SCROLLBAR_PX)


def _run_kind(r):
    """The run's kind (third line) and its text token (warning: 18 px, muted: 16 px)."""
    mode = "Preview drive - no sensor data" if r["status"] == "PREVIEW" else "Run with rig"
    return mode + RW.driver_text(r), ("body" if r["status"] == "PREVIEW" else "caption")


def _run_plan(r, dev: bool) -> str:
    """Where a run row's status chip goes (fix round 2026-12-25): "date" - beside the date, e382959's row, when the
    first line fits the list (run_list_px); else "kind" - beside the run's kind when both fit whole; else "own" - on a
    fourth line of its own. So the kind is never more shortened than at e382959 (it has the whole line or fits) and
    the chip, "Trash (N)" and the size stay whole (no row is wider than the list). Bug 73 (as bug 32 / 80 for the
    trash rows): planned for the list as drawn where that is narrower than run_list_px (trash_list_px: UI scale 125 %
    and more, e.g. 192 px at 1440x776 125 %, 137 px at 1420x686 200 %; Bug 73 reopened: 219 px at 1920x1080 150 %,
    planned for 243 before); where it is as wide or wider, as before."""
    S2, s1, W = theme.SPACE["s2"], theme.SPACE["s1"], min(run_list_px(dev), trash_list_px(dev))
    chip = fit.chip_px(RW.status_word(r["status"]))
    if 2 * S2 + fit.text_px(RW.run_list_date(r), "body") + chip <= W:
        return "date"
    kind, tok = _run_kind(r)
    return "kind" if 2 * S2 + s1 + fit.text_px(kind, tok) + chip <= W else "own"


def date_parts(date: str, avail: float) -> list:
    """Q19 / B5 (round 2 B2): a recording's date whole - one line where it fits `avail` px (every listed size up to
    175 %), else the day and the time on lines of their own ("2026-12-25" / "14:00 UTC": the lists of 137 and 142 px
    at 200 % on the 1420 / 1440 windows)."""
    return [date] if fit.text_px(date, "body") <= avail else date.split(" ", 1)


def _run_date(r, dev: bool) -> list:
    """The run row's date lines, for the list the row is planned for (_run_plan)."""
    return date_parts(RW.run_list_date(r), min(run_list_px(dev), trash_list_px(dev)) - theme.SPACE["s2"])


def _run_row(r, dev: bool = False):
    """A run in the list: date, list line, kind, and the status chip where _run_plan puts it. Fix round 2026-12-25
    (the review of e382959, d1920_6: in Developer mode at 1920 the left panel is about 272 px and the date with the
    chip beside it, about 270 px, made every row wider than the panel: "Trash (0" and the chips were cut, "54 MB"
    showed as "54 MI"); the normal view keeps e382959's row (the lead's A: the chip beside the date)."""
    S2, s1 = theme.SPACE["s2"], theme.SPACE["s1"]
    plan = _run_plan(r, dev)

    def chip():
        _status_chip(r["status"], r.get("lidar_over"))
    date = _run_date(r, dev)
    with ui.VStack():
        ui.Spacer(height=theme.SPACE["s1"])
        with ui.HStack(height=theme.SIZE["icon"] * len(date)):
            ui.Spacer(width=S2)
            n = r["name"]
            if len(date) == 1:
                ui.Label(RW.run_list_date(r), name="body", width=0)   # P7: the folder stamp is UTC; said so
            else:                                       # Q19 / B5: the day and the time on lines of their own
                with ui.VStack(width=0):
                    for part in date:
                        ui.Label(part, name="body", width=0, height=theme.SIZE["icon"])
            ui.Spacer()
            if plan == "date":
                chip()
                ui.Spacer(width=S2)
        with ui.HStack(height=theme.SIZE["icon"]):
            ui.Spacer(width=S2)
            whole = RW.list_line(r, human_bytes(r['size'] or 0))
            if S2 + fit.text_px(whole, "body") + (S2 if dev else 0) <= trash_list_px(dev):
                ui.Label(whole, name="secondary", elided_text=True)
            else:                                       # Q19 / B5: the size whole, the route and rig shortened
                head, size = RW.list_line_parts(r, human_bytes(r['size'] or 0))
                ui.Label(head, name="secondary", elided_text=True, tooltip=whole)
                ui.Label(size, name="secondary", width=0)
            if dev:
                ui.Spacer(width=S2)                     # Developer mode: the fix round's inset (e382959 had none)
        with ui.HStack(height=theme.SIZE["icon"], spacing=s1 if plan == "kind" else 0):
            ui.Spacer(width=S2 - s1 if plan == "kind" else S2)
            mode = "Preview drive - no sensor data" if r["status"] == "PREVIEW" else "Run with rig"
            ui.Label(mode + RW.driver_text(r),
                     name="warning" if r["status"] == "PREVIEW" else "muted", elided_text=True)
            if plan == "kind":
                chip()
                ui.Spacer(width=S2 - s1)
        if plan == "own":                               # Q19 / B5: the chip whole (inset s2, less where the
            room = min(run_list_px(dev), trash_list_px(dev))   # chip alone would be cut, as a trash row's chip)
            cw = fit.chip_px(RW.status_word(r["status"]))
            with contextlib.ExitStack() as line:
                if cw > room:       # Bug 73 (reopened): a chip wider than the list made the whole list as wide and
                    # cut the size above it; in a frame that clips sideways only the chip's own end is cut, as before
                    line.enter_context(ui.Frame(horizontal_clipping=True, height=theme.SIZE["icon"]))
                with ui.HStack(height=theme.SIZE["icon"]):
                    ui.Spacer(width=max(0.0, min(S2, room - cw)))
                    chip()
                    ui.Spacer()


def _drawn_left_px(vw: float) -> float:
    """Bug 73 (reopened): the left panel as the layout draws it on this screen after a first start at a 3D view `vw`
    points wide (ui/layout.StudioLayout._draw, _least, _target): the first-start sizes fitted, each panel at least its
    title bar (the right one also its page and bar, fit.right_least_px); 3A (core/ui_shell.one_at_a_time): where both
    and the 3D view's need do not fit, the right panel is a rail and the left one is fitted beside it (wider)."""
    from ..core import ui_shell as SH
    from .layout import bar_title

    def least(side, px):
        return max(float(px), fit.PANEL_MARGIN_PX + 3 * theme.SPACE["s1"] + theme.SIZE["control"]
                   + fit.text_px(bar_title(side, "Recordings"), "heading"))
    sizes, flags = SH.default_sizes(vw, 1000.0), {"left": False, "right": False, "bottom": False}
    both = SH.fit(sizes, flags, vw, 1000.0)
    if not SH.one_at_a_time(vw, least("left", both["left"]),
                            max(least("right", both["right"]), fit.right_least_px(both["right"]))):
        return least("left", both["left"])
    return least("left", SH.fit(sizes, dict(flags, right=True), vw, 1000.0)["left"])


def trash_list_px(dev: bool) -> float:
    """Bug 32 (B5): the list width a trash row's lines are planned for. Bug 80 (the review of Bug 32: at 1920x1080
    100 % the rows were planned for 278 px in a 381 px list, so rows that fitted on one line got three): the list as it
    is drawn where that is known - the first-start left panel (core/ui_shell.default_sizes, fit; the side panels'
    widths do not depend on the height) at the drawn 3D view's width (fit.header_px: in points, so the UI scale
    counts). Bug 73 (reopened): that was taken less fit.HOST_PAD_PX and one scroll bar, 24 px wider than the list Kit
    draws (LIST_PAD_PX); now never wider than the list as drawn (_drawn_left_px less LIST_PAD_PX: 357 px at 1920x1080
    100 %, 219 px at 150 %, 254 px at 1440x776, 184 px at 1440x776 175 %), and never wider than before either, so
    where the layout draws the list wider than this plan took (3A at 175 / 200 %: 137 px planned at 1420x686 200 % in
    a 184 px list) every row keeps its plan. run_list_px (as before) while the layout has not given that width.
    Chosen when the list is built, as run_list_px; a left panel dragged narrower than its first-start size is not
    planned for (as the run rows)."""
    from ..core import ui_shell as SH
    vw = fit.header_px()
    if not vw:
        return float(run_list_px(dev))
    open_ = {k: False for k in ("left", "right", "bottom")}
    left = SH.fit(SH.default_sizes(vw, 1000.0), open_, vw, 1000.0)["left"]
    return float(min(left - fit.HOST_PAD_PX - fit.SCROLLBAR_PX, _drawn_left_px(vw) - LIST_PAD_PX))


def trash_line_plan(t: dict, width: float):
    """Bug 32 (B5): a trash row's second line - the size and when it was trashed, then its status chip - planned for a
    list `width` px wide. Both on one line when they fit as 97d3092's line did (Bug 80: its two s2 insets, the text
    and the chip; the row as before); else the words on lines of their own, one label that Kit wraps at spaces (the
    same text as before; fit.wrapped_lines: the lines it needs at most, its widths are upper bounds), and the chip on
    a line of its own, `inset` px from the left (s2, less only where the chip alone would be cut).
    -> dict(lines=how many lines the text gets, beside=the chip beside the text, inset)."""
    S2 = theme.SPACE["s2"]
    text = RW.trashed_text(human_bytes(t["size"]), t["trashed"])
    chip = fit.chip_px(RW.status_word(t["status"]))
    if 2 * S2 + fit.text_px(text, "caption") + chip <= width:
        return dict(lines=1, beside=True, inset=S2)
    lines = max(1, len(fit.wrapped_lines(text, width - 2 * S2, "caption")))
    return dict(lines=lines, beside=False, inset=S2 if S2 + chip <= width else max(0.0, float(width) - chip))


def trash_list(v, workspace):
    st = v.state
    S2 = theme.SPACE["s2"]
    items = R.list_trash(workspace())
    ui.Label(RW.TRASH_HEAD + ("  (workspace/trash)" if RW.developer(st) else ""), name="muted", word_wrap=True, height=0)
    if st.rec.get("restore_error"):                         # P5: a failed restore is said here, not only in the Log
        ui.Label(st.rec["restore_error"], name="error", word_wrap=True, height=0)
    if not items:
        ui.Label("The trash is empty.", name="muted", height=0)
    # fix round 2026-12-25 (the lead's B): Restore and Delete permanently need TRASH_BUTTONS_PX; in a narrower list
    # (Developer mode: run_list_px; bug 32: any list at a larger UI scale, trash_list_px) each has a line of its own.
    # Bug 80: the buttons keep that plan (one line only where both fit the narrowest list of the mode, as at 97d3092)
    dev = RW.developer(st)
    two = not fit.fits(TRASH_BUTTONS_PX, min(run_list_px(dev), trash_list_px(dev)))   # bug 32: at the drawn UI scale too
    icon, s0 = theme.SIZE["icon"], theme.SPACE["s0"]
    # bug 88 (Q19 / B5): alone on its line, "Delete permanently" (150 px) keeps its words whole in a list narrower than
    # its line (137 / 142 px at 200 % on the 1420 / 1440 windows): on two lines, as wide as they need
    lone = fitted_button("Delete permanently", 150, trash_list_px(dev) - 3 * S2)
    for t in items:
        plan = trash_line_plan(t, trash_list_px(dev))                   # bug 32: never wider than the list; bug 80: drawn
        more = (plan["lines"] - 1 + (0 if plan["beside"] else 1)) * (icon + s0)
        like = RW.recording_like(t["path"])
        # Q19 / B5: the date never shortened - whole before the three dots Kit puts where it shortens the route
        date = date_parts(RW.run_list_date(like), trash_list_px(dev) - S2 - fit.text_px("...", "body"))
        more += (len(date) - 1) * (icon + s0)
        with ui.ZStack(height=TRASH_ROW + more + ((theme.SIZE["control"] + theme.SPACE["s0"] + lone["extra"]) if two else 0)):
            ui.Rectangle(name="card")
            with ui.VStack(spacing=theme.SPACE["s0"]):
                ui.Spacer(height=theme.SPACE["s1"])
                for part in date[:-1]:                  # Q19 / B5: where the date alone is wider than the list, its
                    with ui.HStack(height=theme.SIZE["icon"]):    # day on a line of its own (the time stays with
                        ui.Spacer(width=S2)                       # the route below)
                        ui.Label(part, name="body", width=0, tooltip=t["name"])
                with ui.HStack(height=theme.SIZE["icon"]):
                    ui.Spacer(width=S2)
                    name = RW.recording_name(like)
                    ui.Label(name if len(date) == 1 else name[len(" ".join(date[:-1])):].lstrip(), name="body",
                             elided_text=True, tooltip=t["name"])   # REC13
                if plan["beside"]:
                    with ui.HStack(height=theme.SIZE["icon"]):
                        ui.Spacer(width=S2)
                        ui.Label(RW.trashed_text(human_bytes(t['size']), t['trashed']), name="muted")
                        ui.Spacer()
                        _status_chip(t["status"], t.get("lidar_over"))
                        ui.Spacer(width=S2)
                else:                           # bug 32: the text wrapped on its lines, the chip on a line of its own
                    with ui.HStack(height=plan["lines"] * icon + (plan["lines"] - 1) * s0):
                        ui.Spacer(width=S2)
                        ui.Label(RW.trashed_text(human_bytes(t['size']), t['trashed']), name="muted", word_wrap=True,
                                 width=ui.Fraction(1), alignment=ui.Alignment.LEFT_TOP)
                        ui.Spacer(width=S2)
                    with ui.HStack(height=theme.SIZE["icon"]):
                        ui.Spacer(width=plan["inset"])
                        _status_chip(t["status"], t.get("lidar_over"))
                        ui.Spacer()
                with contextlib.ExitStack() as line:
                    line.enter_context(ui.HStack(height=theme.SIZE["control"], spacing=theme.SPACE["s2"]))
                    ui.Spacer(width=S2)
                    ui.Button("Restore", name="secondary", width=80, clicked_fn=lambda p=t["path"]: v._restore(p))
                    if two:                                  # fix round (the lead's B): the second button under it
                        ui.Spacer()
                        line.close()
                        line.enter_context(ui.HStack(height=theme.SIZE["control"] + lone["extra"], spacing=theme.SPACE["s2"]))
                        ui.Spacer(width=S2)
                    ui.Button(lone["text"] if two else "Delete permanently", name="danger", width=lone["width"] if two else 150,
                              clicked_fn=lambda p=t["path"], n=t["size"]: v._ask(dict(kind="permanent", path=p, size=n)))
                    ui.Spacer()


# ------------------------------------------------------------------------------------------------ center: player
def player(v, fmt_t):
    """Playback over the 3D view: the pictures at the scrub time, the timeline with its markers, the scrub controls.
    `fmt_t`: recordings_view.fmt_t."""
    st = v.state
    r = v.selected()
    S2, C = theme.SPACE["s2"], theme.SIZE["control"]
    with ui.ZStack():
        ui.Rectangle(name="window")
        if r is None:
            with ui.VStack():
                ui.Spacer()
                with ui.HStack(height=0):
                    ui.Spacer(width=theme.SPACE["s3"])
                    ui.Label(RW.NO_RECORDINGS, name="muted")
                ui.Spacer()
            return
        tl = v.timeline(r["path"])
        # bug 27 (B5): the player's rows in a scrolling frame, as the Rig middle's (rig_screen.center). The middle
        # (ui/layout.py) clips only across: a player taller than the middle (its picture row is 70 % of the middle,
        # its other rows about 180 px more) made the middle taller and pushed the bottom panel down, by 15 px on
        # Recordings in Developer mode at 1920 (its tab row clipped at the window's bottom). Where the player fits it
        # fills the frame as before (the frame stretches its child); where it does not, it scrolls. Bug 27 (a, b):
        # across too where the rows ask for more than the middle has, and the legend on more rows (fit_sideways)
        frame = ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF)
        with frame:
            body = ui.VStack(spacing=theme.SPACE["s1"])
        legend = {}                                         # the marker legend's frame, items and rows, once built
        fit_sideways(frame, body, legend)
        with body:
            ui.Spacer(height=theme.SPACE["s1"])
            # B1 (review fixes 3, 2026-12-25): the middle clips since c50eb3c (ui/layout.py), so the heading and the
            # stream notes wrap in rows that grow with the text; the status chip stays after the heading
            with ui.HStack(height=0, spacing=S2):
                ui.Spacer(width=S2)
                over = RW.lidar_warning(r["status"], r.get("lidar_over"))   # B.a: the warning colour
                ui.Label(heading_text(r), name="warning" if over else "heading", width=ui.Fraction(1), height=0,
                         word_wrap=True)
                _status_chip(r["status"], r.get("lidar_over"))
                ui.Spacer(width=S2)
            for note in tl.get("notes", []):                    # D2: streams left out, with the reason
                with ui.HStack(height=0):
                    ui.Spacer(width=S2)
                    W.signed(RW.stream_note(note, RW.developer(st)), "warning", always=True)      # UI pass D (3.6): a signed line, not a yellow paragraph
                    ui.Spacer(width=S2)
            if not tl["streams"] and tl.get("notes"):
                return
            if r["status"] == "PREVIEW" or not tl["streams"]:
                with ui.VStack():
                    ui.Spacer()
                    with ui.HStack(height=0):
                        ui.Spacer(width=theme.SPACE["s3"])
                        W.signed("Preview drive: no sensor data was produced (chase-camera snapshots only)."
                                 if r["status"] == "PREVIEW" else no_streams_text(r["status"], r.get("startup_minutes")), "warning", always=True)      # UI pass D (3.6): a signed line, not a yellow paragraph; B-1: the start-up limit
                    ui.Spacer()
                return
            t0, t1 = tl["t0_ns"], tl["t1_ns"]
            t = st.rec.get("scrub_ns")
            t = t0 + (t1 - t0) // 3 if t is None else t
            player_images(v, r, tl, t, fmt_t)
            ui.Spacer()                                     # UI pass step D (3.8): the playback bar at the bottom
            strip(v, tl, t)
            with ui.HStack(height=C, spacing=SCRUB_GAP):
                ui.Spacer(width=S2)
                step = R.scrub_step_ns(tl["streams"])
                with ui.ZStack(width=C):                     # UI pass C (3.1 b): a drawn arrow, not a typed "<"
                    ui.Button("<", name=theme.face("secondary"), width=C,
                              clicked_fn=lambda: st.set_rec(scrub_ns=max(t0, t - step)))
                    W.arrow_face("secondary", "left")
                # UI pass step D (3.1 f): no time inside the slider (Slider::scrub draws its number transparent; the
                # format, the model and its rounding are unchanged); the time is the label beside it
                sl = ui.FloatSlider(name="scrub", min=0.0, max=max(1e-3, (t1 - t0) / 1e9), format="%.1f s")
                sl.model.set_value((t - t0) / 1e9)
                sl.model.add_end_edit_fn(lambda m: st.set_rec(scrub_ns=t0 + int(round(m.get_value_as_float() * 1e9))))
                with ui.ZStack(width=C):                     # UI pass C (3.1 b): a drawn arrow, not a typed ">"
                    ui.Button(">", name=theme.face("secondary"), width=C,
                              clicked_fn=lambda: st.set_rec(scrub_ns=min(t1, t + step)))
                    W.arrow_face("secondary", "right")
                ui.Label(fmt_t(t - t0), name="value", width=SCRUB_TIME_W)
                ui.Spacer(width=S2)
            items = []
            for k in theme.MARKER_COLOR:
                n = sum(1 for m in tl["markers"] if m["kind"] == k)
                items.append((k, RW.legend_text(k, n).removeprefix("| ")))   # UI pass C (3.1 b): no typed "|"
            legend.update(frame=ui.Frame(height=0), items=items, rows=[list(range(len(items)))])
            with legend["frame"]:                               # one row, as before; more where the middle is narrower
                legend_rows(items, legend["rows"])
            with ui.HStack(height=0):                           # B2 (2026-12-25): the hint on its own wrapped row
                ui.Spacer(width=S2)
                ui.Label(RW.SCRUB_HINT, name="muted", width=ui.Fraction(1), height=0, word_wrap=True)
                ui.Spacer(width=S2)
            ui.Spacer(height=S2)                                # off the middle's bottom edge (3.8)


def legend_rows(items, rows):
    """The marker legend: each kind's drawn colour bar and its words (UI pass C, 3.1 b), on `rows` (legend_plan)."""
    with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
        for row in rows:
            with ui.HStack(height=theme.SIZE["icon"] + 2, spacing=theme.SPACE["s3"]):
                ui.Spacer(width=theme.SPACE["s2"])
                for i in row:
                    k, text = items[i]
                    with ui.HStack(width=0, spacing=theme.SPACE["s1"]):
                        with ui.VStack(width=theme.SPACE["s1"]):
                            ui.Spacer()
                            ui.Rectangle(name=f"marker_{k}", width=theme.SPACE["s1"], height=theme.SIZE["icon_small"])
                            ui.Spacer()
                        ui.Label(text, name="caption", width=0)
                ui.Spacer()


def legend_plan(items, visible: float) -> list:
    """Bug 27 (a): the legend's rows for a middle `visible` px wide - as many kinds per row as fit after the row's s2
    inset and its s3 gaps (fit.pack_rows; the words' widths by fit.text_px). One row where they fit, as before."""
    s1, s3 = theme.SPACE["s1"], theme.SPACE["s3"]
    widths = [2 * s1 + fit.text_px(text, "caption") for _k, text in items]
    return fit.pack_rows(widths, visible - theme.SPACE["s2"] - 2 * s3, s3)


def fit_sideways(frame, body, legend):
    """Bug 27 (a, b; the lead's Kit pictures of e1074cf): the player's rows ask for more than the middle has where
    their least widths add up to more (omni.ui then lays them out at those widths and cuts them: four picture tiles
    took about 180 px each, so in Developer mode at 1920x1080, a middle of about 430 px, the forward button, the time
    and the legend were cut; at 1420x686 the legend was). Each time the frame or its rows are drawn at another width:
    the legend goes on the rows the frame's width needs (one where it fits, as before), and the frame scrolls across
    (horizontal policy AS_NEEDED) where the rows are wider than what the frame shows of them, so every control can be
    reached; where they fit, the policy stays ALWAYS_OFF and nothing changes. What the frame shows: its width less the
    vertical scroll bar's, which it keeps also where nothing scrolls (the same pictures: 18 px right of the rows at
    1920x1080 against 6 px at 78e514d - bug 87, left as it is)."""
    def again():
        try:
            fw, bw = float(frame.computed_width), float(body.computed_width)
        except Exception:                                    # noqa: BLE001  (a frame that is gone: nothing to fit)
            return
        if fw <= 0:
            return
        shown = fw - fit.SCROLLBAR_PX
        if legend.get("frame") is not None:
            rows = legend_plan(legend["items"], shown)
            if rows != legend["rows"]:
                legend["rows"] = rows
                legend["frame"].set_build_fn(lambda: legend_rows(legend["items"], rows))
                legend["frame"].rebuild()
        want = ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED if bw > shown + 0.5 else ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF
        if frame.horizontal_scrollbar_policy != want:
            frame.horizontal_scrollbar_policy = want

    for w in (frame, body):
        try:
            w.set_computed_content_size_changed_fn(again)
        except Exception:                                    # noqa: BLE001  (a widget without the callback: as before)
            pass


def player_images(v, r, tl, t, fmt_t):
    """The pictures (camera, lidar) in one row (recordings_core.PLAYER_TYPES: cameras and lidars only)."""
    d = Path(r["path"])
    images = dict(tl["streams"])
    if images:
        image_row(v, d, tl, images, t, fmt_t)


CHECK_TEXT_RIGHT_PX = 40                         # B fix 2: the checks' right margin (396 - 64 - 8 - 8 - 40 = 276 px)
DETAILS_INSET_PX = theme.SPACE["s2"]             # fix round 2026-12-25: the details page's inset (the 8 px above)


def image_row(v, d, tl, streams, t, fmt_t):
    """Display fix B.b (2026-12-25): every tile is an equal share of the free width (ui.Fraction(1); fit.player_tiles
    is the same split in numbers) and nothing in a tile asks for a width of its own: the headings and notes wrap
    inside the tile, the picture keeps its aspect (PRESERVE_ASPECT_FIT). With 5 streams or a 1920x1200 camera the row
    no longer pushes the right panel off screen. UI pass step D (3.8): every picture in an equal frame (the tile's
    card, with TILE_PAD inside it left and right)."""
    legend = False
    with ui.HStack(spacing=fit.PLAYER_TILE_GAP, height=ui.Percent(70)):
        for sid, s in streams.items():
            with ui.VStack(width=ui.Fraction(1)):
                with ui.ZStack():
                    ui.Rectangle(name="card")
                    with ui.HStack():
                        ui.Spacer(width=TILE_PAD)
                        with ui.VStack(spacing=theme.SPACE["s0"]):
                            ui.Spacer(height=theme.SPACE["s1"])
                            legend = _tile(v, d, tl, sid, s, t, fmt_t) or legend
                            ui.Spacer(height=theme.SPACE["s1"])
                        ui.Spacer(width=TILE_PAD)
    if legend:            # B fix 2 (the lead's step B pictures): at the row's full width, not in the narrow lidar tile,
        ui.Label(LIDAR_HEIGHT_LEGEND, name="muted", height=0, word_wrap=True)   # so "2" / "m or more" is not cut


def _tile(v, d, tl, sid, s, t, fmt_t) -> bool:
    """One stream's heading and picture in its frame. True when a lidar picture is drawn (its colours are explained
    under the row, user 2026-12-24)."""
    i = R.frame_at(s, t)
    if i is None:
        ui.Label(f"{sid}: before its first frame", name="muted", word_wrap=True, height=0)
        ui.Spacer()
        return False
    lag_ms = (t - s["t_ns"][i]) / 1e6
    marks = [m["kind"] for m in tl["markers"] if m["sensor"] == sid and m.get("index") == i]
    ui.Label(RW.frame_text(sid, i, len(s['t_ns']), fmt_t(s['t_ns'][i] - tl['t0_ns']), lag_ms, marks),
             name="error" if marks else "secondary", word_wrap=True, height=0)
    f = d / "sensors" / sid / s["files"][i]
    prov = v._provider(sid)                      # one image provider per stream, as the classic row
    key = str(f)
    if v._shown.get(sid) != key:
        try:
            if s["type"] == "camera":
                from PIL import Image
                im = Image.open(f).convert("RGB")
                im.thumbnail((640, 360))
                rgb = np.asarray(im)
            else:
                meta = R._json(d / "sensors" / sid / "meta.json") or {}       # the recorded profile
                sector = lidar_sector(v.state.profiles, meta.get("profile")) if meta.get("profile") else None
                rgb = lidar_topdown(np.load(f)[:, :3], size=(400, 300), sector=sector)
            v._set_image(prov, rgb)
            v._shown[sid] = key
        except Exception as e:              # noqa: BLE001
            ui.Label(RW.FRAME_UNREADABLE + (f" ({f.name}: {e})" if RW.developer(v.state) else ""), name="error",
                     word_wrap=True, height=0)
            return False
    ui.ImageWithProvider(prov, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT, alignment=ui.Alignment.CENTER_TOP)
    if s["type"] == "lidar":                     # what the colours mean (user 2026-12-24): under the row
        return True
    return False


def strip_image(tl, t, W_=900, H=STRIP_H):
    """The timeline as an RGB image (pure numpy): played part, anomaly markers, the scrub cursor. The geometry is the
    classic ``RecordingsView._strip``; the colours are theme tokens (markers: ``theme.MARKER_COLOR``)."""
    img = np.empty((H, W_, 3), np.uint8)
    img[:, :] = theme.color_tuple("bg.card")[:3]
    t0, t1 = tl["t0_ns"], max(tl["t1_ns"], tl["t0_ns"] + 1)
    x = lambda tt: int((tt - t0) / (t1 - t0) * (W_ - 1))  # noqa: E731
    img[H // 2 - 2:H // 2 + 2, :x(t)] = theme.color_tuple("text.secondary")[:3]
    for m in tl["markers"]:
        c = theme.hex_rgb(theme.MARKER_COLOR[m["kind"]]) if m["kind"] in theme.MARKER_COLOR else theme.color_tuple("text.primary")[:3]
        xx = x(m["t_ns"])
        img[:, max(0, xx - 1):xx + 2] = c
    xx = x(t)
    img[:, max(0, xx - 1):xx + 2] = theme.color_tuple("accent")[:3]
    return img


def strip(v, tl, t):
    img = strip_image(tl, t)
    H, W_ = img.shape[:2]
    v.strip_provider.set_bytes_data(np.concatenate([img, np.full((H, W_, 1), 255, np.uint8)], -1).flatten().tolist(), [W_, H])
    # UI pass step D (3.8): the mark bar has the slider's ends. Its row has the slider row's widths and gaps (player:
    # s2 | step back | slider | step forward | time | s2, SCRUB_GAP between each), so both ends match by construction
    # (the lead's pictures of cd30492: one SCRUB_GAP was missing on each side)
    S2, C = theme.SPACE["s2"], theme.SIZE["control"]
    with ui.HStack(height=H + 4, spacing=SCRUB_GAP):
        ui.Spacer(width=S2)
        ui.Spacer(width=C)                                  # under the step back button
        ui.ImageWithProvider(v.strip_provider, fill_policy=ui.IwpFillPolicy.IWP_STRETCH)
        ui.Spacer(width=C)                                  # under the step forward button
        ui.Spacer(width=SCRUB_TIME_W)                       # under the time
        ui.Spacer(width=S2)


# ------------------------------------------------------------------------------------------------ right: details
def details(v, vehicle_label, vehicle_missing):
    """`vehicle_label`, `vehicle_missing`: the recordings_view functions (pins look-ups, unchanged)."""
    st = v.state
    r = v.selected()
    footer = None
    with ui.VStack(spacing=0):
        with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF):
            with ui.HStack(height=0):
                with ui.VStack(spacing=theme.SPACE["s2"], height=0):
                    ui.Spacer(height=theme.SPACE["s1"])
                    footer = details_body(v, st, r, vehicle_label, vehicle_missing)
                ui.Spacer(width=fit.PAGE_RIGHT_PX)          # right margin: wrapped text is never clipped (UI pass B: 12)
        if footer:              # UI pass step D (3.8): Delete stands apart, at the bottom of the panel (always visible)
            ui.Rectangle(name="divider", height=1)
            with ui.HStack(height=0):
                with ui.VStack(height=0):
                    ui.Spacer(height=theme.SPACE["s2"])
                    footer()
                    ui.Spacer(height=theme.SPACE["s2"])
                ui.Spacer(width=fit.PAGE_RIGHT_PX)


def details_body(v, st, r, vehicle_label, vehicle_missing):
    """The details of run `r`. Returns the panel's footer (Delete; details draws it below the scroll area), or None."""
    C = theme.SIZE["control"]
    from .question import QUESTION
    if st.rec.get("confirm"):                                # D6 (fix round 2026-12-25): the delete question in the
        QUESTION.show("delete", lambda: confirm(v, st.rec["confirm"]) if st.rec.get("confirm") else None,   # question
                      lambda: st.set_rec(confirm=None), pending=lambda: bool(st.rec.get("confirm")))     # window
    else:
        QUESTION.hide("delete")
    if r is None:
        ui.Label("Select a run.", name="muted", height=0)
        return
    d = Path(r["path"])
    s = R._json(d / "summary.json") or {}
    m = R._json(d / "manifest.json") or {}
    dev = RW.developer(st)
    ui.Label(RW.recording_title(r, dev), name="title", height=0, word_wrap=True)
    with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
        _status_chip(r["status"], r.get("lidar_over"))
        if not s:                                            # B6: no summary.json (running, or ended without one)
            ui.Label(f"{RW.run_route_text(r)} - {no_summary_text(r['status'])}", name="body",
                     word_wrap=True)
        else:
            lab = ui.Label(fit.lines(RW.rec_time_line(s), fit.page_now_px() - DETAILS_INSET_PX - fit.chip_px(
                RW.status_word(r["status"])) - theme.SPACE["s2"]), name="body", word_wrap=True)    # REC29
            fit.keep_whole(lab, RW.rec_time_line(s))        # bugs 19 / 20: broken again for its drawn width
    if RW.lidar_warning(r["status"], r.get("lidar_over")):     # B.a (2026-12-25): never "all checks passed"
        W.signed(lidar_over_text(), "warning", always=True)      # needs the user's OK; UI pass D (3.6): a signed line
    if s and dev:
        ui.Label(f"sim {na(s.get('sim_s'))} s - RTF {na(s.get('realtime_factor'))} - mode {s.get('mode', '')}",
                 name="muted", word_wrap=True, height=0)
    if dev and (d / "error.txt").is_file():                  # REC20: the error details, Developer mode
        ui.Label("error.txt: " + (d / "error.txt").read_text(errors="replace")[-600:], name="error", word_wrap=True, height=0)
    pins = {k: val.get("tag") for k, val in (m.get("pins") or {}).items()}
    no_car = vehicle_missing(m)
    if no_car:
        W.warn_box([("! " + R.VEHICLE_MISSING, "head"), (RW.vehicle_missing_text(pins.get('vehicle')), "text")], "warning")
    if not m:                                                # B6: no manifest.json yet
        ui.Label(RW.INPUTS_MISSING + (" (no manifest.json)" if dev else ""), name="muted", word_wrap=True, height=0)
    else:
        ui.Label(RW.inputs_line(r['rig'], pins.get('environment'),
                                vehicle_label(st, pins.get('vehicle')) if pins.get('vehicle') else 'not available yet',
                                s.get('time_of_day', m.get('time_of_day')), m.get('session_mode'),
                                (m.get('rig') or {}).get('sha256'), dev),
                 name="muted", word_wrap=True, height=0)
    W.group_gap()
    ui.Label("Checks", name="heading", height=0)
    for k, c in (s.get("checks") or {}).items():
        with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
            ui.Label(RW.check_word(c["passed"]), name="ok" if c["passed"] else "error", width=64)
            lab = ui.Label(fit.lines(RW.check_text(k, c), fit.page_now_px() - DETAILS_INSET_PX - 64 - theme.SPACE["s2"]
                               - CHECK_TEXT_RIGHT_PX), name="secondary", word_wrap=True, height=0)   # REC35-REC40
            fit.keep_whole(lab, RW.check_text(k, c))        # bugs 19 / 20: broken again for its drawn width
            # B fix 2 (the lead's step B pictures, shot 25): a right margin, so at 1920 the text column (about 276 px)
            # never breaks a number from its unit or inside it ("(limit 0." / "75 m)"); Kit breaks at spaces and dots
            ui.Spacer(width=CHECK_TEXT_RIGHT_PX)
        if dev:
            ui.Label(f"{k}  {json.dumps(c.get('measured'))}", name="muted", word_wrap=True, height=0)
    an = s.get("rtx_anomalies") or m.get("rtx_anomalies") or {}
    if an:
        W.group_gap()
        ui.Label(RW.LIDAR_HEAD, name="heading", height=0, word_wrap=True)
        for sid, a in an.items():                       # P2: very few points / incomplete over their limits colour it
            text, bad = RW.lidar_line(sid, a, RW.stream_anomalies(d, sid))   # A2: meta.json, else the manifest
            text = W.signed_text(text, "warning" if bad else "body", bad, fit.page_now_px() - DETAILS_INSET_PX)   # fix round
            W.signed(text, "warning" if bad else "body", always=bad)      # UI pass D (3.6): a signed line, not a yellow paragraph
    ge = (m.get("gpu_environment") or {}).get("at_start") or {}
    note = RW.gpu_note(ge, RW.developer(st))            # P11: read at the start only; B1: the app alone is a calm line
    if note and note[0] == "info":
        for text, how in note[1]:
            ui.Label(text, name="muted", word_wrap=True, height=0)
    elif note:
        W.warn_box(note[1])
    ra = R.rerun_args(d)
    old_notes = R.old_rig_notes(d)
    for note in old_notes:                              # recorded under rules that no longer hold: shown as recorded, never changed
        W.signed("! " + note, "warning")                # UI pass D (3.1 b, 3.6): a drawn sign, not a typed "!"
    rig_refused = None if old_notes else RGW.recorded_rig_refusal(ra["rig"])   # bug 23: any other refusal of its rig
    if rig_refused:
        W.signed("! " + RGW.rerun_not_available_note(rig_refused), "warning")
    for sid, ln in (m.get("camera_lens_models") or {}).items():
        if ln.get("simulated_as") == "pinhole_substitute":
            W.signed(RW.lens_text(sid, ln.get('model')), "warning", always=True)      # UI pass D (3.1 b, 3.6): a drawn sign
    ui.Label(RW.size_line(human_bytes(r['size'] or 0)), name="muted", word_wrap=True, height=0)   # REC49
    if dev:                                                  # decision 9 (b): the folder in Developer mode
        ui.Label(f"Folder: {d.relative_to(repo_root()) if repo_root() in d.parents else d}  -  {human_bytes(r['size'] or 0)}",
                 name="muted", word_wrap=True, height=0)
    cli = f"python3 -m mybots_runtime.cli_run --rig {Path(ra['rig']).relative_to(repo_root()) if repo_root() in Path(ra['rig']).parents else ra['rig']} --route {ra['route']} --time-of-day {ra['time_of_day']}" + (" --mode preview" if ra["mode"] == "preview" else "")
    if dev:                                                  # REC50: the command line in Developer mode
        ui.Label("CLI: " + cli, name="muted", word_wrap=True, height=0)
    avail = fit.page_now_px() - theme.SPACE["s2"]          # Q19 / B5: a button and the gap after it on the page
    side = side_by_side([150, 150] if dev else [150], avail)
    with (ui.HStack(height=C, spacing=theme.SPACE["s2"]) if side else ui.VStack(height=0, spacing=theme.SPACE["s2"])):
        copy_button(v, "folder", str(d), "Copy folder path", side, avail)  # decision 9 (b): kept (ROS 2 tools)
        if dev:
            copy_button(v, "cli", cli, "Copy CLI command", side, avail)
        if side:
            ui.Spacer()
    running = st.run and st.run.get("state") in ("releasing", "starting", "running")
    side = side_by_side([190, 120] if dev else [190], avail)
    with (ui.HStack(height=C, spacing=theme.SPACE["s2"]) if side else ui.VStack(height=0, spacing=theme.SPACE["s2"])):
        rerun_text = fitted_text("Re-run with same inputs", 190, avail)
        with button_place(side, rerun_text):
            theme.dim_if_unavailable(ui.Button(rerun_text, name="secondary", width=fitted_width(rerun_text, 190, avail),
                  # refused: a sensor type not in this version; missing (bug 23): also a rig the design rules refuse;
                  # rig_refused: any other refusal of its rig. The note above (R.old_rig_notes, or ours) says which
                  enabled=not running and not no_car and not ra["refused"] and not ra["missing"] and not rig_refused
                  and ra["route"] is not None and Path(ra["rig"]).exists(),
                  clicked_fn=lambda: v._rerun(ra, r["path"])))
        if dev:                                              # REC51: Developer mode
            man_text = fitted_text("Hide manifest" if st.rec["show_manifest"] else "Manifest...", 120, avail)
            with button_place(side, man_text):
                ui.Button(man_text, name="secondary", width=fitted_width(man_text, 120, avail),
                          clicked_fn=lambda: st.set_rec(show_manifest=not st.rec["show_manifest"]))
        if side:
            ui.Spacer()
    refused_line = RW.rerun_refused_line(st.run, r["path"], dev)    # a refused Re-run of this recording: said here
    if refused_line:
        ui.Label(refused_line, name="error", word_wrap=True, height=0)

    def footer():                                            # UI pass step D (3.8): drawn by details, at the bottom
        room = avail + fit.SCROLLBAR_PX                      # Q19 / B5: below the scroll area (no scroll bar)
        delete_text = fitted_text(f"Delete ({human_bytes(r['size'] or 0)})", 150, room)
        delete_w = fitted_width(delete_text, 150, room)
        with ui.HStack(height=C + extra_px(delete_text), spacing=theme.SPACE["s2"]):
            theme.dim_if_unavailable(ui.Button(delete_text, name="danger", width=delete_w, enabled=not running,
                      clicked_fn=lambda: v._ask(dict(kind="trash", path=r["path"], size=r["size"]))))
            ui.Spacer()
    ui.Label(RW.rerun_note(na(pins.get('environment')), na(pins.get('vehicle')), st.drive.get("record", True)), name="muted",
             word_wrap=True, height=0)                   # P17: says what a re-run drives
    if st.rec["show_manifest"] and dev:
        txt = json.dumps({k: val for k, val in m.items() if k not in ("layers",)}, indent=1, default=str)
        ui.Label("manifest.json (layer hashes omitted)", name="label", height=0, word_wrap=True)   # Q19 / B5
        with ui.ZStack(height=320):
            ui.Rectangle(name="card")
            with ui.ScrollingFrame():
                shown = txt if len(txt) <= 20000 else txt[:20000] + "\n... (cut after 20000 characters; the whole file is manifest.json in the run folder)"
                ui.Label(shown, name="muted", word_wrap=True)
    return footer


def confirm(v, c):
    """The delete confirmation: to the workspace trash first (restorable), permanently as a separate step. The size is
    read from the folder each time it is drawn (B3, user 2026-12-23: "Delete permanently says 0 MB while the list says
    409 MB"): a size kept from the click can be out of date."""
    st = v.state
    name = Path(c["path"]).name
    if Path(c["path"]).is_dir():
        c = dict(c, size=R.dir_size(Path(c["path"])))
    who = RW.recording_like(c["path"])
    if c["kind"] == "trash":
        lines = RW.confirm_lines("trash", who, human_bytes(c.get('size') or 0))      # REC59 / REC60
        ok_txt, fn = f"Move to trash ({human_bytes(c.get('size') or 0)})", lambda: v._trash(c["path"])
    else:
        lines = RW.confirm_lines("permanent", who, human_bytes(c.get('size') or 0))
        ok_txt, fn = f"Delete permanently ({human_bytes(c.get('size') or 0)})", lambda: v._permanent(c["path"])
    if RW.developer(st):
        lines.append((name, "dim"))
    if c.get("refused"):                                     # still being written, or the check failed (run guard 2026-12-22)
        lines.append(("Refused: " + RW.refusal_text(c["refused"], RW.developer(v.state)), "text"))
    W.warn_box(lines, "error")
    with ui.HStack(height=theme.SIZE["control"], spacing=theme.SPACE["s2"]):
        # UI pass step D (1600x900, and the user's 1420x686 window: the lead's (Z)): both buttons as wide as their text
        # (Kit sizes them); Cancel 90 px and the delete button 270 px made the row 368 px, the page at 1600x900 has
        # 324 px and at 1420x686 283 px
        ui.Button("Cancel", name="secondary", width=0, clicked_fn=lambda: st.set_rec(confirm=None))
        theme.dim_if_unavailable(ui.Button(ok_txt, name="danger", width=0, clicked_fn=fn, enabled=not c.get("refused")))
        ui.Spacer()
    if c.get("refused"):                                     # its own row: beside the two it was past the panel's edge
        with ui.HStack(height=theme.SIZE["control"], spacing=theme.SPACE["s2"]):    # (real Studio, 2026-12-23)
            ui.Button("Check again", name="secondary", width=110, clicked_fn=lambda: v._ask(dict(c, refused=None)))
            ui.Spacer()


def copy_button(v, what, text, caption, side: bool = True, avail: float = 1e9):
    done = v.state.rec.get("copied") == what
    copy_text = fitted_text("Copied" if done else caption, 150, avail)   # Q19 / B5: whole on a narrower page
    with button_place(side, copy_text):
        ui.Button(copy_text, name="secondary", width=fitted_width(copy_text, 150, avail),
                  clicked_fn=lambda: v.copy(what, text))


def side_by_side(widths, avail: float) -> bool:
    """Q19 / B5 (round 2 B2): whether buttons of these widths fit side by side in `avail` px (each with the s2 gap
    before the next one or the row's end), as they are drawn where the page has room."""
    return sum(widths) + theme.SPACE["s2"] * (len(widths) - 1) <= avail


@contextlib.contextmanager
def button_place(side: bool, shown: str):
    """A button's place (round 2 B2): in the row it shares with the others where they fit side by side, as before;
    else a row of its own, as high as its text's lines (drive_screen.fitted_text), with the space after it."""
    if side:
        yield
        return
    with ui.HStack(height=theme.SIZE["control"] + extra_px(shown), spacing=theme.SPACE["s2"]):
        yield
        ui.Spacer()
