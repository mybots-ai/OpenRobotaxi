"""Small building blocks shared by the redesigned screens: chips, warning boxes, fact rows, tracked text fields and
clickable rows. Style names only (``ui/theme.py``); no colour, size or radius is written here."""
from __future__ import annotations

import contextlib
from typing import Callable, Iterable, List, Optional, Sequence, Tuple

import omni.ui as ui

from ..core.shortcuts import FOCUS, track_field
from . import fit
from . import theme

CHIP_KINDS = ("estimate", "not_confirmed", "refused", "no_sensor_data", "blind", "approximation", "unknown", "info",
              "example", "read_only", "unsaved", "ok", "error", "warning")
ROW_PX = theme.SIZE["row"]


def chip(text: str, kind: str, tooltip: str = ""):
    """A chip with its full text (never only an icon). `kind`: a theme chip kind, or "sensor:<type>" (an outline in
    the sensor's colour)."""
    if kind.startswith("sensor:"):
        t = kind[7:]
        t = t if t in theme.SENSOR_COLOR else "radar"
        rect, lab = f"sensor_{t}_empty", f"sensor_{t}"
    else:
        k = kind if kind in CHIP_KINDS else "info"
        rect, lab = f"chip_{k}", f"chip_{k}"
    with ui.ZStack(width=0, height=theme.SIZE["icon"] + 2):
        ui.Rectangle(name=rect)
        with ui.HStack(width=0):
            ui.Spacer(width=theme.SPACE["s1"] + 2)
            ui.Label(text, name=lab, width=0, tooltip=tooltip)
            ui.Spacer(width=theme.SPACE["s1"] + 2)


def chip_wrapped(text: str, kind: str, tooltip: str = ""):
    """A chip as wide as its row, its text wrapped: for a chip that does not fit beside other content in the panel
    (user request 2026-12-22, step 2: long text wraps; the panel is never widened). Same text, colours and tooltip as
    :func:`chip`."""
    if kind.startswith("sensor:"):
        t = kind[7:]
        t = t if t in theme.SENSOR_COLOR else "radar"
        rect, lab = f"sensor_{t}_empty", f"sensor_{t}"
    else:
        k = kind if kind in CHIP_KINDS else "info"
        rect, lab = f"chip_{k}", f"chip_{k}"
    with ui.ZStack(height=0):
        ui.Rectangle(name=rect)
        with ui.VStack(height=0):
            ui.Spacer(height=theme.SPACE["s0"])
            with ui.HStack(height=0):
                ui.Spacer(width=theme.SPACE["s1"] + 2)
                ui.Label(text, name=lab, word_wrap=True, tooltip=tooltip)
                ui.Spacer(width=theme.SPACE["s1"] + 2)
            ui.Spacer(height=theme.SPACE["s0"])


def chip_rows(chips: Sequence, per_row: int = 2, avail: float = None):   # D (Y): None: the page (fit.page_px())
    """Chips in rows of at most `per_row` (omni.ui has no flow layout): a row also breaks before a chip that would
    make it wider than `avail` (px, ``ui/fit.py``), and a chip wider than `avail` on its own is drawn wrapped
    (:func:`chip_wrapped`), so the row never widens the panel (2026-12-22, step 2)."""
    avail = fit.page_px() if avail is None else avail
    rows = fit.pack_rows([fit.chip_px(c.text) for c in chips], avail, theme.SPACE["s1"], per_row)
    for row in rows:
        if len(row) == 1 and not fit.fits(fit.chip_px(chips[row[0]].text), avail):
            c = chips[row[0]]
            chip_wrapped(c.text, c.kind, c.tooltip)
            continue
        with ui.HStack(height=theme.SIZE["icon"] + 2, spacing=theme.SPACE["s1"]):
            for i in row:
                chip(chips[i].text, chips[i].kind, chips[i].tooltip)
            ui.Spacer()


def warn_box(lines: Iterable[Tuple[str, str]], kind: str = "warning"):
    """The classic warn box (S/views.py:48-58) in theme names: a tinted card with a coloured border. `kind`: warning or
    error; each line is (text, "head" | "text" | "dim")."""
    k = "error" if kind in ("err", "error") else "warning"
    with ui.ZStack(height=0):
        ui.Rectangle(name=f"warn_box_{k}")
        with ui.VStack(height=0, spacing=theme.SPACE["s0"]):
            ui.Spacer(height=theme.SPACE["s2"])
            for t, how in lines:
                bang = how == "head" and t.startswith("! ")    # UI pass C (3.1 b): a drawn sign, not a typed "!"
                with ui.HStack(height=0):
                    ui.Spacer(width=theme.SPACE["s3"])
                    if bang:
                        sign(k)
                        ui.Spacer(width=theme.SPACE["s1"])
                    words, style = t[2:] if bang else t, k if how == "head" else ("muted" if how == "dim" else "body")
                    # Bug 86 (fix round 2026-12-26): the box is never narrower than its widest word (a number whole
                    # with its unit) where the page has room for it: a wrapped label asks Kit for no width, so the
                    # panel was drawn narrower than "OpenRobotaxi" or a time stamp at 175-200 % and cut it. At most a
                    # panel's content (fit.CONTENT_PX: a box in the 460 px question window is never wider than its
                    # content) and, round 3 (B86-PAGE), at most the right page as drawn now (fit.page_now_px): the
                    # boxes sit in the page's own scroll frame, which Kit never widens, so a wider box made every row
                    # of the page wider than the panel and cut them at the right; a wider piece breaks as before.
                    side = (theme.SIZE["icon_small"] + theme.SPACE["s1"]) if bang else 0
                    most = max(0.0, min(fit.CONTENT_PX, fit.page_now_px()) - 2 * theme.SPACE["s3"] - side)
                    with ui.ZStack(height=0):
                        ui.Spacer(width=ui.Pixel(min(fit.widest_px(words, wrap_token(style)), most)), height=0)
                        fit.keep_whole(ui.Label(words, name=style, word_wrap=True), words, wrap_token(style))  # 19/20
                    ui.Spacer(width=theme.SPACE["s3"])
            ui.Spacer(height=theme.SPACE["s2"])


# ---- a drawn status sign (UI pass step C, the user's 3.1 b: in place of a typed leading "! "; 3.6: never colour alone)
SIGN_TOP_PX = 3                        # the sign's top below the top of the text's first line (18 px text, 16 px sign)


def sign(kind: str):
    """The warning sign (yellow; kind "warning") or the error sign (red; "error" / "err") at a text's first line: the
    theme icons status_warning / status_error."""
    px = theme.SIZE["icon_small"]
    with ui.VStack(width=px):
        ui.Spacer(height=SIGN_TOP_PX)
        ui.Image(name="icon_status_error" if kind in ("err", "error") else "icon_status_warning", width=px, height=px)
        ui.Spacer()


def signed(text: str, name: str = "warning", always: bool = False):
    """A status line with its drawn sign: the sign of the line's tone (`name`: warning or error), then the text without
    its typed "! ", wrapped. `always`: the sign also for a text without one. Plain text otherwise.
    UI pass step D (3.6: "Warning: yellow sign and normal text colour, no long yellow paragraphs"): a warning line's
    text is in the normal text colour beside its yellow sign; an error line keeps its red text ("red sign and red
    word"). Fix round 2026-12-25: a caller that knows the line's width gives `text` its line breaks first
    (signed_text)."""
    bang = text.startswith("! ")
    if not (bang or always):
        fit.keep_whole(ui.Label(text, name=name, height=0, word_wrap=True), text, wrap_token(name))     # Bugs 19 / 20
        return
    with ui.HStack(height=0):
        rest = ui.Fraction(1)                       # fix round 2026-12-25: the words' width, given explicitly (first)
        sign(name)
        ui.Spacer(width=theme.SPACE["s1"])
        fit.keep_whole(ui.Label(text[2:] if bang else text, name=SIGNED_TEXT.get(name, name), width=rest, height=0, word_wrap=True),
                       text[2:] if bang else text, wrap_token(SIGNED_TEXT.get(name, name)))           # Bugs 19 / 20


def wrap_token(style: str) -> str:
    """The type size a wrapped status label of theme style `style` is drawn in (theme.py: muted and caption are the
    caption size; body, secondary, warning, error and ok the body size), for fit.lines / fit.keep_whole. Bugs 19 / 20
    (fix round 2026-12-26, writer C round 2): signed lines and warning boxes are kept whole on their drawn width (Kit
    breaks a line after a "." too, inside a number; a line broken for the page when it was built is wrapped again by
    Kit where it is drawn narrower)."""
    return "caption" if style in ("muted", "caption") else "body"


def signed_text(text: str, name: str, always: bool, px: Optional[float]) -> str:
    """`text` as signed(text, name, always) draws it in a line `px` wide (a page's width, ui/fit.page_now_px), with
    its line breaks from fit.lines: never inside a number or between a number and its unit (fix round 2026-12-25, the
    user: "keep a number and its unit on the same line"). Called just before signed: ``text = W.signed_text(...)``."""
    bang = text.startswith("! ")
    if not px:
        return text
    signed_ = bang or always
    tok = "caption" if (SIGNED_TEXT.get(name, name) if signed_ else name) in ("muted", "caption") else "body"
    words = fit.lines(text[2:] if bang else text,
                      px - ((theme.SIZE["icon_small"] + theme.SPACE["s1"]) if signed_ else 0), tok)
    return "! " + words if bang else words


SIGNED_TEXT = {"warning": "body"}      # the text's style beside its sign (3.6: the warning's text in the normal colour)


def fact_row(f, label_w: int = fit.FACT_LABEL_PX, avail: float = None, dev: bool = False):
    """One number: label, value (right-aligned, tabular NVIDIASans digits), unit (always), honesty note. The source is
    the tooltip of the whole row. The note is beside the unit when it fits in `avail` (px, ``ui/fit.py``); a longer
    note (e.g. "OR68 vehicle data (sensors.json), not an NVIDIA value") is drawn under the number, wrapped, so the row
    never widens the panel (2026-12-22, step 2: it cut the ultrasonic head page, shots 05 / 12 / 13a).
    UI pass step B3: `avail` is the page width inside the page's right margin (ui/fit.PAGE_PX, 396 px); UI pass step
    D: the page at 1600x900 (ui/fit.PAGE_MIN_PX, 324 px), so the row fits there too (the lead's 1600x900 pictures);
    (Y): `avail` None is the page as the layout draws it, at most that (ui/fit.page_px()).
    UI pass step D (3.8, "Notes are plain small text, not boxes"): the note is plain small text in its tone (the
    chip's text style: 16 px, text.secondary, or the warning colour for NOT CONFIRMED), no longer a chip's box."""
    avail = fit.page_px() if avail is None else avail
    # brand pass part B (S19): the plain source in the normal view, the file and line in Developer mode (`dev`)
    src = f.tip_source(dev) if hasattr(f, "tip_source") else f.source
    tip = f"Source: {src}" + (f"\n{f.note}" if f.note else "")
    kind = ("not_confirmed" if "NOT CONFIRMED" in f.note else "info") if f.note else ""
    under = None
    with ui.HStack(height=theme.SIZE["icon"] + 2, spacing=theme.SPACE["s2"], tooltip=tip):
        ui.Label(f.label, name="label", width=label_w, tooltip=tip)
        ui.Label(f.text, name="value" if f.known else "warning", width=fit.FACT_VALUE_PX, tooltip=tip)
        ui.Label(f.unit, name="unit", width=fit.FACT_UNIT_PX, tooltip=tip)
        if f.note:
            if fit.note_beside(f.note, avail, label_w):
                ui.Label(f.note, name=f"chip_{kind}", width=0, tooltip=tip)
            else:
                under = f.note
        ui.Spacer()
    if under:
        with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
            ui.Spacer(width=label_w)
            ui.Label(under, name=f"chip_{kind}", word_wrap=True, tooltip=tip)


def track(field, key: str):
    """Tell the shortcut router while this text field is being edited (core/shortcuts.EditFocus)."""
    return track_field(field, key)


def search_field(key: str, value: str, placeholder: str, on_change: Callable[[str], None],
                 on_end: Optional[Callable[[str], None]] = None, width=None):
    """A search field that filters as you type (value changed), with a placeholder drawn under it while empty."""
    kw = {} if width is None else dict(width=width)
    with ui.ZStack(height=theme.SIZE["control"], **kw):
        f = ui.StringField(name="search")
        hint = ui.Label(f"  {placeholder}", name="muted")
        hint.visible = not value
    f.model.set_value(value)

    def changed(m):
        v = m.get_value_as_string()
        hint.visible = not v
        on_change(v)
    f.model.add_value_changed_fn(changed)
    if on_end is not None:
        f.model.add_end_edit_fn(lambda m: on_end(m.get_value_as_string()))
    track(f, key)
    return f


@contextlib.contextmanager
def page_right_margin():
    """The right margin of a page in the right panel (UI pass step B, 3.7: the text ends 16 px from the panel's edge,
    a shown scroll bar sits in that margin): ``with ui.ScrollingFrame(...), W.page_right_margin():`` and then the page's
    VStack. The margin (fit.PAGE_RIGHT_PX) follows the page also when its builder returns early."""
    with ui.HStack(height=0):
        try:
            yield
        finally:
            ui.Spacer(width=fit.PAGE_RIGHT_PX)


def click_row(height: int, selected: bool, on_click: Callable[[], None], tooltip: str = "",
              hover_name: str = "row_hover", build: Optional[Callable[[], None]] = None,
              tooltip_beside_px: Optional[float] = None):
    """A row with hover, pressed and selected states: a Rectangle (theme "row", ``selected`` flag), a 2 px selection
    bar, the content, and an InvisibleButton on top. The button takes the mouse, so its hover callback swaps the
    rectangle's name to `hover_name` (whether Rectangle::row:hovered fires under the button is UNKNOWN, design doc
    section 14, stage 2). Returns the button (UI tests click it).

    `tooltip_beside_px`: the tooltip's top-left corner is pinned that many px right of the row's top-left corner
    (omni.ui Widget.tooltip_offset_x / _y, omni.ui-3.3.1 _ui.pyi:11504-11523, doc :856-860: "the top left corner of the tooltip is linked to the top
    left corner of the widget"), so it opens beside the list instead of under the pointer over the next rows (second
    fix round 2026-12-19, item 3: out_2026-12-19/ui_compare/after/01_overview.png, the rsd455 warning over rows 1-2)."""
    with ui.ZStack(height=height):
        bg = ui.Rectangle(name="row")
        bg.selected = bool(selected)
        with ui.HStack():
            bar = ui.Rectangle(name="selection_bar", width=theme.BORDER["selection_bar"])
            bar.visible = bool(selected)
            if build is not None:
                build()
        btn = ui.InvisibleButton(tooltip=tooltip)
        if tooltip and tooltip_beside_px:
            btn.tooltip_offset_x = float(tooltip_beside_px)
            btn.tooltip_offset_y = 0.5                      # non-zero: pins the tooltip to the row (row top + 0.5 px)
        btn.set_clicked_fn(on_click)
        btn.set_mouse_hovered_fn(lambda h, _bg=bg, _s=bool(selected): setattr(_bg, "name", hover_name if h and not _s else "row"))
    return btn


def icon(name: str, px: int = None):
    px = px or theme.SIZE["icon_small"]
    with ui.VStack(width=px):
        ui.Spacer()
        img = ui.Image(name=f"icon_{name}", width=px, height=px)
        ui.Spacer()
    return img


def section(title: str):
    with ui.HStack(height=theme.SIZE["icon"]):
        ui.Label(title, name="label", elided_text=True, tooltip=title)


# ---- a drawn arrow over a button (UI pass step C7, 3.1 b: the player's step buttons, in place of a typed "<" / ">"):
# the button (style name theme.face(kind): its own text transparent) is built first inside a ui.ZStack, the arrow after
# it; these widgets have no mouse callbacks, so the button keeps its hover and click.
ARROW_PX = (6, 10)


def arrow_face(kind: str, direction: str = "right"):
    """The drawn arrow, centred."""
    w, h = ARROW_PX
    with ui.HStack(spacing=theme.SPACE["s2"]):
        ui.Spacer()
        with ui.VStack(width=w):
            ui.Spacer()
            ui.Triangle(name=f"{theme.face(kind)}_arrow", width=w, height=h,
                        alignment=ui.Alignment.RIGHT_CENTER if direction == "right" else ui.Alignment.LEFT_CENTER)
            ui.Spacer()
        ui.Spacer()


# ---- a pick-one choice (UI pass step C, the user's 3.6: Time, Rate, Car at, Scope, Sensor, Driver, the log level): its
# options in one joined row inside one outline; the chosen one filled (Button::choice:selected / :checked), with the
# orange line below it. The buttons, their clicks and their chosen flags are the screen's own, as before; only the
# drawing around them is new, built once with the page (no redraw of its own).
CHOICE_LINE_PX = 2


@contextlib.contextmanager
def choice_row(height=None, gap=None):
    """The joined row: build each option inside as ``with ui.VStack(width=0):`` the button (name="choice"), its chosen
    flag, then choice_line(button). `height`: the row's height when it is not its parent's. `gap`: the space between
    two options, fit.CHOICE_GAP_PX (section 3, the user 2026-12-25: more space between the words; was 0), or a smaller
    one from fit.choice_gap for a row that would not fit with it."""
    with ui.ZStack(width=0, **({} if height is None else dict(height=height))):
        ui.Rectangle(name="choice_row")
        with ui.HStack(width=0, spacing=fit.CHOICE_GAP_PX if gap is None else gap):
            yield


def choice_line(button):
    """Under an option of a choice_row: the orange line when the option is the chosen one (the button's selected or
    checked flag, set by the screen just before). Returns the line."""
    line = ui.Rectangle(name="choice_line", height=CHOICE_LINE_PX)
    line.selected = bool(getattr(button, "selected", False) is True or getattr(button, "checked", False) is True)
    return line


# ---- a drawn round radio button (UI pass step C, 3.1 b: in place of the typed "(o)" / "( )"). Drawing only: the click
# stays the card's or row's own (drive_screen._mode_card's InvisibleButton over the card's header).
RADIO_PX = 16


def radio(chosen: bool):
    """An outline circle; chosen: the orange outline with an orange dot inside (orange: what is chosen)."""
    with ui.VStack(width=RADIO_PX):
        ui.Spacer()
        with ui.ZStack(width=RADIO_PX, height=RADIO_PX):
            ui.Circle(name="radio_on" if chosen else "radio")
            if chosen:                                       # the dot: half the circle's size, in its middle
                with ui.VStack():
                    ui.Spacer()
                    with ui.HStack(height=RADIO_PX // 2):
                        ui.Spacer()
                        ui.Circle(name="radio_dot", width=RADIO_PX // 2, height=RADIO_PX // 2)
                        ui.Spacer()
                    ui.Spacer()
        ui.Spacer()


def group_gap():
    """Before a group's heading in a page (UI pass step B, 3.7: 16 to 24 px between groups, 8 px between related rows):
    with the page VStack's 8 px spacing on both sides, 24 px above the heading."""
    ui.Spacer(height=theme.SPACE["s2"])


def lines(items: List[Tuple[str, str]]):
    for t, kind in items:
        ui.Label(t, name=kind, word_wrap=True, height=0)


def frame_header(warning: bool = False):
    """A CollapsableFrame header (``build_header_fn``) whose title is elided, with the full title as its tooltip.
    The default header's title never shortens: a long one ("Examples  (NVIDIA test configurations, not products)
    -   3 models / 6") made the picker, and with it the whole settings page, wider than the panel (2026-12-22 shots
    08, 09a, 09b; step 2). The frame keeps its own title, name and click; only the header's drawing is ours: the
    disclosure triangle (right = collapsed, down = open) and the title in the frame's tone (`warning`: the Examples
    group, as ``CollapsableFrame::warning``). How it looks is NOT CONFIRMED until a Kit run."""
    def build(collapsed: bool, title: str):
        # screen fix 7 (2026-12-25): the title wraps at word ends (it was elided mid-word, "Examples (NVIDIA test
        # configur...products)"); a wrapped Label never widens the page. The row keeps its height for one line.
        with ui.HStack(height=0, spacing=theme.SPACE["s2"]):
            ui.Spacer(width=0, height=theme.SIZE["row"] - 4)
            ui.Spacer(width=theme.SPACE["s2"])
            with ui.VStack(width=FRAME_TRIANGLE_PX):
                ui.Spacer()
                ui.Triangle(name="frame_header", width=FRAME_TRIANGLE_PX, height=FRAME_TRIANGLE_PX,
                            alignment=ui.Alignment.RIGHT_CENTER if collapsed else ui.Alignment.CENTER_BOTTOM)
                ui.Spacer()
            ui.Label(title, name="frame_title_warning" if warning else "frame_title", word_wrap=True, tooltip=title)
            ui.Spacer(width=theme.SPACE["s1"])
    return build


FRAME_TRIANGLE_PX = 8


CHECK_PX = 18


def checkbox(**kw):
    """A checkbox of CHECK_PX x CHECK_PX, centred in its row (C5, user 2026-12-23: in a taller row the box stretched and
    its tick was drawn beside it). Returns the ui.CheckBox."""
    with ui.VStack(width=CHECK_PX):
        ui.Spacer()
        cb = ui.CheckBox(width=CHECK_PX, height=CHECK_PX, **kw)
        ui.Spacer()
    return cb

