"""Text widths and the right panel's width, for layouts that must not be wider than the panel (user request
2026-12-22, step 2: "check every right-panel screen at 1920x1080 ... Long text must wrap, or be shortened with the
full text on hover. UI only").

Pure Python (no omni import), so the offline tests use the same numbers as the builders.

Why it is needed: in omni.ui a Label that neither wraps (``word_wrap``) nor elides (``elided_text``), a Button, a
CollapsableFrame's default header and every fixed width ask their parent for at least their own width. Inside the
panel's ScrollingFrame (no horizontal scroll bar) that widens the whole page past the panel, and everything at the
right edge is cut: the 2026-12-22 shots 05, 08, 09a/b, 12, 13a/b and 20 (ui-proof/out_2026-12-22_review,
out_2026-12-22_final_c). A builder that has to choose between "beside" and "under" (a chip next to a number, chips
in a row, segment buttons in a row) asks :func:`fits` / :func:`pack_rows` here.

Widths of text: the advance widths of the NVIDIASans fonts the theme uses (``theme.FONTS``; Kit's
``/opt/IsaacSim/kit/resources/fonts``), per character in 1/1000 em, read with Pillow ``ImageFont.getlength`` at
1000 px (tests/unit/test_ui_panel_width.py re-reads them from the font files when they are on disk). Kit draws a
font_size of N with glyphs about 0.80 of the em width Pillow gives for N px; measured on the 2026-12-22 shots, ink
width / advance width: Rg / Md 0.766 to 0.805 (caption, body, label text), Bd 0.801 to 0.832 (title, heading).
``KIT_SCALE`` is a little above the largest ratio of each weight, so an estimate is never smaller than what Kit
draws (tests/unit/test_ui_panel_width.py checks it against the measured lines), and at most about 10 % larger.

The panel at 1920x1080: the right panel is 440 px (the prefs of the shot runs, ``ui_state`` default fraction of the
viewport), its content frame 428 px (``layout.StudioLayout._side``: 8 px left, 4 px right), the vertical scroll bar
12 px (measured: picker rows end at x=1892 + 8 px margin, frame end x=1912). A width that has to fit is checked
with the scroll bar shown. A panel the user drags narrower (down to 240 px, ``ui_state.PANEL_LIMITS``) is not
covered by these numbers: wrapped and elided text still fits there, fixed widths may not (reported, not fixed).
"""
from __future__ import annotations

import re
from typing import List, Optional, Sequence

from ..core import ui_shell as _shell
from . import theme

# ------------------------------------------------------------------------------------------------ the panel
PANEL_PX = 440                                       # the right panel at 1920x1080 (prefs of the 2026-12-22 shots)
# UI pass step B (3.7, "16 px side margin in panels"): layout.StudioLayout._side is Spacer 16 | frame | Spacer 4 on the
# right panel (was 8 | frame | 4); every right page keeps PAGE_RIGHT_PX inside its scroll, so the text ends 16 px from
# the panel's edge and a shown scroll bar sits in that margin (12 px from the text, 4 px from the edge)
PANEL_MARGIN_PX = theme.SPACE["s4"]
HOST_RIGHT_PX = theme.SPACE["s1"]
PAGE_RIGHT_PX = theme.SPACE["s3"]
HOST_PAD_PX = PANEL_MARGIN_PX + HOST_RIGHT_PX         # 20 (was 12, s2 + s1)
FRAME_PX = PANEL_PX - HOST_PAD_PX                    # 420: the content frame (428 in results.json verified.picker)
SCROLLBAR_PX = 12                                    # the vertical scroll bar inside the frame (measured)
CONTENT_PX = FRAME_PX - SCROLLBAR_PX                 # 408: what a scrolling page has, scroll bar shown
# Round 3 (B60-SIDEWAYS): since Bug 60 each side panel's content sits in the panel's own scroll frame (ui/layout.py),
# and Kit lays a scroll frame's content out at its width less the vertical bar (omni.ui 3.3.1,
# ScrollingFrame::setComputedContentWidth: 12 pt for a bar shown as needed), taken as kept also while nothing scrolls
# (the case that cuts more; NOT CONFIRMED until the lead's Kit pictures). A right page so has the panel less
# HOST_PAD_PX, this bar, its own scroll bar and its right margin; the layout draws a right panel wide enough for the
# page its choices are made for (right_least_px).
PANEL_VBAR_PX = SCROLLBAR_PX
# the pages' right margin inside the scroll: rig_screen.panel, drive_screen.panel, calibration_screen.panel (Spacer s3),
# recordings_screen.details, sensor_settings.build, coverage_screen.panel, views.Inspector (vehicle facts, placeholder)
PAGE_PX = {k: CONTENT_PX - PAGE_RIGHT_PX              # UI pass step B: one right margin on every page (396 px)
           for k in ("sensors", "coverage", "vehicle", "rig", "drive", "calibration", "recordings")}
CARD_INSET_PX = 2 * theme.SPACE["s3"]                # a card (sensor_settings._specs, calibration_screen._card)
# UI pass step D (the lead's 1600x900 pictures; 3.7: no text cut or touching an edge): the page at 1600x900, the right
# panel's first-start width there (core/ui_shell.default_sizes: 368 px) less the host padding, the scroll bar and the
# page's right margin. The pages are built without knowing their panel's width (a drag or a window resize never
# rebuilds them), so the choices made when a page is built (a note beside or under its number, the Sensor picker
# beside or under its label and its text size, how many choices go in one joined row) are made for this width: a page
# that fits here fits at 1920x1080 too.
PAGE_MIN_PX = int(_shell.default_sizes(1600, 900)["right"]) - HOST_PAD_PX - SCROLLBAR_PX - PAGE_RIGHT_PX     # 324
# UI pass step D (Y), the lead's decision for the user's 1420x686 window: the choices are made for the page as the
# layout draws it (ui/layout.StudioLayout.apply hands the right panel's drawn width over), at most PAGE_MIN_PX. A page
# is not rebuilt when its panel's width changes later, so it is never chosen wider than with PAGE_MIN_PX alone:
# 1920x1080 and 1600x900 are unchanged; a smaller window gets a narrower page (283 px at 1420x686). PAGE_MIN_PX while
# the layout has not said it; while the right panel is collapsed, its last drawn width stays.
_drawn_page: Optional[float] = None
PAGE_PAD_PX = HOST_PAD_PX + SCROLLBAR_PX + PAGE_RIGHT_PX     # 44: a right panel's width less its page (before Bug 60)


def set_drawn_right(right_px) -> None:
    """The right panel's drawn width in px, from the layout (ui/layout.StudioLayout.apply); 0 / None: not known."""
    global _drawn_page
    _drawn_page = float(right_px) - HOST_PAD_PX - SCROLLBAR_PX - PAGE_RIGHT_PX if right_px else None


def right_least_px(right_px: float) -> float:
    """Round 3 (B60-SIDEWAYS): the least width the layout draws a right panel of `right_px` at (ui/layout.
    StudioLayout._draw): its page as the build-time choices take it (page_px: at most PAGE_MIN_PX), the panel's
    paddings and its scroll frame's bar (PANEL_VBAR_PX). So a page up to PAGE_MIN_PX keeps the width it had before
    Bug 60's scroll frame (c52a01d) and the bar is drawn beside it: no build-time choice and no text break there
    changes (the owner's message 14 point 1); a wider page gives the bar's room from its own and stays at least
    PAGE_MIN_PX, so no build-time choice changes there either."""
    return min(float(right_px), PAGE_MIN_PX + PAGE_PAD_PX) + PANEL_VBAR_PX


def page_px() -> float:
    """The page width the right panel's build-time choices are made for: the drawn page, at most PAGE_MIN_PX."""
    return PAGE_MIN_PX if _drawn_page is None else min(PAGE_MIN_PX, _drawn_page)


def page_now_px() -> float:
    """The right panel's page as the layout draws it now, not capped (fix round 2026-12-25: the width a page's text is
    broken for, see `lines`); PAGE_MIN_PX (the page at 1600x900) while the layout has not said it. Round 3
    (B60-SIDEWAYS): the page of the panel as the layout draws it (at least right_least_px) less its scroll frame's bar:
    the build-time page (page_px) up to PAGE_MIN_PX, else 12 px less than before (1920x1080: 386 px, taken as 398)."""
    if _drawn_page is None:
        return float(PAGE_MIN_PX)
    return max(min(float(PAGE_MIN_PX), _drawn_page), _drawn_page - PANEL_VBAR_PX)

# ------------------------------------------------------------------------------------------------ text widths
KIT_SCALE = {"Rg": 0.82, "Md": 0.82, "Bd": 0.84}
CHIP_PAD_PX = 2 * (theme.SPACE["s1"] + 2)            # widgets.chip: Spacer s1 + 2 on both sides of the text
BUTTON_PAD_PX = 2 * theme.SPACE["s1"] + 2            # theme Button padding s1 on both sides + the 1 px border
CHOICE_PAD_PX = 2 * theme.SPACE["s0"] + 2            # a joined row's segment (Button::choice): s0 + the 1 px border
_CHARS = (" !\"#$%&'()*+,-./0123456789:;<=>?@ABCDEFGHIJKLMNOPQRSTUVWXYZ[\\]^_`abcdefghijklmnopqrstuvwxyz{|}~"
          "·°…—–µ×")
_ADV = {
    "Rg": (258, 273, 376, 600, 600, 817, 694, 229, 303, 303, 372, 600, 226, 359, 226, 346, 600, 600, 600, 600, 600,
           600, 600, 600, 600, 600, 226, 226, 600, 600, 600, 479, 984, 665, 663, 676, 730, 592, 579, 712, 741, 273,
           559, 652, 551, 915, 736, 749, 646, 749, 638, 622, 581, 693, 640, 993, 659, 606, 595, 374, 346, 374, 600,
           500, 600, 543, 603, 529, 603, 552, 421, 603, 598, 240, 240, 548, 240, 907, 598, 578, 603, 603, 397, 509,
           425, 586, 506, 778, 520, 511, 464, 400, 268, 400, 600, 226, 324, 678, 900, 450, 500, 600),
    "Md": (254, 278, 409, 600, 600, 837, 705, 232, 325, 325, 385, 600, 240, 400, 240, 377, 600, 600, 600, 600, 600,
           600, 600, 600, 600, 600, 240, 240, 600, 600, 600, 488, 1001, 681, 670, 682, 735, 598, 584, 718, 749, 293,
           576, 669, 556, 920, 744, 756, 651, 756, 646, 622, 589, 701, 658, 993, 670, 625, 604, 388, 377, 388, 600,
           500, 600, 553, 606, 529, 606, 557, 423, 606, 601, 255, 255, 566, 255, 909, 601, 583, 606, 606, 403, 514,
           436, 589, 520, 805, 531, 526, 475, 420, 282, 420, 600, 240, 344, 722, 900, 450, 500, 600),
    "Bd": (250, 282, 442, 600, 600, 858, 716, 236, 347, 347, 398, 600, 255, 440, 255, 407, 600, 600, 600, 600, 600,
           600, 600, 600, 600, 600, 255, 255, 600, 600, 600, 498, 1017, 696, 677, 689, 740, 604, 589, 724, 756, 312,
           594, 685, 560, 925, 752, 762, 655, 762, 653, 622, 596, 710, 676, 994, 682, 643, 613, 402, 407, 402, 600,
           500, 600, 563, 610, 530, 610, 561, 426, 610, 604, 270, 270, 585, 270, 912, 604, 587, 610, 610, 410, 519,
           448, 592, 534, 833, 543, 541, 485, 441, 296, 441, 600, 255, 364, 767, 900, 450, 500, 600),
}
ADVANCE = {w: dict(zip(_CHARS, adv)) for w, adv in _ADV.items()}
WIDEST = {w: max(adv) for w, adv in _ADV.items()}    # a character not in the table counts as the widest one


def font_px(text: str, px: float, weight: str) -> float:
    """Upper estimate of the drawn width of one line of `text` at font_size `px` in NVIDIASans `weight` (Rg/Md/Bd)."""
    adv = ADVANCE[weight]
    return sum(adv.get(c, WIDEST[weight]) for c in str(text)) * float(px) / 1000.0 * KIT_SCALE[weight]


def text_px(text: str, token: str = "body") -> float:
    """Upper estimate of the drawn width of one line of `text` in the theme's type token (``theme.TYPE``)."""
    px, weight = theme.TYPE[token]
    return font_px(text, px, weight)


def chip_px(text: str) -> float:
    """A chip (widgets.chip): caption text plus its padding."""
    return text_px(text, "caption") + CHIP_PAD_PX


def choice_px(text: str, token: str = "label") -> float:
    """The width of one segment of a joined pick-one row (widgets.choice_row; theme Button::choice)."""
    return text_px(text, token) + CHOICE_PAD_PX


# section 3 (the user, 2026-12-25: "More space between the words in button groups (Garage bay / Route start /
# Calibration turntable, the rate buttons, All / Errors / Warnings). Everything must still fit at 1600 and 1440"):
# the gap between two options of a joined row (widgets.choice_row); was 0 (6 px between two words, now 14)
CHOICE_GAP_PX = theme.SPACE["s2"]


def choice_row_px(texts, gap: Optional[float] = None) -> float:
    """A joined pick-one row of these options: their segments and the gaps between them (`gap`: CHOICE_GAP_PX)."""
    texts = list(texts)
    gap = CHOICE_GAP_PX if gap is None else gap
    return sum(choice_px(t) for t in texts) + gap * max(0, len(texts) - 1)


def choice_gap(texts, avail: float) -> float:
    """The gap of a joined row of these options in `avail` px: CHOICE_GAP_PX when the row fits with it, else s1 when it
    fits with that, else 0 (the row as before the gap)."""
    texts = list(texts)
    for gap in (CHOICE_GAP_PX, theme.SPACE["s1"]):
        if fits(choice_row_px(texts, gap), avail):
            return gap
    return 0


def button_px(text: str, token: str = "label") -> float:
    """A Button whose width is its text (width=0): the theme's Button.Label font and padding."""
    return text_px(text, token) + BUTTON_PAD_PX


# core/ui_state estimates the mount table's text with BODY_CHAR_PX, measured on the former 14 px body text (fix round
# 2026-12-19); the UI scales those widths to the theme's body text (UI pass step B, 3.5)
CORE_BODY_PX = 14


def from_core_px(px: float) -> int:
    """A width core/ui_state estimated for the former 14 px body text, at the theme's body text size (rounded up)."""
    return int(-(-float(px) * theme.TYPE["body"][0] // CORE_BODY_PX))


def picker_px(text: str, px: float) -> float:
    """The sensor picker button (ui/sensor_settings._picker_button) at font_size `px`: its Medium text, the chevron
    icon and the spacing before it, the padding and the border."""
    return font_px(text, px, "Md") + theme.SIZE["icon_small"] + theme.SPACE["s1"] + BUTTON_PAD_PX


def shorten_middle(text: str, avail: float, px: float) -> str:
    """The sensor picker's text at font_size `px`, with characters taken out of its middle and three dots in their
    place, so that the button fits in `avail` px; the text itself when it fits. UI pass step D (3.7: "Long names
    shortened in the middle, full name in the tooltip"): the longest SICK names at the small size are wider than the
    page at 1600x900 (PAGE_MIN_PX). The dots are three ASCII ".", as Kit's own elided text ("Reals...D455"): Kit's
    font has no glyph for the one-character ellipsis U+2026 and drew "?" (the lead's picture 39 of 8ef496e). The
    width estimate is that of the shown text, dots included."""
    if fits(picker_px(text, px), avail):
        return text
    for keep in range(len(text) - 1, 1, -1):
        head = (keep + 1) // 2
        shown = text[:head] + "..." + text[len(text) - (keep - head):]
        if fits(picker_px(shown, px), avail):
            return shown
    return "..."


def shorten_text(text: str, avail: float, token: str = "body") -> str:
    """`text` in the type token, shortened in the middle with three ASCII dots (as shorten_middle) to fit `avail` px;
    the text itself when it fits; "" when not even two of its characters and the dots fit."""
    if fits(text_px(text, token), avail):
        return text
    for keep in range(len(text) - 1, 1, -1):
        head = (keep + 1) // 2
        shown = text[:head] + "..." + text[len(text) - (keep - head):]
        if fits(text_px(shown, token), avail):
            return shown
    return ""


def fits(width: float, avail: float) -> bool:
    return float(width) <= float(avail)


def pack_rows(widths: Sequence[float], avail: float, spacing: float, max_per_row: int = 0) -> List[List[int]]:
    """Indices of `widths` in rows, in order: a row takes the next item while the row (items plus `spacing` between
    them) stays within `avail` and has fewer than `max_per_row` items (0: no limit). An item wider than `avail` gets
    a row of its own (the caller draws it so that it wraps)."""
    rows: List[List[int]] = []
    cur: List[int] = []
    used = 0.0
    for i, w in enumerate(widths):
        need = w if not cur else used + spacing + w
        if cur and (need > avail or (max_per_row and len(cur) >= max_per_row)):
            rows.append(cur)
            cur, used = [], 0.0
            need = w
        cur.append(i)
        used = need
    if cur:
        rows.append(cur)
    return rows


# ------------------------------------------------------------------------------------------------ fact rows
# UI pass step B (3.5, 18 px text): the label column holds "Emitters per pattern" (144 px), the value column "UNKNOWN"
# in the warning text (78 px); were 118 / 64 px for the 14 / 15 px text
FACT_LABEL_PX = 148                                  # widgets.fact_row: label, value, unit, [note chip], Spacer;
FACT_VALUE_PX = 57                                   # spacing s2 between every two of them. UI pass step D (the
# user's 1420x686 window, the lead's (Z)): the value column 57 px (was 80), so a fact row (148 + 57 + 28 px and its
# gaps, 257 px) fits a card at 1420x686 (283 - 24 px); the widest value of every offered profile, "108000", needs
# about 53 px (fit estimate). Not 56: the fixed rate's value label is 56 px and a test finds it by that width.
FACT_UNIT_PX = 28


def note_beside(note: str, avail: float, label_px: float = FACT_LABEL_PX) -> bool:
    """A fact row's note chip fits beside the number (else it is drawn under it, wrapped)."""
    return fits(label_px + FACT_VALUE_PX + FACT_UNIT_PX + chip_px(note) + 4 * theme.SPACE["s2"], avail)


# ------------------------------------------------------------------------------------------------ the player's tiles
# Display fix B.b (2026-12-25, user-approved; shots ui-proof/out_2026-12-25_rigtests drive_a / drive_b
# *_recordings_scrub50.png): with 5 streams (Rig A) or a 1920x1200 camera (Rig B) the picture row asked for more than
# the free middle: each tile's heading was one unwrapped line, so the row pushed the right "Recording" panel off screen
# and cut the lidar tile's heading. Now each tile is an equal share of the free width (ui.Fraction(1) in
# recordings_screen.image_row and the classic twin), its heading wraps, and the picture keeps its aspect inside it.
PLAYER_TILE_GAP = theme.SPACE["s2"]                  # recordings_screen.image_row: HStack spacing
LIDAR_PICTURE = (400, 300)                           # recordings_screen.image_row: lidar_topdown(size=(400, 300))
CAMERA_THUMB = (640, 360)                            # recordings_screen.image_row: im.thumbnail((640, 360))


def camera_picture(width: int, height: int):
    """The size of the camera picture the player shows: the recorded frame shrunk into CAMERA_THUMB, aspect kept
    (PIL Image.thumbnail)."""
    s = min(1.0, CAMERA_THUMB[0] / float(width), CAMERA_THUMB[1] / float(height))
    return max(1, round(width * s)), max(1, round(height * s))


def center_px(viewport_w: float, viewport_h: float, sizes=None, collapsed=None) -> float:
    """The free middle of the Studio layout (ui/layout.StudioLayout: left panel, splitter, middle, splitter, right
    panel) at a viewport size, with the first-start panel sizes (core/ui_shell.default_sizes) unless `sizes` is given."""
    from ..core import ui_shell as SH
    sizes = dict(sizes or SH.default_sizes(viewport_w, viewport_h))
    collapsed = dict(collapsed or {k: False for k in sizes})
    drawn = SH.fit(sizes, collapsed, viewport_w, viewport_h)
    return float(viewport_w) - drawn["left"] - drawn["right"] - 2 * SH.SPLITTER_PX


def player_tiles(avail_px: float, pictures, max_h: float = None, gap: float = PLAYER_TILE_GAP):
    """omni.ui's split of the picture row in numbers: n tiles of ui.Fraction(1) with nothing in them that asks for a
    width get (avail - gap * (n - 1)) / n each; a picture (w, h) is fitted into its tile with its aspect kept
    (IWP_PRESERVE_ASPECT_FIT), also into `max_h` when given. -> [dict(tile=w, picture=(w, h))]. Sum of the tiles plus
    the gaps == avail_px: the row never needs more than the middle has."""
    n = len(pictures)
    if not n:
        return []
    tile = max(0.0, (float(avail_px) - gap * (n - 1)) / n)
    out = []
    for w, h in pictures:
        s = tile / float(w)
        if max_h:
            s = min(s, float(max_h) / float(h))
        out.append(dict(tile=tile, picture=(w * s, h * s)))
    return out


def widest_px(text: str, token: str = "body") -> float:
    """The widest piece of `text` that `lines` never breaks (a word, or a number glued to its unit), by the estimates:
    a wrapped label narrower than this gets that piece split by Kit. Q19 (fix round 2026-12-26, writer C round 2)."""
    return max((text_px(p, token) for p in lines(str(text), 1.0, token).split("\n")), default=0.0)


def wrapped_lines(text: str, width: float, token: str = "body") -> List[str]:
    """`text` broken at spaces into lines of at most `width` px (text_px); a single word wider than `width` gets its own
    line (the caller then knows the tile is too narrow for that word)."""
    lines: List[str] = []
    cur = ""
    for word in str(text).split():
        cand = word if not cur else cur + " " + word
        if cur and text_px(cand, token) > width:
            lines.append(cur)
            cur = word
        else:
            cur = cand
    if cur:
        lines.append(cur)
    return lines


# ------------------------------------------------------------------------------------------------ the header
# UI pass step D (the lead's 1440x776 pictures of 1d7dce3; 3.7: "No text cut"): the header (ui/top_bar) as built at
# 1920 and 1600 needs HEADER_PX. Measured on the lead's 1600x900 picture of 07b8b51 (s1600_2_sensors.png: rig
# "proof_rig", saved, "No problems", the Sensors dot, "Display light OFF"): the brand 0-207, the screens 224-824, the
# rig status 856-1071, the tools 1094-1579, the right margin 20 px and a free gap of 6 px before the tools. At 1440 the
# tools ended at x 1430 and the Developer mode box was cut (154 px short); in Developer mode at 1920 Kit docks the
# header into the narrowed Viewport node (1292 px, the lead's B2_sensors_developer_on.png of 1d7dce3). Other texts
# (the rig name, UNSAVED, the problem counts, the display-light words) change HEADER_PX by their estimated difference.
HEADER_PX = 1594
HEADER_REF = dict(name="proof_rig", saved=True, problems=(("No problems", "none"),), light="Display light OFF", dot=True)
# the gaps as built (the row's 8 px spacing included): brand to the first screen, between two screens, the screens to
# the rig status, the rig status to the tools, the right margin; inside the tools: their spacing and the two gaps
# (after redo, before the Developer mode box)
HEADER_GAPS = dict(left=16, step=8, rig=32, tools=16, right=20, tool_space=4, tool_sep=8)
# the least gaps, drawn (the lead's f2d67b7 pictures at 1440: every gap moved the parts by exactly its pixels): the
# logo to "1" 11 px; between two screens' texts 14 px (4 + each button's 4 px padding and 1 px border on both sides),
# more than the 10 px inside "1  Vehicle", so that a number stays with its own name; "Calibration" to "Rig" 14 px;
# "No problems" to the undo icon 8 px; the tool buttons touch (each 32 px button has its own margin around its icon);
# redo to the keyboard icon 14 px, the layout icon to the Developer mode box 8 px; the box keeps its 4 px before its
# words (top_bar._tools). Only gaps (Spacers and spacing): Kit ignored a local padding_width style on the screens in
# those pictures (the active screen's box 93 px wide at 1600 and at 1440), the header 20 px too wide at 1440
HEADER_MIN = dict(left=4, step=4, rig=8, tools=0, right=16, tool_space=0, tool_sep=2)
HEADER_RIGHT_LAST = 8                                # the right margin when 16 px does not fit (listed)
NAME_MIN_PX = 36                                     # D30 (changes visible text: needs the user's OK; was 40): the rig
#                                                      name has this room at least, else it is not shown (tooltip stays)
# UI pass D28a (the lead: hiding a shown word is a text change, its own commit): False, nothing is hidden: the rig name
# is shortened in the middle down to "..." alone, and a header that is still too wide is cut at the right, as before.
# D28b (changes visible text: needs the user's OK) sets it True: the hiding of D26 / D27 (NAME_MIN_PX, the last resort).
HEADER_HIDE = True                                   # D28b (changes visible text: needs the user's OK)
HEADER_STEP_PX = 4                                   # a narrower header is planned in 4 px steps (fewer rebuilds)
# Bug 24 (fix round 2026-12-26): was 640, so a Developer mode header under 640 points (Kit's narrowed Viewport node at
# 1440 x 776 from 150 %, about 450 to 620 points) counted as not known and was built in full, cut at the right. A test
# stub gives 1.0; every drawn header is far wider than this.
HEADER_KNOWN_PX = 200                                # a narrower "viewport" is not a drawn one (a test stub): not known
# D9 (owner, message 1) and Q5 (owner, message 3), Bug 24 of the fix round 2026-12-26: when the gaps and the rig name are
# not enough, in this order, each with its full text in a tooltip: the display-light words (the symbol stays), the words
# "Developer mode" (the box stays), the screens' names (number and symbol stay), and last the word OpenRobotaxi next to
# the logo (the logo stays). "saved" / UNSAVED and the problem counts are always shown (D9; before: B fix 4 / D27 hid
# them last). The widths: the screens as measured on the lead's 1600x900 picture (224-824 less their six 8 px gaps,
# the Sensors dot's room included); a removed text of the measured header counts KIT_REAL of its estimate (fit
# estimates are upper bounds, so the room it frees is never over-counted).
HEADER_SCREENS_PX = 552
DEVELOPER_WORDS = "Developer mode"
BRAND_NO_NAME_PX = 2 * theme.BRAND_TILE_X + theme.BRAND_TILE[1.0][1]   # 56: the tile (40 points) and 8 on each side
# 1A (owner, message 14; fix round 2026-12-26, writer C round 2): two more steps after D9 / Q5, only where the bar still
# does not fit, in this order: (1) the problem counts as symbol and number (count_words False): the button keeps its
# colours and its click (the Problems tab), its text is the number, the status sign of its kind left of it (theme
# icons status_error / status_warning: two different shapes, not only two colours), the full words ("1 error") in its
# tooltip; (2) UNSAVED as a short mark in the same yellow box (unsaved_word False): the app's unsaved symbol (theme icon
# status_unsaved) in place of the word, "Unsaved changes" in its tooltip. Numbers are never shortened; "No problems" is
# not a count and stays. Both widths are estimates like the texts they replace (header_need counts the counts and
# UNSAVED by their estimates), so the plan stays an upper bound.
COUNT_SIGN_PX = theme.SIZE["icon_small"] + theme.SPACE["s1"]   # a count's sign and the gap to its number (20 points)
UNSAVED_MARK_PX = theme.SIZE["icon_small"] + CHIP_PAD_PX        # the box with the mark (28 points; UNSAVED: 73)
UNSAVED_MARK_TIP = "Unsaved changes (Save on the Rig screen)"
# "Nothing changes at sizes where everything fits today" is about the bar as Kit draws it: with every D9 / Q5 step taken
# the drawn header was 18.8 to 24.3 points narrower than the plan's need (an upper bound) in all 12 states the lead
# measured (ui-proof/out_2026-12-26_tbplan/c_tip_1bc8349_problems, 175 and 200 %: "2 warnings" saved, "1 error, 2
# warnings" saved and UNSAVED, 1420 to 1600 wide), and UNSAVED with "1 warning" at 1420x686 @200 % fitted although the
# plan put it 5 points over. So 1A starts only where the plan is more than HEADER_OVER_PX too wide (the drawn bar cut);
# once it starts, its steps go on until the plan itself fits.
HEADER_OVER_PX = 18
_drawn_header: Optional[float] = None
_drawn_top: Optional[float] = None                   # 2A: the header's own drawn width (set_drawn_top)
_header_listener = None
_strip_listener = None


def set_drawn_header(px) -> None:
    """The Viewport window's drawn width in px (ui/layout.StudioLayout), the width of the status bar docked under it
    and, in normal mode, of the header (2A, fix round 2026-12-26: the header is docked on top of Kit's whole dockspace;
    in normal mode the Viewport window spans that); 0 / None: not known. Tells the top bar when it changed."""
    global _drawn_header
    new = float(px) if px and float(px) >= HEADER_KNOWN_PX else None
    if new is not None and _drawn_header is not None and round(new) == round(_drawn_header):
        return
    _drawn_header = new
    if _header_listener is not None:
        try:
            _header_listener()
        except Exception:                                # noqa: BLE001  (a closed top bar: nothing to fit)
            pass
    if _strip_listener is not None:                      # fix round 2026-12-25: the status bar's gaps (vehicle_screen)
        try:
            _strip_listener()
        except Exception:                                # noqa: BLE001  (a closed status bar: nothing to fit)
            pass


def header_px() -> Optional[float]:
    return _drawn_header


def set_drawn_top(px) -> None:
    """2A (owner message 14; fix round 2026-12-26): the header's own drawn width (ui/top_bar.TopBar, its window). In
    Developer mode the header spans the whole window, wider than the Viewport window (header_px). 0 / None or under
    HEADER_KNOWN_PX: not known. Tells the top bar when it changed."""
    global _drawn_top
    new = float(px) if px and float(px) >= HEADER_KNOWN_PX else None
    if new is None or (_drawn_top is not None and round(new) == round(_drawn_top)):
        return
    _drawn_top = new
    if _header_listener is not None:
        try:
            _header_listener()
        except Exception:                                # noqa: BLE001  (a closed top bar: nothing to fit)
            pass


def top_px(developer: bool) -> Optional[float]:
    """The width the header is planned for (ui/top_bar.TopBar._plan): in Developer mode its own drawn width when known
    (2A), else the Viewport window's, as before (in normal mode both are the window's width)."""
    return _drawn_top if developer and _drawn_top is not None else _drawn_header


def set_header_listener(fn) -> None:
    """The one top bar that re-fits when the header's width changes (the newest one)."""
    global _header_listener
    _header_listener = fn


def set_strip_listener(fn) -> None:
    """The one status bar that re-fits its gaps when the Viewport window's width changes (the newest one; fix round
    2026-12-25, ui/vehicle_screen.strip_gap)."""
    global _strip_listener
    _strip_listener = fn


def _problems_px(problems) -> float:
    ws = [text_px(t, "caption") if k == "none" else button_px(t, "label") for t, k in problems]
    return sum(ws) + theme.SPACE["s2"] * max(0, len(ws) - 1)


def count_number(text: str) -> str:
    """The number of a count text (core/plain_words.count_text: "12 errors" -> "12"), whole."""
    return str(text).split(" ", 1)[0]


def _symbols_px(problems) -> float:
    """1A: the counts as symbol and number (each a button of its number with its sign), "No problems" as it is."""
    ws = [text_px(t, "caption") if k == "none" else button_px(count_number(t), "label") + COUNT_SIGN_PX
          for t, k in problems]
    return sum(ws) + theme.SPACE["s2"] * max(0, len(ws) - 1)


def header_need(name: str, saved: bool, problems, light: Optional[str], dot: bool, undo: bool = True,
                help_: bool = True) -> float:
    """The header's width as built at 1920 / 1600 for these texts: HEADER_PX plus their differences to HEADER_REF
    (the rig name in the body text; UNSAVED a chip; the counts buttons; the display-light words a tool button's text;
    the Sensors dot's four spaces in a screen's text); a tool that is not there (undo / redo, help, display light)
    takes its width and gaps out."""
    g = HEADER_GAPS
    d = text_px(name, "body") - text_px(HEADER_REF["name"], "body")
    if not saved:
        d += chip_px("UNSAVED") - text_px("saved", "caption")
    d += _problems_px(problems) - _problems_px(HEADER_REF["problems"])
    if light is None:
        d -= theme.SIZE["control"] + button_px(HEADER_REF["light"]) + g["tool_space"]
    else:
        d += text_px(light, "label") - text_px(HEADER_REF["light"], "label")
    if not dot:
        d -= text_px("    ", "label")
    if not undo:
        d -= 2 * theme.SIZE["control"] + g["tool_sep"] + 3 * g["tool_space"]
    if not help_:
        d -= theme.SIZE["control"] + g["tool_space"]
    return HEADER_PX + d


def step_number_px(i: int, dot: bool = False) -> float:
    """D9: a screen's button with its number and symbol only (the name in its tooltip): as wide as the number (with the
    Sensors dot's four spaces), at least a control (32 points), so that the 16-point symbol above it is never squeezed."""
    return max(float(theme.SIZE["control"]), float(-(-button_px(f"{i}" + ("    " if dot else ""), "label") // 1)))


def screens_number_px(dot: bool) -> float:
    """The seven screens with number and symbol only (the dot on Sensors only, as ui_shell.step_dot)."""
    return sum(step_number_px(i, dot and n == "Sensors") for i, n in enumerate(_shell.STEP_ICONS, 1))


def header_plan(avail: Optional[float], name: str, saved: bool, problems, light: Optional[str], dot: bool,
                developer: bool = False, undo: bool = True, help_: bool = True) -> dict:
    """How the header is built in `avail` px (UI pass step D, the lead's order): as at 1920 / 1600 when it fits
    (tight False: the same build); else 1. room from the gaps between the groups, the screens and the tools
    (labels and icons whole, at their size); 2. the rig name shortened in the middle with "..." (NAME_MIN_PX at least,
    else not shown, "Rig" with it), the full status in the tooltip; 3. D9 / Q5 (Bug 24, fix round 2026-12-26), one at a
    time while still too wide: the display-light words (light_word), the words "Developer mode" (dev_word), the
    screens' names (tab_names), the word OpenRobotaxi next to the logo (brand_name), each with its full text in a
    tooltip; "saved" / UNSAVED and the problem counts are always shown; the tools and the Developer mode box never cut,
    16 px from the edge (8 px when 16 does not fit); 4. 1A (owner, message 14), only while still too wide: the counts
    as symbol and number (count_words), then UNSAVED as its mark (unsaved_word); see `_short_marks`. need: the planned
    width (wider than `avail`: even all of it does not fit; the header is then cut at the right as before).
    `developer` is kept for the callers (both modes alike)."""
    g, m = HEADER_GAPS, HEADER_MIN
    need = header_need(name, saved, problems, light, dot, undo, help_)
    plan = dict(g, tight=False, name=name, rig_word=True, light_word=True, dev_word=True, tab_names=True,
                brand_name=True, count_words=True, unsaved_word=True, need=need,
                tip=f"Rig {name} {'saved' if saved else 'UNSAVED'}, " + ", ".join(t for t, _k in problems))
    if avail is None or need - (g["right"] - m["right"]) <= avail:     # fits (the margin may be 16 px instead of 20)
        return plan
    plan["tight"] = True
    short = HEADER_STEP_PX * -(-(need - avail) // HEADER_STEP_PX)
    n_tool = 3 + (3 if undo else 0) + (1 if help_ else 0) + (1 if light is not None else 0)   # spacings in the tools

    def take(key, per, count=1, floor=None):
        nonlocal short
        low = m[key] if floor is None else floor
        if short <= 0 or plan[key] <= low:
            return
        r = min(plan[key] - low, -(-short // (per * count)))
        plan[key] -= r
        short -= r * per * count
    take("right", 1)
    take("tools", 1)
    take("rig", 1)
    take("left", 1)
    take("step", 1, 6)
    take("tool_space", 1, n_tool)
    take("tool_sep", 1, 2 if undo else 1)
    take("right", 1, floor=HEADER_RIGHT_LAST)
    if short > 0:
        name_px = text_px(name, "body")
        if HEADER_HIDE:
            shown = shorten_text(name, name_px - short, "body") if name_px - short >= NAME_MIN_PX else ""
        else:                                            # D28a: shortened in the middle down to "..." alone
            shown = shorten_text(name, name_px - short, "body") or "..."
        plan["name"], plan["name_room"] = shown, name_px - short
        short -= name_px - (text_px(shown, "body") if shown else -theme.SPACE["s2"])
    if not HEADER_HIDE:                                  # D28a: nothing is hidden; still too wide: cut, as before
        plan["need"] = avail + short
        return plan
    if short > 0 and not plan["name"]:                    # no name: "Rig" alone says nothing (its tooltip stays)
        plan["rig_word"] = False
        short -= text_px("Rig", "caption") + theme.SPACE["s2"]
    if short > 0 and light is not None:                  # D9: "Display light OFF" to its symbol: header_need's
        plan["light_word"] = False                       # difference for these words back, the measured button out
        short -= text_px(light, "label") - text_px(HEADER_REF["light"], "label") + KIT_REAL * button_px(HEADER_REF["light"])
    if short > 0:                                        # D9: "Developer mode" to its box (and the 4 px before it)
        plan["dev_word"] = False
        short -= KIT_REAL * text_px(DEVELOPER_WORDS, "caption") + theme.SPACE["s1"]
    if short > 0:                                        # D9: the screens' names to number and symbol
        plan["tab_names"] = False
        short -= HEADER_SCREENS_PX - (0.0 if dot else text_px("    ", "label")) - screens_number_px(dot)
    if short > 0:                                        # Q5: the word OpenRobotaxi next to the logo, last
        plan["brand_name"] = False
        short -= theme.BRAND_W - BRAND_NO_NAME_PX
    plan["need"] = avail + _short_marks(plan, short, saved, problems)
    return plan


def _short_marks(plan: dict, short: float, saved: bool, problems) -> float:
    """1A (owner, message 14: "Nothing changes at sizes where everything fits today"): after every step of D9 / Q5, only
    where the header is still more than HEADER_OVER_PX too wide (`short`: what the plan is too wide), and then while it
    is too wide, in this order: the error and warning counts as symbol and number (plan["count_words"] False), then
    UNSAVED as its mark in the same yellow box (plan["unsaved_word"] False). -> what is still too wide (<= 0: fits)."""
    if short <= HEADER_OVER_PX:                          # the drawn bar fits (or is cut by less than the plan over-counts)
        return short
    if any(k != "none" for _t, k in problems):
        plan["count_words"] = False
        short -= _problems_px(problems) - _symbols_px(problems)
    if short > 0 and not saved:
        plan["unsaved_word"] = False
        short -= chip_px("UNSAVED") - UNSAVED_MARK_PX
    return short


# ------------------------------------------------------------------------------------------------ numbers kept whole
# Fix round 2026-12-25 (the review of e382959, 5g; the user: "never shorten a number, and keep a number and its unit on
# the same line"). Kit's word wrap (Dear ImGui) breaks a line at a space and after . , ; ! ? and " - also after the
# decimal point of "0.75" and inside "v0.3.0" (the lead's Kit check nbsp_check_e382959: at 250 px "...from the route:
# 0." / "36 m (limit 0.75 m)"; a no-break space does not stop that). So a wrapped label whose width is known when it
# is built takes its line breaks from `lines`: a "\n" at a space where the line would be wider than the label, never
# between a number and its unit (or the "x" of "122.84 x 31.65"), so that every line fits and Kit has no reason to
# break inside a number. Only spaces become line breaks: every word and number stays exactly the same (the text check
# folds whitespace). The label keeps word_wrap=True for a narrower drawn width (a panel dragged narrower after the
# build: Kit's own breaks again; listed in the notes).
UNITS = frozenset(("m", "m/s", "m/s2", "m/s\u00b2", "s", "ms", "min", "h", "%", "deg", "deg/s", "\u00b0", "Hz", "kHz",
                   "B", "kB", "KB", "MB", "GB", "TB", "KiB", "MiB", "GiB", "px", "mm", "cm", "km", "km/h", "rad",
                   "rad/s", "fps", "x", "UTC", "V", "W"))
_NUMBER = re.compile("[-+~\u2212]?v?(?:\\d+(?:[.,:]\\d+)*|\\.\\d+)(?:[x\u00d7]\\d+(?:[.,]\\d+)*)?(?:x|%|\u00b0)?")
_OPEN, _CLOSE = "([\"'", ")]\"',;:.!?"


def _core(word: str) -> str:
    return word.lstrip(_OPEN).rstrip(_CLOSE)


def _glued(a: str, b: str) -> bool:
    """No line break between the words `a` and `b`: a number and its unit, a number and the "x" after it, an "x"
    and the number after it, and a word and the count that ends its clause ("thinned 0.", "collapsed 0,": the
    review of e382959 saw "thinned" / "0.")."""
    ca, cb = _core(a), _core(b)
    num_a = bool(ca) and _NUMBER.fullmatch(ca) is not None
    num_b = bool(cb) and _NUMBER.fullmatch(cb) is not None
    count = num_b and b != b.rstrip(",.;") and ca[-1:].isalpha()
    return (num_a and cb in UNITS) or (ca in ("x", "\u00d7") and num_b) or count


def lines(text: str, width_px: Optional[float], token: str = "body") -> str:
    """`text` with "\\n" where a label `width_px` wide (fit estimates: upper bounds) is to break it: at a space only,
    never between a number and its unit; a group wider than the label stays whole on its own line. The text's own
    "\\n" stay. `width_px` None (not known): the text as it is."""
    if not width_px or width_px <= 0:
        return text
    out = []
    for para in str(text).split("\n"):
        parts = re.split(r"( +)", para)
        words, gaps = parts[0::2], parts[1::2]
        groups, seps = [words[0]], []
        for k in range(1, len(words)):
            if words[k - 1] and words[k] and _glued(words[k - 1], words[k]):
                groups[-1] += gaps[k - 1] + words[k]
            else:
                seps.append(gaps[k - 1])
                groups.append(words[k])
        line, done = groups[0], []
        for sep, grp in zip(seps, groups[1:]):
            if not line.strip() or text_px(line + sep + grp, token) <= width_px:
                line += sep + grp
            else:
                done.append(line)
                line = grp
        done.append(line)
        out.append("\n".join(done))
    return "\n".join(out)


_KIT_BREAKS = ".,;!?\""
KIT_REAL = 0.9                                       # Kit's drawn width is at least this share of text_px (margin)


def kit_width(text: str, width_px: Optional[float], token: str = "body") -> Optional[float]:
    """A width (at most `width_px`) for a wrapped label whose text cannot be given line breaks itself (a planted-loss
    pin keeps its source as it is): there Kit's own word wrap breaks `text` where `lines` does, because every line of
    `lines` fits and the next piece Kit could add (up to its next space or . , ; ! ? ") does not, with a margin for
    the estimate (KIT_REAL). Tried from `width_px` down to half of it, in 2 px steps; `width_px` when the text fits on
    one line; None when no width works (then the label keeps its width and Kit's own breaks)."""
    if not width_px or width_px <= 0:
        return None
    if text_px(text, token) <= width_px and "\n" not in text:
        return float(width_px)
    w = float(width_px)
    while w >= width_px / 2.0:
        broken = lines(text, w, token).split("\n")
        lo = max(text_px(ln, token) for ln in broken)
        hi = float(width_px)
        for a, b in zip(broken, broken[1:]):
            b = b.lstrip(" ")
            cut = min([i + 1 for i, ch in enumerate(b) if ch in _KIT_BREAKS] + [b.find(" ") if " " in b else len(b)])
            hi = min(hi, KIT_REAL * text_px(a.rstrip(" ") + " " + b[:max(cut, 1)], token))
        if lo < hi:
            return (lo + hi) / 2.0
        w -= 2.0
    return None


# Bugs 19 / 20 (fix round 2026-12-26; the user's B3 / B5: "A shortened number is always a bug"): Kit's own word wrap
# breaks a line after a "." too, also inside a number ("expected speed about 0." / "13x real time"). `lines` breaks a
# text only at spaces and never inside a number, for the width it is given; but Kit wraps a label again where it is
# drawn narrower than that: a first start at 1440x776 builds the first page for 324 px (page_now_px before the layout
# has said the panel's width) while it is drawn 287 px wide, and a panel dragged narrower is not built again.
# keep_whole breaks the label's text again for its drawn width each time that width changes: every line then fits by
# the estimates (upper bounds of Kit's widths), so Kit has nothing to wrap.
def keep_whole(label, text: str, token: str = "body", inset: float = 0.0):
    """`label`: a word-wrapped ui.Label showing `text` (as it is, or broken by `lines` for some width). From now on,
    each time its drawn width changes (omni.ui's computed-size callback), its text is `lines(text, drawn width -
    inset, token)`: Kit never wraps a line itself and so never splits a number after its decimal point. `inset`: what
    of the label's drawn width its text does not get (0 for a plain label). Returns the label."""
    seen = []

    def again():
        try:
            w = float(label.computed_width) - inset
        except Exception:                                # noqa: BLE001  (a label that is gone: nothing to fit)
            return
        if w <= 0 or (seen and abs(w - seen[0]) < 0.5):
            return
        seen[:] = [w]
        new = lines(text, w, token)
        if label.text != new:
            label.text = new

    try:
        label.set_computed_content_size_changed_fn(again)
    except Exception:                                    # noqa: BLE001  (a widget without the callback: as before)
        pass
    return label
