"""The MyBots Studio theme "Ridgeline": every colour, font, size, spacing, corner, shadow and motion token, and the one
omni.ui style dict built from them (docs/ui/UI_REDESIGN_PROTOTYPE.md section 1, docs/ui/THEME_GUIDE.md).

Screens never write a colour, size or radius. They name their widgets (``name="primary"``, ``name="value"``, or
``style_type_name_override="Splitter"``) and the window frame carries ``style()``. omni.ui.scene shapes take colour
arguments, not styles: they use ``SCENE[...]``.

Pure python: no omni import at module level, so the tokens and the style are unit-tested offline
(tests/unit/test_ui_theme.py). ``style()`` imports omni.ui only to turn alignment names into ``ui.Alignment`` values.

Colours are packed as omni.ui does, 0xAABBGGRR (``/opt/IsaacSim/extscache/omni.ui-3.3.1+00c488ae.lx64.r.cp312/
omni/ui/color_utils.py:135``: ``(a << 24) + (b << 16) + (g << 8) + r``).
"""
from __future__ import annotations

import colorsys
from pathlib import Path
from typing import Dict, Optional, Tuple

ICON_DIR = Path(__file__).resolve().parent / "icons"
# The visible app name (user 2026-12-24). Only the visible name changed: packages, folders, commands, settings and
# recording fields keep their names. The version is in the window title (apps/mybots.studio.app.kit).
APP_NAME = "OpenRobotaxi"
# The top bar's brand (user request 2026-12-25, top bar; was one header picture on a cream panel, UI pass 2026-12-25,
# step A): the logo of mybots-dark.svg (sha256 13627e0e...) on a small cream tile with rounded corners, like an app
# icon, and the name "OpenRobotaxi" in the website's lettering in the light text colour, straight on the dark bar.
# One picture of each per text size setting (DPI scale): (file, width px, height px), shown at its own pixel size,
# never scaled (brand_tile, brand_name). Built by tools/brand/make_topbar_brand.py from tools/brand/src/ (the original
# SVG, drawn as it is, and the old header pictures, whose lettering the name picture keeps pixel for pixel). Brand
# assets, not licensed under Apache 2.0 (NOTICE). The checksums are the ones of tools/brand/SHA256SUMS
# (tests/unit/test_ui_pass_a_2026_12_25.py checks the files against them).
# Layout in points (BRAND_*): the block 208 wide (as before: the tabs stay where they are); the tile 40 x 40, 8 from
# the left and top edges (8 below in the 56-point bar); the name picture from x 56 and the bar's top, the bar's full
# height (the lettering where it was, centred on its capitals like the tile). Placed from the top, not centred, so
# that both land on whole pixels when Kit makes the bar a fraction of a point taller (ui/top_bar.py _brand).
BRAND_DIR = Path(__file__).resolve().parent / "brand"
BRAND_TILE = {1.0: ("tile_100.png", 40, 40), 1.25: ("tile_125.png", 50, 50), 1.5: ("tile_150.png", 60, 60),
              1.75: ("tile_175.png", 70, 70), 2.0: ("tile_200.png", 80, 80)}
BRAND_NAME = {1.0: ("name_100.png", 152, 56), 1.25: ("name_125.png", 190, 70), 1.5: ("name_150.png", 228, 84),
              1.75: ("name_175.png", 266, 98), 2.0: ("name_200.png", 304, 112)}
BRAND_SHA256 = {
    "name_100.png": "1180d9b1aea9bbc62db91ae5269fc2ebe516f3e2837a9a83e64de2e7368184bf",
    "name_125.png": "93e005536d572de217b580866ebd72d0c4102474c4edfb4ae00ca3e9765033a9",
    "name_150.png": "5af119989cfb1e2edbba4fe1de0abd3deb6a8d8fcb5690ed0363b6d60a80aa2b",
    "name_175.png": "587352f331c8063eeb4985e6d2fd73c905aacfb7c4cbcf6b11a70eb114ae4039",
    "name_200.png": "c5de31af7f3693b0f217f7386fbb032cd3d4f24bcbc20fb02bdccdaf524fdfce",
    "tile_100.png": "e0df66a08b963d4138b70a49b7497eb75a6b6f7fc4aac250c139453cf0358965",
    "tile_125.png": "c79c1372a9e3d4d53be4f5a54e6d790738116b6f8b1ae6261b9366a97c4bb9be",
    "tile_150.png": "58debea638b3a2ef41379b42d682f013090b80996efa44126741da0f91eabd9c",
    "tile_175.png": "501a7841428ffec6b2d1b90e0e3c277547492f9fe024a8baae6e9684be952f13",
    "tile_200.png": "4c718a3b8d379899c629d6c1d672062d5f844aecd0f65ffd5f26159fe7339e5c",
}
BRAND_W, BRAND_TILE_X, BRAND_TILE_Y, BRAND_NAME_X = 208, 8, 8, 56          # points
FONT_DIR_TOKEN = "${fonts}"                  # Kit resolves it to /opt/IsaacSim/kit/resources/fonts (NVIDIA-provided)


def _brand_pick(table, dpi_scale) -> Tuple[str, float, float]:
    """(path, width, height) of the picture made for the largest offered text size not above the app's DPI scale
    (``ui.Workspace.get_dpi_scale()``; below the smallest: the smallest), with its size in omni.ui points = its pixels
    / scale, so that it covers exactly its own pixels (never scaled). Q4 / D10 (owner, fix round 2026-12-26): "At 100,
    125, 150, 175 and 200 % nothing changes. Only between them may the logo be smaller, by up to 20 %. It must stay
    sharp and complete." The nearest picture was larger than its room just below an offered size (at 115 % the name
    picture of 125 % ended 13 points past the 208-point block, over the first screen); the one below is smaller by
    at most 20 % (just under 125 %: 40 of 50 pixels). An unreadable scale counts as 1.0."""
    try:
        s = float(dpi_scale)
    except (TypeError, ValueError):
        s = 1.0
    if not 0.5 <= s <= 4.0:
        s = 1.0
    below = [k for k in table if k <= s + 1e-6]
    key = max(below) if below else min(table)
    name, w, h = table[key]
    return str(BRAND_DIR / name), w / s, h / s


def brand_tile(dpi_scale) -> Tuple[str, float, float]:
    """The logo on its cream tile (the tile is in the picture): see _brand_pick."""
    return _brand_pick(BRAND_TILE, dpi_scale)


def brand_name(dpi_scale) -> Tuple[str, float, float]:
    """The name OpenRobotaxi in the light text colour on a clear background: see _brand_pick."""
    return _brand_pick(BRAND_NAME, dpi_scale)

# ---------------------------------------------------------------------------------------------------------- colours
# name -> (hex, alpha). UI pass 2026-12-25, step A: the user's colour list (PART3 3.3, the main ones from
# https://mybotsinc.com). Every colour is solid (panels are not see-through); each is used only for its role (green
# only passed / OK / ready, yellow only warnings, red only errors and delete, blue only cameras, violet only lidar,
# orange only the main button and what is selected). The contrast of every text colour is checked by the unit test.
COLORS: Dict[str, Tuple[str, float]] = {
    "bg.window": ("#141413", 1.00),         # background: header, status bar, gaps, map, the frame Kit keeps
    "bg.panel": ("#1B1B1A", 1.00),          # panel (solid)
    "bg.card": ("#252523", 1.00),           # card
    "bg.control": ("#30302D", 1.00),        # control: field and button fill
    "bg.selected": ("#30302D", 1.00),       # selected row, the active screen
    "bg.hover": ("#3B3B37", 1.00),          # mouse over a control (a button or field filled #30302D: it still reacts)
    # mouse over where violet, red or unavailable text can be: a row, a frameless or outlined button (the user's
    # decision B of 2026-12-25: "Use #30302D wherever violet, red or greyed-out text can be under the mouse")
    "bg.hover_soft": ("#30302D", 1.00),
    "bg.pressed": ("#252523", 1.00),        # pressed: one step darker than a control (no colour of its own)
    "bg.overlay": ("#1B1B1A", 1.00),        # a panel over the 3D picture: solid, the panel colour
    "bg.transparent": ("#000000", 0.00),
    "border.hairline": ("#30302D", 1.00),   # thin lines (dividers, the lines between the panels)
    "border.strong": ("#4B4A44", 1.00),     # outline of fields and buttons
    "border.focus": ("#F6F4EF", 1.00),     # the chosen card, a pressed field (the text colour, solid)
    "text.primary": ("#F6F4EF", 1.00),      # text
    "text.secondary": ("#CDCAC0", 1.00),    # labels and sentences
    "text.muted": ("#A9A69B", 1.00),        # hints and units
    "text.disabled": ("#7B796F", 1.00),     # unavailable (at least 3:1, unit test)
    "text.on_fill": ("#191A18", 1.00),      # text on orange
    "accent": ("#F6F4EF", 1.00),            # selected text and icons (signal white)
    "brand.orange": ("#FF991B", 1.00),
    "brand.cream": ("#F7F6F1", 1.00),       # the logo's tile in the top bar (drawn into the tile pictures)
    "brand.name": ("#191A18", 1.00),        # the name's colour in the old header pictures (the build's source)
    "button.primary": ("#FF991B", 1.00),
    "button.primary_hover": ("#FFAE47", 1.00),
    "button.primary_pressed": ("#E08210", 1.00),
    "sensor.camera": ("#3CC8EB", 1.00),
    "sensor.lidar": ("#B08CFF", 1.00),
    # not in v0.2.0 (mount markers and the picker's greyed-out entries only): the unavailable grey, as blue is for
    # cameras only and violet for lidar only (UI pass, 3.3)
    "sensor.ultrasonic_acoustic": ("#7B796F", 1.00),
    "sensor.radar_info": ("#7B796F", 1.00),
    "status.ok": ("#5BD68A", 1.00),
    "status.warning": ("#F2C230", 1.00),
    "status.error": ("#FF6B6B", 1.00),
    "shadow.popup": ("#000000", 0.55),      # the one shadow left: a popup over a panel (panels are flat)
}

# One fixed colour per sensor type (table, 3D view, charts). The keys are the rig types of the runtime's schema
# (mybots_runtime/rig/sensor_types.rig_types()), plus the mount category "ultrasonic" for a built-in head. v0.2.0 (user
# decision 2026-12-22: cameras and the roof lidar only): only camera and lidar are sensors a rig can carry. The radar
# and ultrasonic colours mark MOUNTS (the table's icon column, the 3D markers, the minimap) and the picker's two
# greyed-out entries are drawn muted, not in these colours. NVIDIA Physics Raycast was removed and has no colour.
# UI pass 2026-12-25 (3.3): both are the unavailable grey (text.disabled), as these mounts cannot carry a sensor in
# v0.2.0; they are told apart by their icon and their name, not by colour.
SENSOR_COLOR = {
    "camera": "sensor.camera",
    "lidar": "sensor.lidar",
    "ultrasonic_acoustic": "sensor.ultrasonic_acoustic",
    "radar": "sensor.radar_info",
    "ultrasonic": "sensor.ultrasonic_acoustic",   # an ultrasonic head (built in, information only): the category colour
}
SENSOR_TYPES = ("camera", "lidar", "ultrasonic_acoustic", "radar")
ZONE_TYPES = ("camera", "lidar")                  # the only types with a coverage zone (user decision 2026-12-22)

# Text colours: at least 4.5:1 on every background text is drawn on (window, panel, card, control); unavailable text
# at least 3:1 (the user's PART3 3.5). The unit test recomputes both tables.
TEXT_COLORS = ("text.primary", "text.secondary", "text.muted", "accent", "sensor.camera", "sensor.lidar", "status.ok",
               "status.warning", "status.error")
UNAVAILABLE_COLORS = ("text.disabled", "sensor.ultrasonic_acoustic", "sensor.radar_info")
MIN_CONTRAST, MIN_CONTRAST_UNAVAILABLE = 4.5, 3.0

WARNING_HOVER = ("status.warning", 0.12)      # the warning button's mouse-over fill: (colour, alpha) over the bar

# Button kinds: (fill, mouse over, pressed, outline, text). UI pass 2026-12-25 (3.3): controls #30302D with the #4B4A44
# outline; frameless kinds (ghost, tool, tab, step, row) have no outline in any state. Fix round 2026-12-25 (the user's
# decision B): a kind without a fill of its own turns #30302D under the mouse (bg.hover_soft), a kind filled #30302D
# turns #3B3B37 (bg.hover).
BUTTON_KINDS = {"primary": ("button.primary", "button.primary_hover", "button.primary_pressed", "button.primary", "text.on_fill"),
                "secondary": ("bg.control", "bg.hover", "bg.pressed", "border.strong", "text.primary"),
                "ghost": ("bg.transparent", "bg.hover_soft", "bg.pressed", "bg.transparent", "text.secondary"),
                "tool": ("bg.transparent", "bg.hover_soft", "bg.pressed", "bg.transparent", "text.secondary"),
                "danger": ("bg.transparent", "bg.hover_soft", "bg.pressed", "status.error", "status.error"),
                # the status strip's Log button while there are warnings and no error (classic: the warning colour);
                # under the mouse a 12 % yellow (as before: yellow text, which the decision B does not name)
                "warning": ("bg.transparent", WARNING_HOVER, "bg.pressed", "status.warning", "status.warning"),
                "tab": ("bg.transparent", "bg.hover_soft", "bg.pressed", "bg.transparent", "text.secondary"),
                "step": ("bg.transparent", "bg.hover_soft", "bg.pressed", "bg.transparent", "text.secondary"),
                # a pick-one option: outlined; the chosen one filled
                "segment": ("bg.transparent", "bg.hover_soft", "bg.pressed", "border.strong", "text.secondary"),
                # an option of a pick-one choice in one joined row (UI pass step C, 3.6; widgets.choice_row):
                # frameless inside the row's one outline; the chosen one filled, with the orange line below it
                "choice": ("bg.transparent", "bg.hover_soft", "bg.pressed", "bg.transparent", "text.secondary"),
                "row": ("bg.transparent", "bg.hover_soft", "bg.pressed", "bg.transparent", "text.primary"),
                "picker": ("bg.control", "bg.hover", "bg.pressed", "border.strong", "text.primary")}


def hover_pairs():
    """Every (mouse-over fill, text colour) the theme draws (the user's decision B, 2026-12-25: "The test must check
    every text colour against the mouse-over colour really used behind it"): a button kind's text on its mouse-over
    fill; any text colour in a row (Rectangle::row / row_hover: mount names, the sensor-type violet, red errors, the
    unavailable grey); an icon button's text; a field's text; a collapsable frame's title (normal and warning). An
    unavailable button or field draws its own look (no fill, the unavailable text) and is not listed."""
    pairs = {(hov, txt) for _bg, hov, _pr, _bo, txt in BUTTON_KINDS.values()}
    pairs |= {("bg.hover_soft", t) for t in TEXT_COLORS + UNAVAILABLE_COLORS}       # a row, under the mouse
    pairs |= {("bg.hover_soft", "text.secondary"), ("bg.hover", "text.primary"), ("bg.hover", "status.warning")}
    return sorted(pairs, key=str)

# THE ONE BLIND COLOUR (user 2026-12-22: "one BLIND chip colour"). Every BLIND mark is drawn from this token: the chip
# (chip kind BLIND_CHIP: the Rig sensor table, the Sensors settings panel), the word in the mount table's status
# column (Label::blind), the status icon (status_blind) and the 3D marker's triangle (SCENE["blind"]). Chosen:
# the warning colour. Why: BLIND is a property of the MOUNT on this vehicle and is shown on empty mounts too, where
# nothing is wrong yet; five of the six classic places drew it in the warning colour (only the Rig table used the
# error colour, rig_view.py `badge("BLIND", "err")`); what blocks a run is drawn in the error colour by its own
# words, unchanged ("Simulation: REFUSED", the ERROR lines). Design doc section 14, "Seventh round".
BLIND_COLOR = "status.warning"
BLIND_CHIP = "blind"

# Anomaly markers of the Recordings timeline (strip image + legend swatches). The values are the classic ones
# (the classic recordings_view.py MARK_COL, removed with the classic UI in audit item 17; tests/unit/test_ui_screens.py
# holds those values and checks them): data colours of a chart, kept so a
# recording looks the same as before. They are swatches and image pixels only, never a text colour (the legend text
# is Label::muted). Whether they should move to the status colours is an open item for the user (design doc 14).
MARKER_COLOR: Dict[str, str] = {
    "collapsed": "#EB5757",
    "skipped": "#34C6B4",               # teal (2026-12-24: the orange is the brand colour of the playback bar)
    "thinned": "#F2BE3C",
    "bad_gap": "#C83CC8",
    "severely_thinned": "#A6E05A",      # lime (2026-12-24, as skipped)
    "incomplete": "#78A0FA",
}

# ------------------------------------------------------------------------------------------------- type, space, ...
FONTS = {"Rg": "NVIDIASans_Rg.ttf", "Md": "NVIDIASans_Md.ttf", "Bd": "NVIDIASans_Bd.ttf"}
# Text sizes (UI pass 2026-12-25, step B; the user's PART3 3.5): Kit's own font (NVIDIASans, Kit's resources/fonts),
# three sizes only: heading (bold), normal, small. The user's capital heights at 1920x1080, text size 1.0: 12 / 10 /
# 9 px (before: 11 / 8 / 7, from font_size 20 / 14 / 13). From the font files: a capital is 700/1000 em, and Kit
# draws a font_size N as N px from ascender to descender (1260/1000 em; the 0.80 em ratio of ui/fit.py, measured on
# the 2026-12-22 pictures), so a capital is N * 700 / 1260 = 0.556 N px: 22 -> 12.2, 18 -> 10.0, 16 -> 8.9.
# NOT CONFIRMED until the lead measures the pictures (17 would give 9.4 if 16 measures 8).
TEXT_PX = {"heading": 22, "normal": 18, "small": 16}
CAP_HEIGHT_PER_PX = 700 / 1260                    # NVIDIASans Rg / Md / Bd: capHeight 700, ascender 980, descender -280
# token -> (px, weight): every token is one of the three sizes. The weights are as before (body and small text
# Regular, labels, values and button text Medium, headings Bold). NVIDIASans digits share one advance width.
TYPE = {
    "caption": (TEXT_PX["small"], "Rg"),
    "body": (TEXT_PX["normal"], "Rg"),
    "label": (TEXT_PX["normal"], "Md"),
    "value": (TEXT_PX["normal"], "Md"),
    "heading": (TEXT_PX["heading"], "Bd"),
    "title": (TEXT_PX["heading"], "Bd"),
    "display": (TEXT_PX["heading"], "Bd"),
}
MIN_FONT_PX = TEXT_PX["small"]                    # nothing smaller: tooltips, dialogs, map, minimap, 3D view labels
SPACE = {"s0": 2, "s1": 4, "s2": 8, "s3": 12, "s4": 16, "s5": 24, "s6": 32}
# Heights of the frame (UI pass 2026-12-25, step A, the user's PART3 3.4): header 56, panel title bar 44, status bar
# 32; the 1 px line between two of them comes on top (BORDER["hairline"]). "tab_bar" is the bottom tabs' height, =
# core/ui_shell.TAB_BAR_PX: the user's 36 px (UI pass step B4, the lead's 6a; was 32).
# UI pass step C (the user's PART3 3.6): buttons and fields 32 px high ("control", was 28); a panel footer's main
# button 40 px ("button_main"); corners 6 px ("control", was 4), cards 8 px ("card", was 6).
SIZE = {"row": 28, "control": 32, "button_main": 40, "top_bar": 56, "panel_title": 44, "tab_bar": 36,
        "status_strip": 32, "rail": 28, "splitter": 6, "icon": 20, "icon_small": 16, "status_dot": 8}
RADIUS = {"chip": 3, "control": 6, "card": 8, "panel": 8}
SHADOW = {"popup": dict(color="shadow.popup", thickness=22, offset=(0, 8))}     # panels are flat (no shadow)
BORDER = {"hairline": 1, "focus": 1.5, "selection_bar": 2, "tab_underline": 3}
MOTION = {"fast": 0.100, "base": 0.160, "slow": 0.250}          # seconds; clamped to 0.100-0.250 (core/ui_state.py)
# Panel limits (px) for the overlay panels: core/ui_state.PANEL_LIMITS (one definition; design doc 3, D2 Option A).

# ------------------------------------------------------------------------------------------------------- icon names
ICONS = {
    "screen": ("vehicle", "sensors", "coverage", "rig", "drive", "recordings", "calibration"),
    "sensor": ("camera", "lidar", "ultrasonic_acoustic", "radar_info"),
    "tool": ("search", "filter", "sort_asc", "sort_desc", "undo", "redo", "keyboard", "collapse_left", "collapse_right",
             "collapse_down", "remove", "rtx_output", "rtx_output_off", "display_light", "animation",
             "minimap", "number_entry", "chevron_down", "chevron_right", "disclosure_right", "disclosure_down"),
    "view": ("front", "side", "top", "3d", "frame_selected"),
    "status": ("ok", "warning", "error", "info", "blind", "refused", "estimate", "not_confirmed", "unsaved", "read_only",
               "log"),
    }
ICON_NAMES = tuple(f"{g}_{n}" for g, names in ICONS.items() for n in names)
# Tint of each icon group (status icons carry their meaning colour; sensor icons their sensor colour).
_ICON_TINT = {"status_ok": "status.ok", "status_warning": "status.warning", "status_error": "status.error",
              "status_blind": BLIND_COLOR, "status_refused": "status.error", "status_estimate": "status.warning",
              "status_not_confirmed": "status.warning", "status_info": "text.secondary",
              "sensor_camera": "sensor.camera", "sensor_lidar": "sensor.lidar",
              "sensor_ultrasonic_acoustic": "sensor.ultrasonic_acoustic", "sensor_radar_info": "sensor.radar_info"}


def icon(name: str) -> str:
    """The path of an icon SVG (white strokes, tinted with the style colour)."""
    if name not in ICON_NAMES:
        raise KeyError(f"no icon {name!r}")
    return str(ICON_DIR / f"{name}.svg")


# ------------------------------------------------------------------------------------------------ colour arithmetic
def hex_rgb(h: str) -> Tuple[int, int, int]:
    h = h.lstrip("#")
    if len(h) != 6:
        raise ValueError(h)
    return int(h[0:2], 16), int(h[2:4], 16), int(h[4:6], 16)


def rgba(hex_: str, alpha: float = 1.0) -> int:
    """omni.ui packed colour 0xAABBGGRR (as color_utils.py:135)."""
    r, g, b = hex_rgb(hex_)
    a = int(round(max(0.0, min(1.0, float(alpha))) * 255))
    return (a << 24) + (b << 16) + (g << 8) + r


def color(name: str, alpha: Optional[float] = None) -> int:
    """A token as a packed colour; `alpha` replaces the token's alpha (zones, faint variants)."""
    h, a = COLORS[name]
    return rgba(h, a if alpha is None else alpha)


def sensor_color(type_or_category: str, alpha: Optional[float] = None) -> int:
    return color(SENSOR_COLOR[type_or_category], alpha)


def color_tuple(name: str, alpha: Optional[float] = None) -> Tuple[int, int, int, int]:
    """A token as (r, g, b, a) 0-255, for images drawn with numpy (the FOV dial, core/fov_dial.py)."""
    h, a = COLORS[name]
    r, g, b = hex_rgb(h)
    return r, g, b, int(round(max(0.0, min(1.0, a if alpha is None else alpha)) * 255))


def hue_deg(hex_: str) -> float:
    r, g, b = (c / 255.0 for c in hex_rgb(hex_))
    return colorsys.rgb_to_hsv(r, g, b)[0] * 360.0


def hue_distance(a: float, b: float) -> float:
    d = abs(a - b) % 360.0
    return min(d, 360.0 - d)


def composite(fg_hex: str, alpha: float, bg_rgb: Tuple[float, float, float]) -> Tuple[float, float, float]:
    """`fg` at `alpha` over an opaque background (0-255 floats)."""
    f = hex_rgb(fg_hex)
    return tuple(alpha * f[i] + (1.0 - alpha) * bg_rgb[i] for i in range(3))


def luminance(rgb) -> float:
    """WCAG 2 relative luminance of 0-255 sRGB."""
    def ch(c):
        c = c / 255.0
        return c / 12.92 if c <= 0.03928 else ((c + 0.055) / 1.055) ** 2.4
    r, g, b = (ch(c) for c in rgb)
    return 0.2126 * r + 0.7152 * g + 0.0722 * b


def contrast(fg_rgb, bg_rgb) -> float:
    la, lb = sorted((luminance(fg_rgb), luminance(bg_rgb)), reverse=True)
    return (la + 0.05) / (lb + 0.05)


def backgrounds() -> Dict[str, Tuple[float, float, float]]:
    """The backgrounds text is drawn on, each layer composited over the one below (all solid since the UI pass of
    2026-12-25, so each is its own colour): window, panel, card, control (field, button, selected row), hover
    (mouse over a row or a button), and the overlay over the 3D picture over pure white and pure black (solid now:
    both are the overlay colour)."""
    window = tuple(float(c) for c in hex_rgb(COLORS["bg.window"][0]))
    panel = composite(*COLORS["bg.panel"], window)
    card = composite(*COLORS["bg.card"], panel)
    control = composite(*COLORS["bg.control"], card)
    hover = composite(*COLORS["bg.hover"], card)
    return {"window": window, "panel": panel, "card": card, "control": control, "hover": hover,
            "hover_soft": composite(*COLORS["bg.hover_soft"], card),
            "overlay_white": composite(*COLORS["bg.overlay"], (255.0, 255.0, 255.0)),
            "overlay_black": composite(*COLORS["bg.overlay"], (0.0, 0.0, 0.0))}


def contrast_table() -> Dict[str, Dict[str, float]]:
    """{text colour: {background: contrast}} for the text colours and the unavailable colours."""
    bgs = backgrounds()
    return {t: {k: round(contrast(hex_rgb(COLORS[t][0]), bg), 2) for k, bg in bgs.items()}
            for t in TEXT_COLORS + UNAVAILABLE_COLORS}


# ------------------------------------------------------------------------------------------------ omni.ui.scene
def _scene() -> Dict[str, int]:
    s = {}
    for t in SENSOR_TYPES:
        key = SENSOR_COLOR[t]
        s[f"sensor.{t}"] = color(key)
        s[f"marker_empty.{t}"] = color(key, 0.85)
        s[f"click_disc.{t}"] = color(key, 0.02)
    for t in ZONE_TYPES:                                     # no zone colour for radar or ultrasonic (2026-12-22)
        key = SENSOR_COLOR[t]
        s[f"zone_fill.{t}"] = color(key, 0.16)
        s[f"zone_fill_selected.{t}"] = color(key, 0.28)
        s[f"zone_edge.{t}"] = color(key, 0.85)
        s[f"zone_fill_faint.{t}"] = color(key, 0.06)        # a zone that is not the selected one (user 2026-12-23, A4)
        s[f"zone_edge_faint.{t}"] = color(key, 0.30)
    s["sensor.ultrasonic"] = color(SENSOR_COLOR["ultrasonic"])
    s["marker_empty.ultrasonic"] = color(SENSOR_COLOR["ultrasonic"], 0.85)
    s["click_disc.ultrasonic"] = color(SENSOR_COLOR["ultrasonic"], 0.02)
    s.update({
        "selected": color("accent"),
        "warning": color("status.warning"),
        "blind": color(BLIND_COLOR),                                # the triangle on a blind mount's marker
        "error": color("status.error"),
        "ok": color("status.ok"),
        "grid_minor": rgba("#FFFFFF", 0.10),
        "grid_major": rgba("#FFFFFF", 0.22),
        "grid_label": color("text.secondary"),
        "grid_label_back": color("bg.overlay"),          # section 3: the backing of the grid's labels (as the guides')
        "label": color("text.primary"),
        "label_muted": color("text.muted"),
        "range_ring.lidar": color(SENSOR_COLOR["lidar"], 0.55),     # the profile range_m ring (top view, dashed)
        "zone_ring.lidar": color(SENSOR_COLOR["lidar"], 0.70),      # range rings of the selected lidar (top view)
        "points_flat": color(SENSOR_COLOR["lidar"], 1.0),           # lidar points when range_m is UNKNOWN (no ramp)
    })
    return s


SCENE: Dict[str, int] = _scene()

# ------------------------------------------------------------------------------------------------ distance ramp
# Lidar points coloured by distance. User request 2026-12-24 (picture 58: "all points look the same purple"): a
# multi-colour scale instead of the one-hue lilac ramp of design doc 3.5. Five stops in the viridis order (violet,
# blue, teal, green, lime), linear in sRGB between them. The order stays readable without colour vision: the
# luminance rises at every step (near = darkest, far = lightest). Every colour is at least 3:1 on bg.window (the
# darkest, the near violet, is about 5:1) and at least 30 deg in hue from status.warning (yellow) and status.error
# (red), so no point looks like a warning or an error. 0 = the sensor, 1 = the top of the scale
# (core/view3d.scan_scale_m: this scan's 98th percentile distance); farther points keep the last colour. One
# function (distance_rgb) feeds the 3D points (distance_lut), the top-down picture and the legend ramp.
# Checked by tests/unit/test_ui_view3d.py.
RAMP = {"stops": ("#8C6CFF", "#4A8CFF", "#1FB5C0", "#55CC70", "#BEEA5A"), "steps": 64}


def distance_rgb(u: float) -> Tuple[int, int, int]:
    """The distance colour (0-255 sRGB) at `u` (clamped to 0..1): linear between the RAMP stops."""
    u = max(0.0, min(1.0, float(u)))
    stops = [hex_rgb(h) for h in RAMP["stops"]]
    n = len(stops) - 1
    i = min(n - 1, int(u * n))
    f = u * n - i
    a, b = stops[i], stops[i + 1]
    return tuple(int(round(a[k] + (b[k] - a[k]) * f)) for k in range(3))


def distance_lut(steps: Optional[int] = None, alpha: float = 1.0) -> Tuple[int, ...]:
    """`steps` packed colours (0xAABBGGRR) from near to far, for omni.ui.scene points."""
    n = int(steps or RAMP["steps"])
    out = []
    for i in range(n):
        r, g, b = distance_rgb(i / (n - 1) if n > 1 else 0.0)
        out.append(rgba(f"#{r:02X}{g:02X}{b:02X}", alpha))
    return tuple(out)


# ------------------------------------------------------------------------------------------------ the Drive map
# UI pass 2026-12-25 (3.3): "Map: selected route orange, other routes warm grey, driven path cream, start green, end
# red", on the background colour. core/drive_core.render_map (not part of the UI pass) draws the map with these fixed
# RGB values; the Drive screen recolours its picture pixel for pixel (PIL draws without anti-aliasing, so every pixel
# has one of them; tests/unit/test_ui_theme.py renders a map and checks that no other colour is left).
MAP_RECOLOR: Dict[Tuple[int, int, int], str] = {
    (24, 26, 29): "bg.window",               # background
    (62, 66, 74): "border.strong",           # lane bounds
    (90, 110, 140): "text.disabled",         # the other routes: warm grey
    (120, 170, 255): "brand.orange",         # the selected route
    (80, 200, 120): "status.ok",             # start
    (235, 87, 87): "status.error",           # end
    (242, 190, 60): "brand.cream",           # the driven path
    (255, 255, 255): "text.primary",         # the car
    (0, 0, 0): "bg.window",                  # the car's outline
}


def recolor_map(rgb):
    """The map picture of core/drive_core.render_map in the theme's map colours (MAP_RECOLOR); any other pixel is
    kept. Called only when the map is drawn (the Drive screen without a run), never per frame."""
    import numpy as np
    a = np.asarray(rgb)
    if a.ndim != 3 or a.shape[2] < 3:
        return a
    out = a.copy()
    packed = (a[..., 0].astype(np.int32) << 16) | (a[..., 1].astype(np.int32) << 8) | a[..., 2].astype(np.int32)
    for (r, g, b), tok in MAP_RECOLOR.items():
        hit = packed == ((r << 16) | (g << 8) | b)
        out[hit, 0], out[hit, 1], out[hit, 2] = hex_rgb(COLORS[tok][0])
    return out

# ------------------------------------------------------------------------------------------------ omni.ui style
_ALIGN = "__align__"                         # marker: an alignment name, turned into ui.Alignment by style()
_DIR = "__direction__"                       # marker: a direction name, turned into ui.Direction by style()


def _font(token: str) -> dict:
    px, w = TYPE[token]
    return {"font_size": px, "font": f"{FONT_DIR_TOKEN}/{FONTS[w]}"}


def _label(token: str, col: str, align: Optional[str] = None) -> dict:
    d = dict(_font(token), color=color(col))
    if align:
        d["alignment"] = (_ALIGN, align)
    return d


def _button(bg: str, bg_hover: str, bg_pressed: str, border: str = "border.hairline", radius: str = "control",
            selected: Optional[Tuple[str, str]] = None) -> Dict[str, dict]:
    """Every state of one button kind. Kit's own default style has state selectors (``Button:checked`` is #616D6F,
    the open Sensor button of the brand pictures) that win over a name without a state, so each kind sets every state
    itself: hovered, pressed, disabled, checked and selected (`selected`: (fill, outline) of the checked / selected
    look; default: the kind's own look). A kind without an outline keeps none when disabled (undo / redo without a
    frame, UI pass 3.4)."""
    framed = border != "bg.transparent"
    sel_bg, sel_border = selected or (bg, border)
    return {
        "": {"background_color": color(bg), "border_color": color(border), "border_width": BORDER["hairline"],
             "border_radius": RADIUS[radius], "padding": SPACE["s1"], "margin": 0},
        ":hovered": {"background_color": color(*bg_hover) if isinstance(bg_hover, tuple) else color(bg_hover),
                     "border_color": color(border)},
        ":pressed": {"background_color": color(bg_pressed), "border_color": color(border)},
        ":disabled": {"background_color": color("bg.transparent"),
                      "border_color": color("border.hairline" if framed else "bg.transparent")},
        ":checked": {"background_color": color(sel_bg), "border_color": color(sel_border)},
        ":selected": {"background_color": color(sel_bg), "border_color": color(sel_border)},
    }


def _build() -> Dict[str, dict]:
    st: Dict[str, dict] = {}

    def put(sel, **kw):
        st.setdefault(sel, {}).update(kw)

    # ---- surfaces (Rectangle names)
    shadow = lambda k: {"shadow_color": color(SHADOW[k]["color"]), "shadow_thickness": SHADOW[k]["thickness"],   # noqa: E731
                        "shadow_offset_x": SHADOW[k]["offset"][0], "shadow_offset_y": SHADOW[k]["offset"][1]}
    # the window itself (Kit's window background, #454545 in the brand pictures): the Studio's windows carry this
    # style on their frame (omni.ui tests/test_window.py WINDOW_STYLE pattern); no frame line, no corner
    put("Window", background_color=color("bg.window"), border_color=color("bg.transparent"), border_width=0,
        border_radius=0)
    put("Rectangle::window", background_color=color("bg.window"))
    put("Rectangle::panel", background_color=color("bg.panel"), border_color=color("border.hairline"),
        border_width=BORDER["hairline"], border_radius=RADIUS["panel"])
    # the side and bottom panels of the layout (ui/layout.py): flush against each other and the window edge, no
    # corner, no frame; the 1 px lines between them are Rectangle::divider (UI pass 3.4)
    put("Rectangle::layout_panel", background_color=color("bg.panel"), border_width=0, border_radius=0)
    put("Rectangle::card", background_color=color("bg.card"), border_color=color("border.hairline"),
        border_width=BORDER["hairline"], border_radius=RADIUS["card"])
    put("Rectangle::card:selected", border_color=color("border.focus"))         # the chosen / highlighted option
    put("Rectangle::popup", background_color=color("bg.card"), border_color=color("border.strong"),
        border_width=BORDER["hairline"], border_radius=RADIUS["card"], **shadow("popup"))
    # a widget over the 3D picture (the view bar, the guides' label, the scale bar, the RTX inset, the side view):
    # solid, the panel colour (UI pass 3.3: not see-through), flat
    put("Rectangle::overlay", background_color=color("bg.overlay"), border_color=color("border.hairline"),
        border_width=BORDER["hairline"], border_radius=RADIUS["panel"])
    put("Rectangle::divider", background_color=color("border.hairline"))
    put("Rectangle::row", background_color=color("bg.transparent"), border_radius=RADIUS["control"])
    put("Rectangle::row:hovered", background_color=color("bg.hover_soft"))       # any text colour can be in a row
    put("Rectangle::row:pressed", background_color=color("bg.pressed"))
    put("Rectangle::row:selected", background_color=color("bg.selected"))
    # hover of a row drawn as Rectangle + InvisibleButton (the button on top takes the mouse, so the Rectangle's own
    # :hovered may not fire): the screen swaps the rectangle's name to "row_hover" from the button's hover callback
    put("Rectangle::row_hover", background_color=color("bg.hover_soft"), border_radius=RADIUS["control"])
    # a picker row that cannot be chosen (the two greyed-out entries): no fill, a hairline frame, no hover or
    # pressed state (it is not a button and has no state selectors)
    put("Rectangle::row_greyed", background_color=color("bg.transparent"), border_color=color("border.hairline"),
        border_width=BORDER["hairline"], border_radius=RADIUS["control"])
    put("Rectangle::selection_bar", background_color=color("brand.orange"))
    put("Rectangle::tab_underline", background_color=color("bg.transparent"))
    put("Rectangle::tab_underline:selected", background_color=color("brand.orange"))
    put("Rectangle::focus_ring", background_color=color("bg.transparent"), border_color=color("border.focus"),
        border_width=BORDER["focus"], border_radius=RADIUS["control"])
    for kind, col in (("ok", "status.ok"), ("warning", "status.warning"), ("error", "status.error")):
        put(f"Rectangle::status_dot_{kind}", background_color=color(col), border_radius=4)
        put(f"Rectangle::warn_box_{kind}", background_color=color(col, 0.08), border_color=color(col, 0.70),
            border_width=BORDER["hairline"], border_radius=RADIUS["card"])
    for t in SENSOR_TYPES + ("ultrasonic",):
        put(f"Rectangle::sensor_{t}", background_color=sensor_color(t), border_radius=RADIUS["chip"])
        put(f"Rectangle::sensor_{t}_empty", background_color=color("bg.transparent"), border_color=sensor_color(t),
            border_width=BORDER["hairline"] + 0.5, border_radius=RADIUS["chip"])
    # 3D-view widgets (ui/overlay_widgets.py): the minimap card, the car outline on it, its mount dots (Circle names)
    put("Rectangle::minimap", background_color=color("bg.overlay"), border_color=color("border.strong"),
        border_width=BORDER["hairline"], border_radius=RADIUS["card"])
    put("Rectangle::minimap_car", background_color=color("bg.hover"), border_color=color("border.strong"),
        border_width=BORDER["hairline"], border_radius=RADIUS["panel"])
    for t in SENSOR_TYPES + ("ultrasonic",):
        put(f"Circle::sensor_{t}", background_color=sensor_color(t), border_width=0)
        put(f"Circle::sensor_{t}_dim", background_color=sensor_color(t, 0.40), border_width=0)
        put(f"Circle::sensor_{t}_selected", background_color=sensor_color(t), border_color=color("accent"),
            border_width=BORDER["selection_bar"])
    # the other screens (ui/vehicle_screen.py ... ui/recordings_screen.py): banners over a run picture, an image
    # well (live view, player), the timeline's marker swatches. Built from the tokens above; no new colour.
    put("Rectangle::banner", background_color=color("bg.card"), border_color=color("border.strong"),
        border_width=BORDER["hairline"], border_radius=RADIUS["card"])
    put("Rectangle::banner_warning", background_color=color("status.warning", 0.16),
        border_color=color("status.warning", 0.70), border_width=BORDER["hairline"], border_radius=RADIUS["card"])
    put("Rectangle::well", background_color=color("bg.window"), border_color=color("border.hairline"),
        border_width=BORDER["hairline"], border_radius=RADIUS["card"])
    put("Rectangle::well:selected", border_color=color("border.focus"))          # a live view that is running
    for k, hex_ in MARKER_COLOR.items():
        put(f"Rectangle::marker_{k}", background_color=rgba(hex_, 1.0), border_radius=RADIUS["chip"])
    # honesty chips: a coloured border with the full text (never only an icon)
    chips = {"estimate": "status.warning", "not_confirmed": "status.warning", "refused": "status.error",
             "no_sensor_data": "status.warning", BLIND_CHIP: BLIND_COLOR, "approximation": "status.warning",
             "unknown": "text.secondary", "info": "text.secondary", "example": "text.secondary",
             "read_only": "text.secondary", "unsaved": "status.warning", "ok": "status.ok", "error": "status.error",
             "warning": "status.warning"}
    for k, col in chips.items():
        put(f"Rectangle::chip_{k}", background_color=color(col, 0.10), border_color=color(col, 0.80),
            border_width=BORDER["hairline"], border_radius=RADIUS["chip"])
        put(f"Label::chip_{k}", **_label("caption", col))
    # splitter (draggable ui.Placer handle; style_type_name_override="Splitter")
    put("Splitter", background_color=color("bg.window"), margin_width=0)   # solid: the 3D view never shows (B fix 3)
    put("Splitter:hovered", background_color=color("border.strong"))
    put("Splitter:pressed", background_color=color("accent"))

    # ---- text (Label names)
    for name, tok, col, al in (("title", "title", "text.primary", None), ("heading", "heading", "text.primary", None),
                               ("body", "body", "text.primary", None), ("label", "label", "text.secondary", None),
                               ("caption", "caption", "text.secondary", None), ("muted", "caption", "text.muted", None),
                               ("secondary", "body", "text.secondary", None),
                               ("value", "value", "text.primary", "RIGHT_CENTER"),
                               ("value_left", "value", "text.primary", None),
                               ("number", "body", "text.primary", "RIGHT_CENTER"),
                               # a "Coming in v0.3.0" row's rate in the Sensors table (UI pass step D, 3.8)
                               ("number_greyed", "body", "text.disabled", "RIGHT_CENTER"),
                               ("display", "display", "text.primary", "RIGHT_CENTER"),
                               ("unit", "caption", "text.secondary", "LEFT_CENTER"),
                               ("column", "caption", "text.secondary", None),
                               ("column_right", "caption", "text.secondary", "RIGHT_CENTER"),
                               ("warning", "body", "status.warning", None), ("error", "body", "status.error", None),
                               ("ok", "body", "status.ok", None), ("on_fill", "label", "text.on_fill", None),
                               ("blind", "body", BLIND_COLOR, None),          # the word BLIND in a table
                               # the picker's two greyed-out entries (not selectable): unavailable, as Label:disabled
                               ("greyed", "body", "text.disabled", None), ("greyed_text", "caption", "text.disabled", None),
                               # a CollapsableFrame header drawn by widgets.frame_header (an elided title; 2026-12-22,
                               # step 2): the frame's own header tone, CollapsableFrame / CollapsableFrame::warning
                               ("frame_title", "label", "text.primary", None),
                               ("frame_title_warning", "label", "status.warning", None)):
        put(f"Label::{name}", **_label(tok, col, al))
    for t in SENSOR_TYPES + ("ultrasonic",):
        put(f"Label::sensor_{t}", **_label("label", SENSOR_COLOR[t]))
    put("Label", **_label("body", "text.primary"))                       # a Label without a name: body text
    put("Label:disabled", color=color("text.disabled"))
    # a tooltip: the small size in the theme's font (without a font Kit draws Isaac's OpenSans, whose capital is only
    # 0.524 of the font_size: 8.4 px at 16)
    put("Tooltip", background_color=color("bg.card"), border_color=color("border.strong"), border_width=1,
        border_radius=RADIUS["card"], color=color("text.primary"), padding=SPACE["s2"], **_font("caption"))

    # ---- buttons. Kind: (fill, hover, pressed, outline, text). UI pass 2026-12-25 (3.3): controls #30302D with the
    # #4B4A44 outline, mouse over #3B3B37; frameless kinds (ghost, tool, tab, step, row) have no outline in any state.
    # Checked / selected (the active screen, a chosen option, a switched-on tool): the selected fill and signal-white
    # text; an open picker: the mouse-over fill (not Kit's #616D6F). Unavailable: no fill, the unavailable text.
    # Fix round 2026-12-25 (the user's decision B): the mouse-over fill of a kind without a fill of its own is #30302D
    # (bg.hover_soft: red, violet and unavailable text stay readable on it); a kind filled #30302D keeps #3B3B37
    # (bg.hover) under the mouse, so that it still reacts. HOVER_PAIRS below lists every text colour on its fill.
    kinds = BUTTON_KINDS
    chosen = {"tool": ("bg.selected", "bg.transparent"), "tab": ("bg.selected", "bg.transparent"),
              "step": ("bg.selected", "bg.transparent"), "row": ("bg.selected", "bg.transparent"),
              "ghost": ("bg.selected", "bg.transparent"), "segment": ("bg.selected", "border.strong"),
              "choice": ("bg.selected", "bg.transparent"),
              "secondary": ("bg.hover", "border.strong"), "picker": ("bg.hover", "border.strong")}
    for k, (bg, hov, pr, border, txt) in kinds.items():
        for suffix, d in _button(bg, hov, pr, border, selected=chosen.get(k)).items():
            put(f"Button::{k}{suffix}", **d)
        on = txt if k in ("primary", "danger", "warning") else ("text.primary" if k in ("secondary", "picker") else "accent")
        put(f"Button.Label::{k}", **_label("label", txt))
        put(f"Button.Label::{k}:disabled", color=color("text.disabled"))
        put(f"Button.Image::{k}", color=color(txt))
        put(f"Button.Image::{k}:hovered", color=color("text.primary" if k != "primary" else "text.on_fill"))
        put(f"Button.Image::{k}:disabled", color=color("text.disabled"))
        for state in ("selected", "checked"):
            put(f"Button.Label::{k}:{state}", color=color(on))
            put(f"Button.Image::{k}:{state}", color=color(on))
    # the sensor picker of a name too long for the normal size even at the page's full width (ui/sensor_settings
    # _picker_button; UI pass step B): the picker's look, its text at the small size
    for part in ("Button", "Button.Label", "Button.Image"):
        for suffix in BUTTON_STATES:
            if f"{part}::picker{suffix}" in st:
                put(f"{part}::{PICKER_SMALL}{suffix}", **st[f"{part}::picker{suffix}"])
    put(f"Button.Label::{PICKER_SMALL}", font_size=TYPE["caption"][0])
    # UI pass step C (3.6), reworked after the lead's text check of 83dbeb5 (every word once, no transparent copy): a
    # button with an icon draws it as its own image LEFT of its text: Kit's Button style key stack_direction (as
    # omni.kit.browser.core's SearchBar.Button; omni.kit.window.inspector lists it among the Button properties). It
    # changes only a button that has an image; the image has the colour of the kind's text (the kinds above). The
    # Sensor dropdown: its text left (Button.Label alignment) and its arrow as its own image on the RIGHT (right to
    # left). Kit's rendering of stack_direction is confirmed only by the lead's pictures.
    # The image is given a width only (its height is the button's, as the top bar's steps on the other axis), and
    # it is centred there: on the text's line (the lead's pictures of d2a21e1: at 16 px high the icons sat at the top).
    # (ghost: the side view header's drawn triangle left of "Side view", UI pass step D, 3.1 b)
    for k in ("primary", "secondary", "danger", "ghost"):
        put(f"Button::{k}", stack_direction=(_DIR, "LEFT_TO_RIGHT"))
        put(f"Button.Image::{k}", alignment=(_ALIGN, "CENTER"))
    # the dropdown's text and arrow: the button's 4 px padding. The margin_width below was meant to add 4 px (the lead's
    # pictures of d2a21e1: the name started about 3 px from the left border), but in the lead's pictures of cd30492 it
    # had no effect: the text still starts 4 px inside the outline. The lead accepts the 4 px; a larger padding was not
    # tried, because it may change the 32 px height, which cannot be checked without Kit.
    for k in ("picker", PICKER_SMALL):
        put(f"Button::{k}", stack_direction=(_DIR, "RIGHT_TO_LEFT"))
        put(f"Button.Label::{k}", alignment=(_ALIGN, "LEFT_CENTER"), margin_width=SPACE["s1"])
        put(f"Button.Image::{k}", color=color("text.secondary"), alignment=(_ALIGN, "CENTER"), margin_width=SPACE["s1"])
    # the joined pick-one rows (widgets.choice_row): 2 px inside each segment's (invisible) 1 px frame, not 4, so the
    # three car places are one row in the Coverage panel at 1600x900 too (UI pass step D, the lead's (d)); every joined
    # row alike, the text size unchanged. Its rows give it its height, so only the width changes (fit.choice_px)
    put("Button::choice", padding=SPACE["s0"])
    # the player's step buttons (UI pass step C7, 3.1 b): a drawn arrow (widgets.arrow_face) over the button, whose own
    # "<" / ">" is kept, once, drawn transparent (style name face("secondary"); the kind's look otherwise)
    for part in ("Button", "Button.Label"):
        for suffix in BUTTON_STATES:
            if f"{part}::secondary{suffix}" in st:
                put(f"{part}::{face('secondary')}{suffix}", **st[f"{part}::secondary{suffix}"])
    for suffix in BUTTON_STATES:
        put(f"Button.Label::{face('secondary')}{suffix}", color=color("bg.transparent"))
    put(f"Triangle::{face('secondary')}_arrow", background_color=color("text.primary"))
    # a drawn radio button (UI pass step C, 3.1 b; widgets.radio): an outline circle; chosen: orange, with a dot
    put("Circle::radio", background_color=color("bg.transparent"), border_color=color("border.strong"),
        border_width=BORDER["focus"])
    put("Circle::radio_on", background_color=color("bg.transparent"), border_color=color("brand.orange"),
        border_width=BORDER["focus"])
    put("Circle::radio_dot", background_color=color("brand.orange"), border_width=0)
    # the Recordings scrub slider (UI pass step D, 3.1 f: no time inside the slider): its number is not drawn (Kit's
    # Slider "color" is its text colour); the time is shown beside it (ui/recordings_screen.player)
    put("Slider::scrub", color=color("bg.transparent"))
    # (fix round 2026-12-25, the user's decision B: a danger button's red text sits on #30302D under the mouse, as
    # BUTTON_KINDS says; before: the red at 12 % here)
    # the joined row of a pick-one choice (UI pass step C, 3.6): one outline around its options; the orange line
    # under the chosen option (orange: what is selected)
    put("Rectangle::choice_row", background_color=color("bg.transparent"), border_color=color("border.strong"),
        border_width=BORDER["hairline"], border_radius=RADIUS["control"])
    put("Rectangle::choice_line", background_color=color("bg.transparent"))
    put("Rectangle::choice_line:selected", background_color=color("brand.orange"))
    put("Button::primary:disabled", background_color=color("bg.card"), border_color=color("bg.card"))
    # the screens in the header (UI pass 3.4): omni.ui stacks a button's image above its text; top_bar._step gives the
    # image no width, so it spans the button and the icon is centred above number and name; the pair sits in the
    # middle of the header's height (8 px above and below, the text centred in the rest)
    put("Button::step", padding_height=SPACE["s2"])
    put("Button.Image::step", alignment=(_ALIGN, "CENTER"))
    put("Button.Label::step", alignment=(_ALIGN, "CENTER"))

    # ---- icons: Image::icon_<name> and icon buttons Button::icon_<name> (tool look, the image from the theme). No
    # frame in any state; an icon that cannot be used is dim (undo / redo, UI pass 3.4).
    for n in ICON_NAMES:
        tint = color(_ICON_TINT.get(n, "text.secondary"))
        put(f"Image::icon_{n}", image_url=icon(n), color=tint)
        put(f"Image::icon_{n}:disabled", color=color("text.disabled"))
        for suffix, d in _button("bg.transparent", "bg.hover_soft", "bg.pressed", "bg.transparent",
                                 selected=("bg.selected", "bg.transparent")).items():
            put(f"Button::icon_{n}{suffix}", **d)
        put(f"Button.Image::icon_{n}", image_url=icon(n), color=tint)
        put(f"Button.Image::icon_{n}:hovered", color=color("text.primary") if n not in _ICON_TINT else tint)
        put(f"Button.Image::icon_{n}:selected", color=color("accent"))
        put(f"Button.Image::icon_{n}:checked", color=color("accent"))
        put(f"Button.Image::icon_{n}:disabled", color=color("text.disabled"))
        put(f"Button.Label::icon_{n}", **_label("label", "text.secondary"))
        put(f"Button.Label::icon_{n}:disabled", color=color("text.disabled"))

    # ---- fields, checkboxes, containers
    # a field: the control fill with the field outline (UI pass 3.3); mouse over: the mouse-over fill
    field = dict(background_color=color("bg.control"), border_color=color("border.strong"), border_width=1,
                 border_radius=RADIUS["control"], color=color("text.primary"), padding=SPACE["s1"], **_font("body"))
    for n in ("", "::search", "::number", "::text"):
        put(f"Field{n}", **field)
        put(f"Field{n}:hovered", background_color=color("bg.hover"), border_color=color("border.strong"))
        put(f"Field{n}:pressed", border_color=color("border.focus"))
        put(f"Field{n}:disabled", color=color("text.disabled"), background_color=color("bg.transparent"),
            border_color=color("border.hairline"))
    put("Field::number", alignment=(_ALIGN, "RIGHT_CENTER"), **_font("value"))
    put("Field::invalid", **dict(field, border_color=color("status.error")))
    # C5 (user 2026-12-23): the box was bg.card on the dark view bar and so invisible (shot 15); a visible fill
    put("CheckBox", background_color=color("border.strong"), color=color("text.primary"), border_radius=RADIUS["chip"],
        font_size=TYPE["body"][0])
    put("CheckBox:hovered", background_color=color("bg.hover"))
    # UI pass step C (3.6): a ticked box is orange with a dark tick (orange: what is chosen). Should omni.ui give a
    # ticked box under the mouse its hovered look instead, the tick stays light on the mouse-over fill (readable).
    put("CheckBox:checked", background_color=color("button.primary"), color=color("text.on_fill"))
    put("ScrollingFrame", background_color=color("bg.transparent"), secondary_color=color("border.strong"))
    put("CollapsableFrame", background_color=color("bg.card"), secondary_color=color("bg.card"),
        border_radius=RADIUS["card"], border_color=color("border.hairline"), border_width=1, color=color("text.primary"),
        **_font("label"))
    put("CollapsableFrame:hovered", secondary_color=color("bg.hover"))
    put("CollapsableFrame::warning", color=color("status.warning"))              # the Examples group title
    put("Triangle::frame_header", background_color=color("text.secondary"))     # widgets.frame_header's disclosure mark
    put("TreeView", background_color=color("bg.transparent"), background_selected_color=color("bg.selected"),
        secondary_color=color("border.hairline"))
    put("TreeView:selected", background_color=color("bg.selected"))
    put("TreeView.Item", color=color("text.primary"), **_font("body"))
    put("TreeView.Item:selected", color=color("accent"))
    put("TreeView.Header", background_color=color("bg.panel"), color=color("text.secondary"), **_font("caption"))
    put("TreeView.Header::sorted", color=color("accent"))
    # Slider (Recordings scrub) and ProgressBar (route progress, turntable). The style keys are omni.ui's
    # (background_color, color, secondary_color); how they look is NOT CONFIRMED until a Kit run. The scrub's handle
    # marks the chosen time (orange: what is selected); a progress bar is neither the main button nor a selection, so
    # it is neutral (UI pass 3.3): the outline grey on the background colour, its number in the text colour.
    put("Slider", background_color=color("bg.control"), secondary_color=color("brand.orange"), color=color("text.primary"),
        border_color=color("border.hairline"), border_width=BORDER["hairline"], border_radius=RADIUS["control"],
        **_font("body"))
    put("Slider:hovered", border_color=color("border.strong"))
    put("ProgressBar", background_color=color("bg.window"), color=color("border.strong"),
        secondary_color=color("text.primary"), border_color=color("border.hairline"), border_width=BORDER["hairline"],
        border_radius=RADIUS["control"], **_font("caption"))
    # the main button whose drawn arrow is its image right of its words (3.1 b: Rig "Drive with this rig", no typed
    # ">"): the primary look in every state (copied last), right to left
    for part in ("Button", "Button.Label", "Button.Image"):
        for suffix in BUTTON_STATES:
            if f"{part}::primary{suffix}" in st:
                put(f"{part}::{PRIMARY_NEXT}{suffix}", **st[f"{part}::primary{suffix}"])
    put(f"Button::{PRIMARY_NEXT}", stack_direction=(_DIR, "RIGHT_TO_LEFT"))
    _unavailable_twins(st, list(kinds) + [PRIMARY_NEXT] + [f"icon_{n}" for n in ICON_NAMES])
    return st


# ---- a button that cannot be used (UI pass 2026-12-25, step B; the lead's decision 1 on the step A open items): right
# after it is built, dim_if_unavailable gives it the name kind(k, False) = "<k>_unavailable", whose every state is the
# kind's :disabled look (no fill for the frameless kinds, the unavailable text and icon colour). So the mouse-over
# fill (#3B3B37) never comes under the unavailable text, whichever state omni.ui gives a disabled widget under the
# mouse (not documented; no Kit run). What the button does is unchanged: the screen builds it exactly as before
# (same text, kind, enabled condition and action); only its style name follows its own `enabled`.
UNAVAILABLE = "_unavailable"
BUTTON_STATES = ("", ":hovered", ":pressed", ":disabled", ":checked", ":selected")
PICKER_SMALL = "picker_small"            # the sensor picker at the small text size (ui/sensor_settings._picker_button)
PRIMARY_NEXT = "primary_next"            # the main button with its arrow right of its words (ui/rig_screen.buttons)
# a "Coming in v0.3.0" row of the Sensors table (UI pass step D, 3.8: dimmer): its texts and its rate (ui/mount_table)
DIM_TEXT = "greyed_text"
DIM_NUMBER = "number_greyed"
FACE = "_face"


def face(kind: str) -> str:
    """The style name of a `kind` button whose face is drawn over it (its own text transparent, the kind's look): the
    player's step buttons (widgets.arrow_face)."""
    return f"{kind}{FACE}"


def kind(name: str, enabled=True) -> str:
    """The style name of a button of kind `name` (a key of the button kinds, or ``icon_<icon>``): `name` when the
    button can be used, ``name + UNAVAILABLE`` when it cannot (`enabled` false)."""
    return name if enabled else f"{name}{UNAVAILABLE}"


def as_kind(button, name: str):
    """Give a built button another kind's look (UI pass step C, 3.6: at most one orange button per panel), for a button
    whose call must stay as it is (a planted-loss test pins its source text); returns the button. Called once,
    before dim_if_unavailable."""
    button.name = name
    return button


def dim_if_unavailable(button):
    """A button that cannot be used (``button.enabled`` false) gets its kind's unavailable twin as its style name;
    returns the button. Called once, right after the button is built (nothing redraws more often)."""
    name = str(button.name or "")
    if not button.enabled and name and not name.endswith(UNAVAILABLE):
        button.name = kind(name, False)
    return button


def _unavailable_twins(st: Dict[str, dict], names) -> None:
    for k in names:
        for part in ("Button", "Button.Label", "Button.Image"):
            look = dict(st.get(f"{part}::{k}", {}), **st.get(f"{part}::{k}:disabled", {}))
            for suffix in BUTTON_STATES:
                st[f"{part}::{k}{UNAVAILABLE}{suffix}"] = dict(look)


# The dotted style names ("calibration.<role>", ...) that the classic builders of the calibration room gave their widgets
# (feature/v020-all-sensors, merged 2026-12-22), and that core/calibration_core.py still gives its lines
# (LIDAR_STYLES; the result table's line kinds; calibration_core.STATE_KIND as "calibration.state.<kind>"). The table
# says which tone and size each name means; the redesigned calibration screen (ui/calibration_screen.py) draws them with
# the theme's own dot-free names through `plain_name` below. Since the classic UI was removed (audit item 17,
# 2026-12-27) no widget has a dotted name: the selectors the theme made for them and the names of the other classic
# builders (drive, recordings, inspector, picker; their buttons and containers) are gone.
EXTERNAL_LABELS = {
    # name: (type token, colour token)
    "calibration.title": ("title", "text.primary"),
    "calibration.heading": ("heading", "text.primary"),
    "calibration.body": ("body", "text.primary"),
    "calibration.value": ("value", "text.primary"),
    "calibration.muted": ("caption", "text.muted"),
    "calibration.note": ("body", "text.secondary"),
    "calibration.status": ("label", "text.primary"),
    "calibration.warn": ("body", "status.warning"),
    "calibration.refused": ("body", "status.error"),
    "calibration.lidar.available": ("body", "status.ok"),
    "calibration.lidar.unavailable": ("body", "status.warning"),
    "calibration.lidar.disabled": ("caption", "text.muted"),
    "calibration.state.pass": ("label", "status.ok"),
    "calibration.state.fail": ("label", "status.error"),
    "calibration.state.not_judged": ("label", "status.warning"),
    "calibration.state.rehearsal": ("label", "status.warning"),
    "calibration.state.stopped": ("label", "status.warning"),
    "calibration.state.reported": ("label", "text.secondary"),
    "calibration.state.other": ("label", "text.secondary"),
    "calibration.table.header": ("caption", "text.secondary"),
    "calibration.table.cell": ("body", "text.primary"),
}
# `plain_name` gives the dot-free theme name with the same colour token (so a warning stays a warning) and, for
# text.primary, the same type token.
_PLAIN_BY_COLOUR = {"status.ok": "ok", "status.warning": "warning", "status.error": "error", "text.muted": "muted",
                    "text.secondary": "secondary", "text.disabled": "greyed"}
_PLAIN_BY_TYPE = {"title": "title", "heading": "heading", "value": "value_left"}   # text.primary names; else "body"


def plain_name(external: str) -> str:
    """The dot-free theme Label name for a dotted name of EXTERNAL_LABELS ("calibration.refused" -> "error",
    "calibration.state.pass" -> "ok", "calibration.muted" -> "muted"); an unknown name -> "body"."""
    tok, col = EXTERNAL_LABELS.get(external, ("body", "text.primary"))
    return _PLAIN_BY_COLOUR.get(col) or _PLAIN_BY_TYPE.get(tok, "body")


_STYLE_RAW = _build()


def _resolve(raw: Dict[str, dict], alignment, direction=None) -> Dict[str, dict]:
    out = {}
    for sel, props in raw.items():
        d = {}
        for k, v in props.items():
            if isinstance(v, tuple) and len(v) == 2 and v[0] == _ALIGN:
                if alignment is None:
                    d[k] = v[1]                                 # offline: the alignment name
                else:
                    d[k] = getattr(alignment, v[1])
            elif isinstance(v, tuple) and len(v) == 2 and v[0] == _DIR:
                d[k] = v[1] if direction is None else getattr(direction, v[1])   # offline: the direction name
            else:
                d[k] = v
        out[sel] = d
    return out


#: The style with alignment names as strings (offline view of the theme; tests and docs read it).
STYLE: Dict[str, dict] = _resolve(_STYLE_RAW, None)


def style() -> Dict[str, dict]:
    """The omni.ui style to put on a Studio window frame: ``window.frame.style = theme.style()``. Never set it as
    Kit's global default style (that would restyle Kit's own windows)."""
    import omni.ui as ui                                        # Kit only
    return _resolve(_STYLE_RAW, ui.Alignment, ui.Direction)


def selectors() -> Tuple[str, ...]:
    return tuple(STYLE)
