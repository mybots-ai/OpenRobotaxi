"""Coverage side view (owner review 2026-11-22): vertical coverage in the car's longitudinal plane and the near-field
ground blind zones ahead of and behind the car. Pure (numpy + PIL); geometry from mybots_runtime.coverage.

Blind zone = the distance from the bumper to the first ground cell (height 0) seen by any sensor of the scope, on the
car's centre line (|y| <= 0.3 m) - taken from the coverage grid, so body occlusion and the real elevation window count.
"""
from __future__ import annotations

import functools
import math
from typing import Dict, List, Optional, Sequence

import numpy as np

from mybots_runtime import coverage as cov
from mybots_runtime import frames as fr

# the default sensor-type colours of `render` when no `colors` are given (offline checks and tests; the side view of the
# app passes the theme's fixed sensor-type colours, ui/theme.py SENSOR_COLOR)
COL = dict(camera=(77, 157, 255), lidar=(72, 199, 116), radar=(242, 153, 60))
FILL_RAYS = 90                    # rays per sensor and direction across its elevation window (drawing only)
CLEARANCE_M = 0.15                # the body boxes start this high, as mybots_runtime.coverage.body_boxes' default
# UI pass step D (the user's 3.5: no text smaller than the UI's small text, also in this drawing; the lead's order,
# item 3). The labels are drawn in Kit's own font (NVIDIASans Regular, ui/theme.FONTS["Rg"]), found in Kit's fonts
# folder at run time, with an em of LABEL_PX. Without Kit or the file they use Pillow's default font, as before. The
# side view draws the picture at 900 x 250 and shows it fitted in the Coverage side view panel; at the panel's default
# height (230 px) the picture is drawn about 140-148 px high (0.56-0.59 of its size), so a 23 px em showed as about
# 13 px: Kit's font_size 16, the UI's small text (ui/theme.TEXT_PX). Before: Pillow's 10 px default font (about 6 px).
# Fix round 2026-12-25 (the review of e382959: in Developer mode at 1920 the picture is shown at about 0.47 of its size
# and its axis digits were 8 px high at the 23 px em, under the 9 px floor): the labels have a 28 px em (a digit about
# 0.737 em high: 9.7 px there, about 12 px at 1920). Until the classic UI was removed (audit item 17, 2026-12-27) the
# classic side view kept the 23 px em and this was LABEL_PX_REDESIGN.
LABEL_PX = 28
LABEL_FONT = "NVIDIASans_Rg.ttf"
BOTTOM_MIN_PX = 46                # the band under the ground line (numbers, blind bars): before, always 46 px
# UI pass step D (3.3: red only for errors and delete; the lead's 1d7dce3 note 2): the blind zone is a warning, as
# Coverage shows it (a yellow warning sign): its words and "no ground seen" in the theme's warning yellow
# (ui/theme.COLORS["status.warning"], #F2C230; a test keeps them equal), its bar the same yellow 60 % over the
# picture's background. Before: reds ((150, 60, 60) bar, (235, 140, 140) words, (235, 87, 87) "no ground seen").
BLIND_RGB = (242, 194, 48)
BLIND_BAR_RGB = tuple(int(round(0.6 * c + 0.4 * g)) for c, g in zip(BLIND_RGB, (24, 26, 29)))


@functools.lru_cache(maxsize=None)
def label_font(px: int = LABEL_PX):
    """Kit's NVIDIASans Regular at `px`, from Kit's ${fonts} folder (resolved at run time, as Kit's own About window
    does), or None when Kit or the file is not there: then Pillow's default font, as before (unit tests)."""
    try:
        import carb.tokens
        from PIL import ImageFont
        return ImageFont.truetype(carb.tokens.get_tokens_interface().resolve("${fonts}/" + LABEL_FONT), px)
    except Exception:                                    # noqa: BLE001  (no Kit, no token or no file: the default font)
        return None


def _text_x(d, text, x, font, width, right=False) -> float:
    """The left x of `text` starting at `x` (`right`: ending at `x`), kept inside a picture `width` px wide."""
    w = d.textlength(text, font=font)
    return max(2.0, min(float(width) - 2.0 - w, x - w if right else x))


def _body_rects(cm) -> List[tuple]:
    """The body occluders in the car's centre plane: the slices of the measured outline as (x0, x1, z0, z1), the same
    boxes the coverage grid uses (mybots_runtime.coverage.body_boxes: x0..x1, from CLEARANCE_M up to the slice top).
    A vehicle without an outline: none (the grid then uses one body box the side view does not have)."""
    return [(float(a), float(b), CLEARANCE_M, float(top)) for a, b, top in (cm.profile or [])]


def _ray_end(px, pz, dx, dz, L, rects) -> float:
    """Length of the ray (px, pz) + t (dx, dz) until the drawn length L, the ground (z = 0) or the first body slice
    it enters, whichever comes first. A ray that starts inside a slice (a sensor on the roof or in the bumper) is not
    stopped by that slice; the coverage grid starts such rays on the body surface for the same reason."""
    t = L
    if dz < 0:
        t = min(t, pz / -dz)
    for x0, x1, z0, z1 in rects:
        if x0 <= px <= x1 and z0 <= pz <= z1:
            continue
        lo, hi = 0.0, t
        for p0, d, a, b in ((px, dx, x0, x1), (pz, dz, z0, z1)):
            if abs(d) < 1e-12:
                if not a <= p0 <= b:
                    lo, hi = 1.0, 0.0
                continue
            ta, tb = sorted(((a - p0) / d, (b - p0) / d))
            lo, hi = max(lo, ta), min(hi, tb)
        if lo <= hi and lo > 1e-6:
            t = min(t, lo)
    return t


def fill_polygon(px, pz, side, el_from, el_to, L, rects, n: int = FILL_RAYS) -> List[tuple]:
    """The seen area of one sensor in the centre plane (metres, x along the car, z up): the sensor, then the end of
    each of `n` rays across its elevation window, each stopped by the drawn length, the ground or the body
    (_ray_end). Before 2026-12-23 the fill was one triangle from the sensor to the ends of its two edge rays, so the
    ground the lower beams reach beyond the first ground point was drawn unseen, and the body was ignored (shots 16
    and 52, user 2026-12-23)."""
    pts = [(px, pz)]
    for i in range(n + 1):
        el = math.radians(el_from + (el_to - el_from) * i / n)
        dx, dz = math.cos(el) * side, math.sin(el)
        t = _ray_end(px, pz, dx, dz, L, rects)
        pts.append((px + dx * t, max(0.0, pz + dz * t)))
    return pts


def ground_blind(cm, sensor_ids: Optional[Sequence[str]] = None, band_m: float = 0.3) -> Dict[str, Optional[float]]:
    """{'front': m from the front bumper to the first seen ground cell (None = none seen ahead), 'rear': ...}."""
    ids = list(sensor_ids) if sensor_ids is not None else list(cm.per_sensor)
    X, Y = np.meshgrid(cm.xs, cm.ys)
    seen = np.zeros_like(X, dtype=bool)
    for sid in ids:
        if sid in cm.per_sensor:
            seen |= cm.per_sensor[sid][0.0]
    line = np.abs(Y) <= band_m
    fx0, fx1 = cm.footprint[0], cm.footprint[1]
    out = {}
    ahead = seen & line & (X > fx1)
    out["front"] = round(float(X[ahead].min() - fx1), 2) if ahead.any() else None
    behind = seen & line & (X < fx0)
    out["rear"] = round(float(fx0 - X[behind].max()), 2) if behind.any() else None
    return out


def render(fovs, cm, size=(880, 300), x_range=(-14.0, 14.0), z_max=4.0, sensor_ids=None, colors=None, planes=None,
           label_px: int = LABEL_PX):
    """RGB image (H, W, 3) + blind dict {'all': {...}, '<sensor id>': {...}}. `colors`: sensor type -> (r, g, b); the
    side view passes the theme's fixed sensor-type colours (ui/theme.py), without `colors`: COL. `planes`: sensor id
    -> [(side, el_from, el_to)], the parts of the centre plane a camera's picture really holds (core/fov.plane_windows,
    from its pinhole or lens border): such a camera is drawn with exactly those wedges, or not at all when it holds
    none (a camera turned 125 degrees does not see along the car; Part 2 view check 2026-12-25). Without an entry
    (lidars) the sensor is drawn from its elevation window about its pitch, as before. The blind zone (its bars,
    "blind ... m", "no ground seen") is drawn in BLIND_RGB, the warning yellow (UI pass D, 3.3)."""
    palette = colors or COL
    from PIL import Image, ImageDraw
    W, H = size
    img = Image.new("RGB", size, (24, 26, 29))
    d = ImageDraw.Draw(img, "RGBA")
    font = label_font(label_px)                           # fix round 2026-12-25: a 28 px em (LABEL_PX)
    line = d.textbbox((0, 0), "Ag", font=font)[3]          # one text line: from its top to the bottom of the "g"
    _, top0, _, bot0 = d.textbbox((0, 0), "0", font=font)  # a digit's top and bottom: the blind bar's middle
    num_y = 6                                              # under the ground line: the ticks, then the metre numbers
    blind_y = max(22, num_y + line + 4)                    # then the blind bars and their words
    gy = H - max(BOTTOM_MIN_PX, blind_y + line + 2)
    k = min((W - 40) / (x_range[1] - x_range[0]), (gy - 20) / z_max)
    x0 = W / 2 - k * (x_range[0] + x_range[1]) / 2

    def P(x, z):
        return x0 + x * k, gy - z * k
    d.line([P(x_range[0], 0), P(x_range[1], 0)], fill=(120, 125, 135), width=2)
    for m in range(int(math.ceil(x_range[0])), int(x_range[1]) + 1, 2):
        d.line([P(m, 0), (P(m, 0)[0], gy + 4)], fill=(150, 156, 166))
        t = f"{m}"                                         # centred under its tick
        d.text((_text_x(d, t, P(m, 0)[0] - d.textlength(t, font=font) / 2, font, W), gy + num_y), t,
               fill=(150, 156, 166), font=font)
    fx0, fx1 = cm.footprint[0], cm.footprint[1]
    if cm.profile:                                         # the measured outline (OR68)
        top = [P((a + b) / 2, z) for a, b, z in cm.profile]
        d.polygon([P(fx0, 0.25), P(fx0, cm.profile[0][2]), *top, P(fx1, cm.profile[-1][2]), P(fx1, 0.25)], fill=(70, 74, 82), outline=(120, 125, 135))
        wheels = (-cm.wheelbase_m / 2, cm.wheelbase_m / 2)
    else:
        d.rounded_rectangle([P(fx0, 1.75), P(fx1, 0.25)], 8, fill=(70, 74, 82), outline=(120, 125, 135))
        wheels = (fx0 + 1.1, fx1 - 1.1)
    for wx in wheels:
        a, b = P(wx - 0.36, 0.72), P(wx + 0.36, 0.0)
        d.ellipse([a, b], fill=(40, 42, 46), outline=(110, 110, 110))
    ids = list(sensor_ids) if sensor_ids is not None else [f.id for f in fovs]
    blind = {"all": ground_blind(cm, ids)}
    rects = _body_rects(cm)
    for f in fovs:
        if f.id not in ids:
            continue
        blind[f.id] = ground_blind(cm, [f.id])
        if planes is not None and f.id in planes:
            px, pz = f.position[0], f.position[2]
            L = min(f.range_m, x_range[1] - abs(px) + 2)
            col = tuple(palette.get(f.type, (180, 180, 180)))
            for sd, e0, e1 in planes[f.id]:
                poly = fill_polygon(px, pz, sd, e0, e1, L, rects)
                d.polygon([P(x, z) for x, z in poly], fill=col + (60,), outline=col + (230,))
            continue
        R = np.array(fr.matrix(f.orientation))
        b = R[:, 0]
        side = 1.0 if b[0] >= 0 else -1.0
        if abs(b[0]) < 0.3 and f.hfov_deg < 270:                                # looks sideways: not in this plane
            continue
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, b[2]))))
        px, pz = f.position[0], f.position[2]
        L = min(f.range_m, x_range[1] - abs(px) + 2)
        # a lidar whose beams reach straight back also looks back: every all-round one. Before 2026-12-22 the test was
        # "hfov >= 270"; the 275 degree SICK microScan3 fan (+-137.5 degrees) does not reach 180 degrees.
        for sd, pi in ((side, pitch), (-side, -pitch)) if cov.looks_along(f, 180.0) else ((side, pitch),):
            poly = fill_polygon(px, pz, sd, pi + f.vmin_deg, pi + f.vmax_deg, L, rects)
            col = tuple(palette.get(f.type, (180, 180, 180)))
            d.polygon([P(x, z) for x, z in poly], fill=col + (60,), outline=col + (230,))
    # blind bars (all sensors of the scope) on the ground line
    for key, sx, edge in (("front", 1.0, fx1), ("rear", -1.0, fx0)):
        v = blind["all"][key]
        y = gy + blind_y                                   # the words: after the bar (front), before it (rear)
        if v is None:
            t = "no ground seen"
            d.text((_text_x(d, t, P(edge + sx * 0.3, 0)[0], font, W, right=sx < 0), y), t, fill=BLIND_RGB,
                   font=font)
            continue
        a, b = P(edge, 0)[0], P(edge + sx * v, 0)[0]
        bar = y + (top0 + bot0) / 2 - 4                    # 8 px high, on the middle of the digits
        d.rectangle([min(a, b), bar, max(a, b), bar + 8], fill=BLIND_BAR_RGB)
        t = f"blind {v:.1f} m"
        d.text((_text_x(d, t, max(a, b) + 6 if sx > 0 else min(a, b) - 6, font, W, right=sx < 0), y), t,
               fill=BLIND_RGB, font=font)
    return np.asarray(img), blind
