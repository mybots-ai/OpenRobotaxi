"""The FOV dial of the Sensors settings panel (docs/ui/UI_REDESIGN_PROTOTYPE.md section 3.3): a sector drawn into an
RGBA image with numpy, shown through ``ui.ByteImageProvider`` (omni.ui has no arc widget of a free angle; the
Studio already shows numpy images this way, ``S/overlay.py:40``).

Pure (numpy only). The angles come from ``core/sensor_panel.dial_angles`` (configured values only); a missing value
draws no sector, only the reference ring, and the panel prints UNKNOWN next to it.
"""
from __future__ import annotations

import functools
from typing import Optional, Sequence, Tuple

import numpy as np

RGBA = Tuple[int, int, int, int]
SUPERSAMPLE = 3


def _inside(ang_deg: np.ndarray, a0: float, a1: float) -> np.ndarray:
    span = float(a1) - float(a0)
    if span >= 360.0 - 1e-9:
        return np.ones_like(ang_deg, dtype=bool)
    if span <= 0:
        return np.zeros_like(ang_deg, dtype=bool)
    return np.mod(ang_deg - float(a0), 360.0) <= span


def sector_image(size: int, sector: Optional[Tuple[float, float]], fill: RGBA, edge: RGBA, ring: RGBA,
                 axis: RGBA, axis_deg: float, edge_px: float = 1.5) -> np.ndarray:
    """A `size` x `size` RGBA image (uint8, rows top to bottom). Angles in degrees, counter-clockwise from +x (right),
    y up. `sector` (a0, a1) with a1 > a0 is filled (`fill`) and its arc outlined (`edge`); the full circle is a faint
    reference `ring`; a line marks the forward axis (`axis_deg`). With `sector` None only the ring and the axis."""
    n = int(size) * SUPERSAMPLE
    c = (n - 1) / 2.0
    yy, xx = np.mgrid[0:n, 0:n].astype(np.float64)
    x, y = xx - c, c - yy
    r = np.hypot(x, y)
    rmax = c - SUPERSAMPLE                     # one pixel margin
    ang = np.degrees(np.arctan2(y, x))
    out = np.zeros((n, n, 4), np.float64)

    def paint(mask, col: Sequence[int]):
        a = (col[3] / 255.0) * mask
        for i in range(3):
            out[..., i] = out[..., i] * (1 - a) + col[i] * a
        out[..., 3] = out[..., 3] * (1 - a) + 255.0 * a

    e = edge_px * SUPERSAMPLE
    paint(((r <= rmax) & (r >= rmax - e)).astype(np.float64), ring)
    ax_dir = np.radians(axis_deg)
    dist = np.abs(-np.sin(ax_dir) * x + np.cos(ax_dir) * y)
    along = np.cos(ax_dir) * x + np.sin(ax_dir) * y
    paint(((dist <= 0.5 * SUPERSAMPLE) & (along >= 0) & (r <= rmax)).astype(np.float64), axis)
    if sector is not None:
        ins = _inside(ang, *sector)
        paint((ins & (r <= rmax)).astype(np.float64), fill)
        paint((ins & (r <= rmax) & (r >= rmax - e)).astype(np.float64), edge)
    # box filter down to `size`
    out = out.reshape(int(size), SUPERSAMPLE, int(size), SUPERSAMPLE, 4).mean(axis=(1, 3))
    return np.clip(np.rint(out), 0, 255).astype(np.uint8)


def to_bytes(img: np.ndarray):
    """(list of bytes, [w, h]) for ByteImageProvider.set_bytes_data (as S/ui/bottom_panel.py does)."""
    h, w = img.shape[:2]
    return img.reshape(-1).tolist(), [w, h]


# Click wall time (user decision 2026-12-19: "Click wall time: investigate for at most 2 hours. If the cause is found,
# fix it"). Measured offline on this machine: the two dials of one sensor (sector_image + to_bytes, 96 px, SUPERSAMPLE 3)
# take about 35 ms of pure numpy / Python, and SensorSettings._dial drew them again on every selection change between
# two sensors (its own key holds only the last sensor), inside the frame the click is measured in. The images depend
# only on these arguments, so they are cached: a sensor seen before costs a dictionary lookup. The cached list is
# shared: callers pass it to ByteImageProvider.set_bytes_data and never change it.
DIAL_CACHE = 64


@functools.lru_cache(maxsize=DIAL_CACHE)
def dial_bytes(size: int, sector: Optional[Tuple[float, float]], fill: RGBA, edge: RGBA, ring: RGBA, axis: RGBA,
               axis_deg: float):
    """``to_bytes(sector_image(...))``, cached on its arguments (all hashable: ints, floats, tuples or None)."""
    return to_bytes(sector_image(size, None if sector is None else (float(sector[0]), float(sector[1])), fill, edge,
                                 ring, axis, axis_deg))
