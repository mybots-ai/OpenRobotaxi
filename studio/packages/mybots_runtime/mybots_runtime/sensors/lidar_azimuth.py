"""Horizontal coverage of a lidar from NVIDIA's stored beam azimuths (pure Python; no numpy, no USD, no Isaac).

Used by the profile-table builder (tools/build_profile_table.py, tools/update_lidar_horizontal_coverage.py) to write
the numbers, and by the drawing code (Studio cone, coverage map, side view) to read them. It never reaches a simulated
sensor or a recording (tests/unit/test_lidar_horizontal_coverage.py).

**The fault this replaces (user decision 2026-12-22, "SICK coverage: fix in v0.2.0").** The table had
`hfov_deg = largest - smallest stored azimuth`. NVIDIA stores the 190 degree fan of an LMS5xx as 0.08 .. 95 and
265 .. 359.92 degrees, so that difference was 359.83 and the Studio drew the lidar as all-round.

**Rule.** The horizontal coverage is the smallest arc that contains every beam: 360 degrees minus the largest gap
between neighbouring azimuths on the circle. A gap ends the fan only when it is wider than `SEAM_STEPS` beam steps
(the median gap); otherwise the beams go all the way round.
- `SEAM_STEPS = 1.5` is OUR choice (not an NVIDIA value). It only has to separate "one beam step" from "a missing
  sector": in the Isaac 6.1.0 table the seam of every full ring is exactly 1.0 step, and the open sector of every fan
  is at least 83 steps wide (84 degrees at a 1.004 degree step; test: no row of the 166 lies between 1.01 and 80).

**Frame and sign.**
- Stored azimuth: `omni:sensor:Core:emitterState:s001:azimuthDeg` of the profile's OmniLidar prim, as NVIDIA wrote it.
- Sensor frame (what this module returns, what the Studio draws and what a recording's points are in): +X forward,
  +Y left, +Z up; azimuth = atan2(y, x), positive to the LEFT. The OmniLidar prim is placed on the mount with any
  built-in rotation of the asset removed (sensors/lidar_prim.place, docs/LIDAR_ORIGIN.md), so the sensor frame is the
  mount frame turned by the rig's roll/pitch/yaw.
- `STORED_TO_SENSOR_SIGN = -1`: sensor azimuth = minus the stored azimuth. Source: EXISTING recordings, read only
  (gate G2 round 5j, Isaac 6.1.0; tools/check_lidar_azimuth_sign.py, docs/v020_sensors/LIDAR_HORIZONTAL_COVERAGE.md):
  for the 8 recorded multi-layer profiles whose pattern is not mirror-symmetric (ZVISION MLXS, 3 SICK MRS1000, 4 SICK
  multiScan) the recorded point directions match NVIDIA's stored (azimuth, elevation) table with the azimuth negated
  (SICK: exactly; MLXS: within 0.11 degrees) and miss it with the stored sign (SICK: by 0.06 to 0.5 degrees, half a
  beam step or a whole one; MLXS: by up to 2.25).
  Label: CONFIRMED on existing recordings; no run was made for this question. The sign changes nothing for a fan
  that is symmetric about 0 or 180 degrees - that is every one of the 41 corrected SICK profiles (centre 0.0).

**All-round rows keep their old number.** For a rotary lidar the table says 360.0 (as before). For a non-rotary full
ring (SICK multiScan / picoScan) it keeps `largest - smallest stored azimuth` (360 minus one step, e.g. 359.52), so
those rows are byte-identical to the table before this change. Both are drawn all-round (`ALL_ROUND_DEG`).
"""
from __future__ import annotations

from statistics import median
from typing import Iterable, Optional

SEAM_STEPS = 1.5                 # OUR choice, see the module text
STORED_TO_SENSOR_SIGN = -1.0     # existing recordings of 8 profiles, see the module text
ALL_ROUND_DEG = 359.0            # a table hfov at or above this is drawn all-round (core/fov.py and coverage.py, as before)

# User rule 2026-12-22: "Test all 101 lidars: drawn coverage = beam coverage. The other 60 must not change."
# The two halves meet in ONE supported profile: ZVISION MLXS. NVIDIA's stored fan is not symmetric (sensor frame
# -61.52 .. +61.32, centre -0.10 degrees); the Studio drew it, and still draws it, as +-61.42 about 0. The table
# records the real centre. Until the user says the MLXS zone may turn by 0.10 degrees, a centre is drawn only when it
# is 0 or 180 degrees (which no left/right question can touch); then set this to True (tested both ways).
DRAW_OFF_AXIS_CENTER = False


def wrap180(a: float) -> float:
    """Angle in (-180, 180]."""
    a = (float(a) + 180.0) % 360.0 - 180.0
    return 180.0 if a == -180.0 else a


def _clean(x: float, nd: int) -> float:
    x = round(float(x), nd)
    return 0.0 if x == 0 else x                      # never -0.0 in the table


def horizontal_coverage(stored_azimuth_deg: Iterable[float], rotary: bool) -> dict:
    """{'hfov_deg', 'hfov_center_deg', 'azimuth_min_deg', 'azimuth_max_deg', 'all_round'} of one lidar profile.

    hfov_deg: width of the smallest arc holding every beam (2 decimals), or the all-round number (module text).
    hfov_center_deg, azimuth_min_deg, azimuth_max_deg: SENSOR frame (positive to the left), 3 decimals; the edges are
    centre -+ width / 2 and may pass +-180 for a fan that faces backwards. None for an all-round lidar."""
    none = dict(hfov_center_deg=None, azimuth_min_deg=None, azimuth_max_deg=None)
    az = [float(a) for a in (stored_azimuth_deg or [])]
    if rotary:
        return dict(hfov_deg=360.0, all_round=True, **none)
    if not az:
        return dict(hfov_deg=None, all_round=False, **none)
    ring = sorted({round(a % 360.0, 6) for a in az})
    if len(ring) == 1:
        width, lo, seam = 0.0, ring[0], False
    else:
        gaps = [b - a for a, b in zip(ring, ring[1:])] + [ring[0] + 360.0 - ring[-1]]
        k = max(range(len(gaps)), key=gaps.__getitem__)
        seam = gaps[k] <= SEAM_STEPS * median(gaps)
        width, lo = 360.0 - gaps[k], ring[(k + 1) % len(ring)]         # the fan runs from `lo` upwards in stored azimuth
    if seam:
        return dict(hfov_deg=round(max(az) - min(az), 2), all_round=True, **none)
    centre = wrap180(STORED_TO_SENSOR_SIGN * (lo + width / 2.0))
    return dict(hfov_deg=round(width, 2), all_round=False, hfov_center_deg=_clean(centre, 3),
                azimuth_min_deg=_clean(centre - width / 2.0, 3), azimuth_max_deg=_clean(centre + width / 2.0, 3))


def drawn_center_deg(row: Optional[dict]) -> float:
    """Centre azimuth (sensor frame, degrees, positive left) the Studio draws for a lidar's table row: the row's
    `hfov_center_deg`, or 0.0 (straight ahead, as before) for an all-round lidar, a row without the field, and - while
    DRAW_OFF_AXIS_CENTER is False - a centre that depends on the left/right sign."""
    c = (row or {}).get("hfov_center_deg")
    if c is None:
        return 0.0
    c = wrap180(c)
    if DRAW_OFF_AXIS_CENTER or c in (0.0, 180.0):
        return c
    return 0.0


def in_sector(az_deg, hfov_deg: float, center_deg: float = 0.0):
    """Is the sensor-frame azimuth (a number or a numpy array, degrees) inside the drawn sector? All-round: always."""
    if hfov_deg >= ALL_ROUND_DEG:
        return (az_deg == az_deg)
    if not center_deg:
        return abs(az_deg) <= hfov_deg / 2.0          # the test used before this change, unchanged for a centre of 0
    return abs((az_deg - center_deg + 180.0) % 360.0 - 180.0) <= hfov_deg / 2.0
