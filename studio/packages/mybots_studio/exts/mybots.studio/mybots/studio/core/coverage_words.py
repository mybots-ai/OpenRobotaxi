"""Coverage screen in plain words (brand pass part B, PARTB_B2_TABLE_2026-12-24.md rows C1-C6; display only).

The numbers (the ground-blind distances, the coverage warnings) are the core's (core/sideview.py, the runtime's
coverage module) and are not changed. Both UIs draw the texts below; Developer mode (``dev``) gets the texts as they
were. Every warning stays a warning; a failed live view stays an error.
"""
from __future__ import annotations

from typing import Optional


def developer(state) -> bool:
    return bool(getattr(state, "developer", False))


def body_text(has_profile: bool, dev: bool = False) -> str:
    """C1: the Approximation line."""
    body = ("as its measured outline without the roof unit" if has_profile else
            ("as a box (roof height ESTIMATE)" if dev else "as a box (the roof height is an estimate)"))
    return "Approximation: flat ground; the body " + body + "; nothing else occludes."


def warnings_heading(dev: bool = False) -> str:
    """C2."""
    return "Warnings (do not block)" if dev else "Warnings (they do not stop saving or driving)"


def ground_line(side: str, dist_m: Optional[float], dev: bool = False) -> str:
    """C3, C4: side "front" or "rear"; dist_m the distance from the bumper to the first seen ground (None: none seen)."""
    if dev and side == "front":
        return f"! ahead: ground blind {dist_m:.1f} m from the bumper" if dist_m is not None else "! ahead: no ground seen"
    if dev:
        return f"! behind: ground blind {dist_m:.1f} m from the bumper" if dist_m is not None else "! behind: no ground seen"
    word, bumper = ("Ahead", "front bumper") if side == "front" else ("Behind", "rear bumper")
    if dist_m is None:
        return f"! {word}: no sensor sees the ground within the coverage area (on the centre line)."
    return f"! {word}: no sensor sees the ground in the first {dist_m:.1f} m from the {bumper} (on the centre line)."


def live_heading(dev: bool = False) -> str:
    """C5."""
    return "Live sensor view (in-process, real RTX output)" if dev else "Live sensor view (real RTX rendering)"


def live_failed(error, dev: bool = False) -> str:
    """C6: still drawn as an error, with its reason. The live view's error (rtx_output.LiveView._run: str() of the
    exception) is not written to the Log, so no "See the Log" pointer (review 2 of 073462d); it has no known fixed
    forms, so the normal view shows it as written, as Developer mode does."""
    text = "" if error is None else str(error).strip()
    if dev:
        return f"Live view failed: {error}"
    return f"Live view failed: {text}" if text else "Live view failed (no reason was given)."
