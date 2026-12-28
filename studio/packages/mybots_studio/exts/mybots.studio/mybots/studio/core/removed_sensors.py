"""Sensors removed from the Studio (pure; no omni import; tests/unit/test_ui_removed_sensors.py).

Decision D4 (user, 2026-12-17), verbatim: "Generic camera: remove it from the picker. It's MyBots-defined and wasn't
in the lens check; unverified sensors are removed, not labelled. Old rigs that use it get a clear refusal message."

Studio side only (UI branch): the picker does not offer it (``core/catalogue.offered``), ``AppState.assign`` refuses it,
and the Studio does not open a rig that uses it (``core/startup.start_rig`` / ``open_rig``), with a message naming
the sensor and the reason. The runtime and the command line refuse such a rig too (the generic camera is removed
product-wide: ``mybots_runtime/supported.py``, ``mybots_runtime/profiles.py``).

A profile is removed when its source is "custom": every custom profile in the profile table is MyBots-defined
(``mybots_runtime/profiles.py`` reads them from the table's "generic" list; isaac-6.1.0.json has one,
``generic_pinhole``, "Generic camera (custom)").
"""
from __future__ import annotations

from typing import Iterable, List, Optional, Tuple

REMOVED_SOURCES = ("custom",)
# Bug 70: the reason in plain words; the decision's reference (D4, 2026-12-17: above) is not shown, the user cannot look
# it up
REASON = ("the OpenRobotaxi-defined generic camera is removed from OpenRobotaxi: it is not an NVIDIA profile and was "
          "not in the lens check; unverified sensors are removed")


def is_removed(source: Optional[str]) -> bool:
    return (source or "") in REMOVED_SOURCES


def removed_in(sensors: Iterable) -> List[Tuple[str, str, str]]:
    """[(sensor id, mount, "source/name")] of the rig sensors whose profile is removed. Accepts Sensor objects or the
    rig file's sensor dicts."""
    out = []
    for s in sensors or ():
        get = s.get if isinstance(s, dict) else (lambda k, _s=s: getattr(_s, k, None))
        prof = get("profile") or {}
        if is_removed(prof.get("source")):
            out.append((str(get("id")), str(get("mount")), f"{prof.get('source')}/{prof.get('name')}"))
    return out


def describe(found: List[Tuple[str, str, str]]) -> str:
    names = "; ".join(f"sensor '{sid}' on {mount} ({prof})" for sid, mount, prof in found)
    return f"{names}: {REASON}"


def rig_refusal(rig) -> Optional[str]:
    """None, or why the Studio does not open `rig` (a Rig, or a rig dict)."""
    sensors = rig.get("sensors") if isinstance(rig, dict) else getattr(rig, "sensors", None)
    found = removed_in(sensors)
    return describe(found) if found else None


def assign_refusal(source: str, name: str) -> Optional[str]:
    """None, or why the picker / AppState.assign does not put profile source/name on a mount."""
    return f"{source}/{name}: {REASON}" if is_removed(source) else None


class RemovedSensor(ValueError):
    """A rig uses a sensor removed from the Studio (D4). Caught with the other load errors (core/startup.UNREADABLE)."""
