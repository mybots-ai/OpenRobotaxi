"""Supported lidar and camera profiles (GATES_V010 V11-supported; user decision 2026-12-03; cameras: user decision and
lead decision 2026-12-16): only verified profiles exist in the product. The allowlists config/supported_lidars.json and
config/supported_cameras.json are generated from the verification table (tools/gen_supported_lidars.py,
tools/gen_supported_cameras.py). There is no override: no flag, environment variable or setting.

- `supported_lidars()`: the allowlisted Isaac RTX lidar profile names;
- `supported_cameras()`: the allowlisted Isaac RTX camera profile names (the `cameras` keys whose source is isaac_rtx);
- `refusal(type, profile)`: the error message for a sensor whose profile is not supported, or None;
- `check_rig_dict(d)`: raise UnsupportedProfile for the first such sensor of a rig document (message: sensor id, mount,
  profile and reason).
Lidars: only an allowlisted isaac_rtx profile is accepted (custom lidars are refused). Cameras: only an allowlisted
isaac_rtx camera is accepted; the generic camera (source "custom", generic_pinhole) and every other non-Isaac camera are
refused (user decision 2026-12-17: "Generic camera: removed product-wide"; earlier: "unverified sensors are removed, not
labelled. Old rigs that use it get a clear refusal message"). The shipped rigs use the mapped NVIDIA profile instead
(docs/v020_sensors/GENERIC_CAMERA_REMOVAL.md). Only type "camera" is looked up in the camera list. Other sensor types are not
judged here: radar and NVIDIA RTX Acoustic ("Not available in v0.2.0. Planned for v0.3.0.") and the removed NVIDIA
Physics Raycast are refused by the type registry (mybots_runtime.rig.sensor_types) before this check. Design placeholders (the
vehicle's nominal catalogue: coverage only, never simulated) are never refused."""
from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path
from typing import Optional

REPO = Path(__file__).resolve().parents[3]
FILE = REPO / "config" / "supported_lidars.json"
CAMERA_FILE = REPO / "config" / "supported_cameras.json"
DOC = "docs/SUPPORTED_SENSORS.md"
REMOVAL_DOC = "docs/v020_sensors/GENERIC_CAMERA_REMOVAL.md"
# Writer DOCS's finding (2026-12-26): the reason a user sees named REMOVAL_DOC (not in the package) and a dated user
# decision; it says why in words that need no file now (the camera the shipped rigs use instead is still named). The
# refusal itself is unchanged.
GENERIC_CAMERA_REASON = ("the generic camera was removed in OpenRobotaxi v0.2.0; choose a camera from the list (the "
                         "shipped rigs use rsd455 instead)")


class UnsupportedProfile(ValueError):
    pass


@lru_cache(maxsize=1)
def _load() -> frozenset:
    return frozenset(json.loads(FILE.read_text())["lidars"])


def supported_lidars() -> frozenset:
    return _load()


@lru_cache(maxsize=1)
def _load_cameras() -> frozenset:
    cams = json.loads(CAMERA_FILE.read_text())["cameras"]
    return frozenset(n for n, v in cams.items() if (v or {}).get("source") == "isaac_rtx")


def supported_cameras() -> frozenset:
    return _load_cameras()


def message(name: str) -> str:
    return f"{name} is not supported in this release; see {DOC}"


def refusal(sensor_type: str, profile: dict) -> Optional[str]:
    source, name = (profile or {}).get("source", ""), (profile or {}).get("name", "")
    if sensor_type == "camera":
        if source == "isaac_rtx" and name in supported_cameras():
            return None
        if source == "design_placeholder":
            return None
        if source != "isaac_rtx":                       # generic / custom camera: removed product-wide (2026-12-17)
            return f"{message(name or '<unnamed camera profile>')} (source {source or '<none>'}: {GENERIC_CAMERA_REASON})"
        return message(name or "<unnamed camera profile>")
    if sensor_type != "lidar":
        return None
    if source == "design_placeholder":
        return None
    if source == "isaac_rtx" and name in supported_lidars():
        return None
    return message(name or "<unnamed lidar profile>")


def check_rig_dict(d: dict) -> None:
    for s in (d or {}).get("sensors", []) or []:
        r = refusal(s.get("type", ""), s.get("profile") or {})
        if r:
            raise UnsupportedProfile(f"sensor {s.get('id', '?')} on mount {s.get('mount', '?')}: {r}")
