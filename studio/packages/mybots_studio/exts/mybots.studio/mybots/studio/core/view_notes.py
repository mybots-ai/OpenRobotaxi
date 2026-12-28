"""Lidar view notes (user decision 2026-12-22): a line of information the sensor picker and the Inspector show for a
lidar profile on a mount of a vehicle, read from the shipped data file data/lidar_view_notes.json.

The file is written by tools/v020/analysis/lidar_view_check.py --notes from the lidar view check's table
(docs/or68/LIDAR_VIEW_CHECK.md; calculated, geometry only) and names its source (report, table, table SHA-256).
In v0.2.0 it holds the ten Ouster OS0 profiles on r01_lidar_slot of the OR68: "On this vehicle, about 31 % of this
lidar's beams hit the car's own roof (calculated)".

Rules:
- Driven by the data only. A note is found by the exact key (vehicle name, vehicle tag, mount, profile source, profile
  name). No entry, no file or an unreadable file = no note. No code here or in the screens tests a profile name, and
  there is no threshold.
- Information only. Nothing reads a note to allow or refuse anything: choosing, assigning, saving, driving and
  recording never look at it, and the simulated sensor does not know it. Pure: no Kit imports.
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from functools import lru_cache
from pathlib import Path
from typing import Dict, Optional, Tuple

from .paths import repo_root

FILE_REL = "data/lidar_view_notes.json"
SCHEMA = "mybots.lidar_view_notes/1"


@dataclass(frozen=True)
class ViewNote:
    text: str                   # the line shown, exactly as in the data file
    blocked_percent: float      # the calculated share of beams (the table's blocked_percent)
    report: str                 # repository path of the report the figure comes from
    basis: str                  # "calculated, geometry only"
    blocks: bool = False        # a note never blocks anything


Key = Tuple[str, str, str, str, str]            # vehicle name, vehicle tag, mount, profile source, profile name


@lru_cache(maxsize=4)
def _load(path: str) -> Dict[Key, ViewNote]:
    try:
        doc = json.loads(Path(path).read_text())
        if doc.get("schema") != SCHEMA:
            return {}
        src = doc.get("source") or {}
        return {(n["vehicle"], n["vehicle_tag"], n["mount"], n["profile"]["source"], n["profile"]["name"]):
                ViewNote(str(n["text"]), float(n["blocked_percent"]), str(src.get("report", "")), str(doc.get("basis", "")))
                for n in doc.get("notes", [])}
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return {}                                # information only: a missing or broken file must never stop the Studio


def table(path: Optional[Path] = None) -> Dict[Key, ViewNote]:
    return _load(str(path or repo_root() / FILE_REL))


# ------------------------------------------------------------------------------------------- camera notes
# User decision 2026-12-25 (the Sensing 120 deg camera, SG8S-AR0820C-5300-G2A-H120YA): a camera profile's note, shown
# like the lidar note in the picker and in Sensor settings, on every camera mount, for the Isaac Sim version named in
# the shipped data file data/camera_notes.json. Same rules as above: driven by the data only (no code tests a profile
# name), information only (nothing allows or refuses anything by it), a missing or broken file = no note.
CAMERA_FILE_REL = "data/camera_notes.json"
CAMERA_SCHEMA = "mybots.camera_notes/1"


@lru_cache(maxsize=4)
def _load_cameras(path: str) -> Dict[Tuple[str, str, str], str]:
    try:
        doc = json.loads(Path(path).read_text())
        if doc.get("schema") != CAMERA_SCHEMA:
            return {}
        return {(str(n["isaac_sim"]), str(n["profile"]["source"]), str(n["profile"]["name"])): str(n["text"])
                for n in doc.get("notes", [])}
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return {}                                # information only: a missing or broken file must never stop the Studio


def camera_note_for(isaac_version: str, source: str, name: str, path: Optional[Path] = None) -> Optional[str]:
    """The note of camera profile (source, name) under Isaac Sim `isaac_version`, or None."""
    return _load_cameras(str(path or repo_root() / CAMERA_FILE_REL)).get((str(isaac_version), str(source), str(name)))


def note_for(vehicle_name: str, vehicle_tag: str, mount: Optional[str], source: str, name: str,
             path: Optional[Path] = None) -> Optional[ViewNote]:
    """The note of profile (source, name) on `mount` of the vehicle (name, tag), or None."""
    if not mount:
        return None
    return table(path).get((str(vehicle_name), str(vehicle_tag), str(mount), str(source), str(name)))
