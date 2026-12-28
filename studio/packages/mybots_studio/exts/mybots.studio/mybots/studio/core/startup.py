"""Which rig the Studio opens at start (pure; GATES_V010 V11-startup-refused-rig).

The user's working copy (workspace/rigs/<start rig of the default vehicle>, created from the shipped example on first start) is
opened. If it references a profile that is not supported in this release, or another vehicle, it is NOT opened and NOT
changed: the shipped example rig opens instead, and the returned error names the reason and the file, for the Rigs list
and the Vehicle Inspector.

D4 (user, 2026-12-17): a rig that uses a sensor removed from the Studio (the MyBots-defined generic camera,
core/removed_sensors) is refused the same way, naming the sensor and the reason. Since the merge of
feature/v020-all-sensors (2026-12-22) the runtime refuses that camera itself (product-wide removal,
mybots_runtime/supported.py): Rig.load raises first and its message is the one shown; the Studio's own check stays
as the second line (a profile table that still carried a custom profile). If the shipped example uses it too,
the Studio starts with an EMPTY rig of the same vehicle (no sensors, never saved over the working copy or the example)
and the error says so."""
from __future__ import annotations

import shutil
from pathlib import Path
from typing import Optional, Tuple

from mybots_runtime.rig.model import Rig
from mybots_runtime.supported import UnsupportedProfile

try:
    from .removed_sensors import RemovedSensor, rig_refusal
except ImportError:                                        # imported as a top-level module (tests/unit/test_design_mounts.py)
    from removed_sensors import RemovedSensor, rig_refusal  # type: ignore[no-redef]

UNREADABLE = (UnsupportedProfile, ValueError, AttributeError, TypeError, KeyError, OSError)      # damaged JSON, wrong structure, missing file
# (RemovedSensor is a ValueError)


def load_for_studio(path) -> Rig:
    """Rig.load (the runtime's own refusals), then the Studio's D4 refusal of removed sensors."""
    rig = Rig.load(path)
    why = rig_refusal(rig)
    if why:
        raise RemovedSensor(why)
    return rig


def empty_rig_like(example: Path) -> Rig:
    """The example's vehicle and schema with no sensors (D4 start fallback); the example file is read, not changed."""
    import json
    d = json.loads(Path(example).read_text())
    d["sensors"] = []
    d["name"] = f"{d.get('name') or Path(example).stem}_no_sensors"
    d["description"] = ("Started empty: the shipped example rig uses a sensor removed from OpenRobotaxi (D4). "
                        "Not saved until you save it.")
    return Rig.from_dict(d)


def _uses_removed_sensor(path) -> bool:
    import json
    try:
        return rig_refusal(json.loads(Path(path).read_text())) is not None
    except (ValueError, OSError):
        return False


def refused_message(path: Path, err: Exception) -> str:
    return f"Rig file {path} not opened: {err}"


def start_rig(working: Path, example: Path, vehicle_tag: Optional[str] = None) -> Tuple[Rig, Path, Optional[str]]:
    """(rig, path, error). `error` is None when the working copy opened. vehicle_tag: the Studio always starts with this vehicle."""
    working, example = Path(working), Path(example)
    if not working.exists():
        working.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(example, working)
    try:
        rig = Rig.load(working)
        tag = (rig.vehicle or {}).get("tag")
        if vehicle_tag and tag != vehicle_tag:
            raise ValueError(f"it was made for vehicle {tag}; OpenRobotaxi starts with {vehicle_tag}")
        why = rig_refusal(rig)                             # D4, after the vehicle check (that reason comes first)
        if why:
            raise RemovedSensor(why)
        return rig, working, None
    except UNREADABLE as e:
        err = refused_message(working, e)
    try:
        return load_for_studio(example), example, err
    except (RemovedSensor, UnsupportedProfile) as e:
        # Since the generic camera is removed product-wide (feature/v020-all-sensors, mybots_runtime/supported.py)
        # Rig.load itself refuses such a rig, before the Studio's own D4 check. Same start fallback; any other
        # unsupported profile in the shipped example is raised as before.
        if not isinstance(e, RemovedSensor) and not _uses_removed_sensor(example):
            raise
        empty = empty_rig_like(example)
        path, n = working.parent / f"{empty.name}.rig.json", 2      # a new file name: never an existing file
        while path.exists():
            path, n = working.parent / f"{empty.name}_{n}.rig.json", n + 1
        msg = err if Path(example).resolve() == working.resolve() else f"{err}. {refused_message(example, e)}"
        return empty, path, f"{msg}. OpenRobotaxi started with an empty rig ({path.name}, not saved)."


def start_files(repo: Path, pin) -> Tuple[Path, Path]:
    """(working copy, shipped example) of a vehicle's start rig: compatibility.json start_rig."""
    example = Path(repo) / pin.extra.get("start_rig", "rigs/examples/or68_first_drive.rig.json")
    return Path(repo) / "workspace" / "rigs" / example.name, example


def open_rig(path: Path) -> Tuple[Optional[Rig], Optional[str]]:
    """(rig, None) or (None, error naming the reason and the file) for the Studio's Open rig."""
    try:
        return load_for_studio(path), None
    except UNREADABLE as e:
        return None, refused_message(Path(path), e)
