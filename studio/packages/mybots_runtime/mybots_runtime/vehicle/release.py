"""Read-only access to a pinned vehicle release checkout (pure Python, no Isaac, no pxr).

Data comes from the release's package data (``mybots-virtual-vehicle/src/mybots_vehicle/data/<vehicle>/``; the pin says which):

* ``frames.json``: kinematic tree; every ``*_slot`` frame is a mount (+X out of the body, +Z up).
* ``mounts.json`` (optional): human names and regions per slot. Without it, names are derived from the
  module-mount ancestor (e.g. ``front_right_module_mount`` -> "Front right").
* ``dynamics.json`` (optional): physical quantities with a status (MEASURED / ASSET / SPEC / ESTIMATE).

Mount category is derived from the slot *name* (``_cam`` / ``_rad`` / ``_lidar`` anywhere in it). The old Studio used
suffix matching (``_cam_slot``), which missed the roof cameras ``r01_cam1..3_slot`` and the roof radars
``r01_rad_lh/rh_slot`` (22 slots in the vehicle, 17 in the old Studio).
"""
from __future__ import annotations

import json
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Tuple

from mybots_runtime import frames as fr

# The vehicle load() reads when no data folder is given: the product's vehicle, the OR68 v0.2.0. All its data files must
# be there, else load() stops and names the missing ones; another vehicle is never loaded in its place (audit item 2,
# owner OK 2026-12-25).
DEFAULT_VEHICLE = "OR68 v0.2.0"
DEFAULT_DATA_REL = Path("mybots-virtual-vehicle") / "src" / "mybots_vehicle" / "data" / "or68"
DEFAULT_DATA_FILES = ("frames.json", "mounts.json", "geometry.json", "sensors.json", "simulation_exceptions.json",
                      "dynamics.json")
# Optional, in the vehicle's own data folder: the mounts the vehicle's mount check documents as blind in simulation,
# {"exceptions": {"<slot>": {"status": "...", "reason": "..."}}}. A sensor on such a mount gives a warning when the rig
# is checked, and a run with it enabled is refused (rig/validate.py simulation_blockers; the Studio shows the mount as
# blind). The OR68 v0.2.0 has no such file. (Owner message 9, 2026-12-26: the general blind-mount check keeps working
# for the car we ship.)
MOUNT_EXCEPTIONS_FILE = "mount_exceptions.json"
REGIONS = {"f": "Front", "b": "Rear", "r": "Roof", "s": "Side"}
CATEGORY_LABEL = {"camera": "camera", "radar": "radar", "lidar": "lidar"}


def category_of(slot_id: str) -> Optional[str]:
    """Category of a frames.json slot loaded into `mounts` (lidar, camera, radar); None for anything else. Ultrasonic
    heads are loaded into `ultrasonics` with their range spec (below). Table: mybots_runtime.rig.sensor_types."""
    from mybots_runtime.rig.sensor_types import vehicle_mount_category
    return vehicle_mount_category(slot_id)


@dataclass(frozen=True)
class Mount:
    slot_id: str
    category: str
    region: str
    human_name: str
    usd_path: str
    translation_m: Tuple[float, float, float]          # in base_link
    quaternion_wxyz: Tuple[float, float, float, float]  # in base_link (mount frame: +X boresight, +Z up)
    status: str = "unknown"                             # design status from the vehicle release (shown, never hidden)

    @property
    def boresight(self):
        return fr.rotate(self.quaternion_wxyz, (1.0, 0.0, 0.0))

    @property
    def up(self):
        return fr.rotate(self.quaternion_wxyz, (0.0, 0.0, 1.0))


@dataclass(frozen=True)
class UltrasonicSpec:
    """Range and rate of an ultrasonic head, read from the vehicle's sensors.json (min_range_m, max_range_m, rate_hz).
    Moved here from the removed geometric ultrasonic model (SENSOR_ADAPTERS.md section 4 step 8). No
    defaults and no cone: the old cone_deg = 50.0 default had no source in the vehicle data; the head list with the
    design cone of mounts.json design_fov_deg is sensors/us_heads.py heads_from_vehicle. Information only in v0.2.0:
    no ultrasonic sensor can be placed on a head (user decision 2026-12-22)."""
    min_m: float
    max_m: float
    rate_hz: float


@dataclass(frozen=True)
class Quantity:
    name: str
    value: object
    unit: str
    status: str      # MEASURED | ASSET | SPEC | ESTIMATE
    source: str


@dataclass
class VehicleRelease:
    root: Path
    name: str = "vehicle"                                             # shown on screen (the pin's display_name)
    frames: Dict[str, dict] = field(default_factory=dict)
    mounts: Dict[str, Mount] = field(default_factory=dict)
    dynamics: Dict[str, Quantity] = field(default_factory=dict)
    geometry: dict = field(default_factory=dict)
    mount_exceptions: Dict[str, dict] = field(default_factory=dict)   # slot -> {status, reason} (vehicle mount check: MOUNT_EXCEPTIONS_FILE; the OR68 has none)
    ultrasonics: Dict[str, tuple] = field(default_factory=dict)       # slot -> (Mount, UltrasonicSpec)
    simulation_exceptions: dict = field(default_factory=dict)         # parts a simulation run hides, with the reason

    @property
    def selectable(self) -> Dict[str, Mount]:
        """Everything a user can click: the rig's sensor mounts and, for information only, the ultrasonic heads (they cannot carry a rig sensor)."""
        return {**self.mounts, **{k: m for k, (m, _spec) in self.ultrasonics.items()}}

    # ------------------------------------------------------------------ loading
    @classmethod
    def from_pin(cls, pin) -> "VehicleRelease":
        rel = cls.load(pin.checkout, pin.data_dir)
        rel.name = pin.display_name
        return rel

    @classmethod
    def load(cls, root, data_dir=None) -> "VehicleRelease":
        """data_dir: the vehicle's package data folder (from_pin passes the pin's). Without it: the OR68 v0.2.0's
        (DEFAULT_DATA_REL); if one of its files is missing, FileNotFoundError names it. No other vehicle is used instead."""
        root = Path(root)
        if data_dir:
            data = Path(data_dir)
        else:
            data = root / DEFAULT_DATA_REL
            missing = [str(data / f) for f in DEFAULT_DATA_FILES if not (data / f).is_file()]
            if missing:
                raise FileNotFoundError(f"vehicle {DEFAULT_VEHICLE} (no vehicle was named): missing " + ", ".join(missing)
                                        + "; no other vehicle is loaded in its place")
        if not (data / "frames.json").is_file():
            raise FileNotFoundError(f"not a vehicle release checkout (no {data}/frames.json): {root}")
        rel = cls(root=root)
        rel.frames = {f["name"]: f for f in json.loads((data / "frames.json").read_text())["frames"]}
        rel.geometry = json.loads((data / "geometry.json").read_text()) if (data / "geometry.json").is_file() else {}
        meta = json.loads((data / "mounts.json").read_text())["mounts"] if (data / "mounts.json").is_file() else {}
        for name in sorted(rel.frames):
            if not name.endswith("_slot"):
                continue
            cat = category_of(name)
            if cat is None:
                continue
            t, q = rel.pose_in_base(name)
            m = meta.get(name, {})
            rel.mounts[name] = Mount(
                slot_id=name, category=m.get("category", cat), region=m.get("region", REGIONS.get(name[0], "Other")),
                human_name=m.get("human_name") or rel._derived_name(name, cat),
                usd_path=rel.frames[name].get("usd_path", ""), translation_m=t, quaternion_wxyz=q,
                status=m.get("status", "unknown"))
        cat = {s["id"].lower() + "_slot": s for s in json.loads((data / "sensors.json").read_text())["sensors"]} if (data / "sensors.json").is_file() else {}
        for name, m in meta.items():
            if m.get("category") == "ultrasonic" and name in rel.frames and "min_range_m" in cat.get(name, {}):
                s, (t, q) = cat[name], rel.pose_in_base(name)
                rel.ultrasonics[name] = (Mount(slot_id=name, category="ultrasonic", region=m.get("region", "Other"), human_name=m.get("human_name", name),
                                               usd_path=m.get("usd_path", ""), translation_m=t, quaternion_wxyz=q, status=m.get("status", "unknown")),
                                         UltrasonicSpec(min_m=float(s["min_range_m"]), max_m=float(s["max_range_m"]), rate_hz=float(s["rate_hz"])))
        if (data / "simulation_exceptions.json").is_file():
            rel.simulation_exceptions = json.loads((data / "simulation_exceptions.json").read_text())
        if (data / MOUNT_EXCEPTIONS_FILE).is_file():          # optional: the vehicle's documented blind mounts
            rel.mount_exceptions = json.loads((data / MOUNT_EXCEPTIONS_FILE).read_text()).get("exceptions", {})
        if (data / "dynamics.json").is_file():
            d = json.loads((data / "dynamics.json").read_text())
            for k, v in d.get("quantities", {}).items():
                rel.dynamics[k] = Quantity(k, v.get("value"), v.get("unit", ""), v.get("status", "ESTIMATE"),
                                           v.get("source", ""))
        return rel

    # ------------------------------------------------------------------ frames
    def pose_in_base(self, name: str):
        """(translation, quaternion) of a frame in ``base_link`` by composing the frames.json tree."""
        if name == "base_link":
            return (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)
        f = self.frames[name]
        t = tuple(f["transform"]["translation_m"]); q = tuple(f["transform"]["quaternion_wxyz"])
        if f["parent"] is None:
            return t, q
        pt, pq = self.pose_in_base(f["parent"])
        rt = fr.rotate(pq, t)
        return (pt[0] + rt[0], pt[1] + rt[1], pt[2] + rt[2]), fr.normalize(fr.multiply(pq, q))

    def _module_mount(self, name: str) -> str:
        p = self.frames[name]["parent"]
        while p and not p.endswith("_module_mount"):
            p = self.frames[p]["parent"]
        return p or ""

    def _derived_name(self, slot: str, cat: str) -> str:
        mm = self._module_mount(slot).replace("_module_mount", "")
        place = {"roof": "Roof", "left_pillar": "Left pillar", "right_pillar": "Right pillar"}.get(
            mm, mm.replace("_", " ").capitalize())
        extra = ""
        m = re.search(r"_(cam|rad|lidar)(\d+)?(?:_(lh|rh))?_slot$", slot)
        if m and m.group(2):
            extra = f" {m.group(2)}"
        if m and m.group(3):
            extra += " (left)" if m.group(3) == "lh" else " (right)"
        return f"{place} {CATEGORY_LABEL[cat]}{extra}"

    # ------------------------------------------------------------------ dynamics
    def estimates_in_use(self) -> List[dict]:
        """Every dynamics quantity flagged ESTIMATE, for warnings, run manifests and the Studio status bar."""
        return [dict(name=q.name, value=q.value, unit=q.unit, source=q.source)
                for q in self.dynamics.values() if q.status.upper() == "ESTIMATE"]

    def mounts_by_category(self, category: str) -> List[Mount]:
        return [m for m in self.mounts.values() if m.category == category]
