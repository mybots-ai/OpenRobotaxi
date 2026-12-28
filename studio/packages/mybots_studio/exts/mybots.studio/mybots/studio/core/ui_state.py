"""Pure UI state of the redesigned Studio (docs/ui/UI_REDESIGN_PROTOTYPE.md sections 3-5). No omni import.

- ``UiPrefs``: per-user panel sizes, collapsed flags, bottom tab, table sort / filter, animations on/off, display
  lighting wish, last view, camera follows the selection. Stored in the Studio's own file ``workspace/studio_ui/prefs-<user>.json`` (written
  atomically). Kit persistent settings are off on purpose (packages/mybots_studio/apps/mybots.studio.app.kit:52) and
  global Kit config is never written.
- ``UndoStack``: rig snapshots (``Rig.to_dict``) before / after each edit, with a label. Restored through
  ``AppState.restore_rig_dict``. View state is not in the stack, on purpose.
- Mount table logic: rows (icon category, mount, sensor, rate with unit, status), filter and sort.
- Motion: ``Tween`` / ``Animator`` (durations clamped to 100-250 ms, instant when animations are off) and
  ``CameraMove`` (eye / target ease-out with ``cancel()``), driven later by the app update stream (omni.ui has no
  animation engine).
"""
from __future__ import annotations

import copy
import getpass
import json
import math
import os
import re
import tempfile
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Tuple

# ======================================================================================================== prefs
PREFS_VERSION = 1
PREFS_DIR = ("workspace", "studio_ui")
PANELS = ("left", "right", "bottom")
PANEL_LIMITS = {"left": (240, 560), "right": (240, 560), "bottom": (160, 600)}       # px (design doc 3)
PANEL_DEFAULT = {"left": 320, "right": 420, "bottom": 260}
PANEL_COLLAPSED = frozenset({"bottom"})                    # collapsed on first start (second fix round 2026-12-19)
BOTTOM_TABS = ("live", "side", "problems", "log")
VIEWS = ("front", "side", "top", "3d")
SORT_KEYS = ("icon", "mount", "sensor", "rate", "status")
CHIPS_FIXED = ("has_sensor", "has_problems")
SENSOR_CHIP_TYPES = ("camera", "lidar", "ultrasonic_acoustic", "radar", "ultrasonic")


def _user_slug(user: Optional[str] = None) -> str:
    try:
        u = user if user is not None else getpass.getuser()
    except Exception:                                      # noqa: BLE001  (no login name: one shared file)
        u = "default"
    u = re.sub(r"[^A-Za-z0-9_.-]", "_", u or "default")[:64]
    return u.strip(".") or "default"


PREFS_ENV = "MYBOTS_STUDIO_UI_PREFS"


def prefs_path(repo: Path, user: Optional[str] = None, env: Optional[dict] = None) -> Path:
    """The Studio's own per-user UI settings file: <repo>/workspace/studio_ui/prefs-<user>.json, or the file named by
    ``MYBOTS_STUDIO_UI_PREFS`` (GPU jobs: a fresh file in their output folder, so before / after captures and FPS do
    not depend on, and do not overwrite, the operator's own prefs)."""
    e = os.environ if env is None else env
    if e.get(PREFS_ENV):
        return Path(e[PREFS_ENV]).expanduser()
    return Path(repo).joinpath(*PREFS_DIR) / f"prefs-{_user_slug(user)}.json"


def clamp_panel(name: str, px) -> int:
    """Clamped to PANEL_LIMITS. Raises ValueError for a value that is not a finite number (also inf / nan)."""
    lo, hi = PANEL_LIMITS[name]
    v = float(px)
    if not math.isfinite(v):
        raise ValueError(f"{px!r} is not a finite number of px")
    return int(max(lo, min(hi, round(v))))


@dataclass
class UiPrefs:
    # the bottom panel starts collapsed (second fix round 2026-12-19, item 3: open by default it took about half the
    # screen and was empty until a tab is used, out_2026-12-19/ui_compare/after/01_overview.png); a remembered
    # "collapsed": false in the prefs file still opens it, and choosing a tab opens it (BottomPanel.set_tab)
    panels: Dict[str, dict] = field(default_factory=lambda: {k: dict(size=PANEL_DEFAULT[k], collapsed=k in PANEL_COLLAPSED)
                                                             for k in PANELS})
    bottom_tab: str = "live"
    table: dict = field(default_factory=lambda: dict(sort_key="mount", ascending=True, flat=False, query="", chips=[]))
    animations: bool = True
    display_lighting: bool = False                         # D5: OFF by default; the guard switches it off anyway
    view: str = "3d"
    follow_selection: bool = True                         # selecting a mount moves the camera to it (stage 4)

    # ---- edits (clamped)
    def set_panel_size(self, name: str, px) -> int:
        self.panels[name]["size"] = clamp_panel(name, px)
        return self.panels[name]["size"]

    def set_collapsed(self, name: str, collapsed: bool):
        self.panels[name]["collapsed"] = bool(collapsed)

    # ---- (de)serialisation
    def to_dict(self) -> dict:
        return dict(version=PREFS_VERSION, panels=copy.deepcopy(self.panels), bottom_tab=self.bottom_tab,
                    table=copy.deepcopy(self.table), animations=self.animations, display_lighting=self.display_lighting,
                    view=self.view, follow_selection=self.follow_selection)

    @classmethod
    def from_dict(cls, d: dict, log: Callable[[str], None] = lambda m: None) -> "UiPrefs":
        """Unknown or bad values fall back to their defaults one by one (each logged); sizes are clamped."""
        p = cls()
        if not isinstance(d, dict) or d.get("version") != PREFS_VERSION:
            log(f"[ui-prefs] unknown prefs version {d.get('version') if isinstance(d, dict) else type(d).__name__}: defaults used")
            return p
        panels = d.get("panels")
        if panels is not None and not isinstance(panels, dict):
            log(f"[ui-prefs] panels: not an object ({type(panels).__name__}), defaults used")
            panels = {}
        for name in PANELS:
            src = (panels or {}).get(name)
            if src is None:
                continue
            if not isinstance(src, dict):
                log(f"[ui-prefs] panel {name}: not an object ({type(src).__name__}), default used")
                continue
            try:
                if "size" in src:
                    p.set_panel_size(name, src["size"])
            except (TypeError, ValueError, OverflowError):
                log(f"[ui-prefs] panel {name}: bad size {src.get('size')!r}, default used")
            if isinstance(src.get("collapsed"), bool):
                p.panels[name]["collapsed"] = src["collapsed"]
        if isinstance(d.get("bottom_tab"), str) and d["bottom_tab"] in BOTTOM_TABS:
            p.bottom_tab = d["bottom_tab"]
        if isinstance(d.get("view"), str) and d["view"] in VIEWS:
            p.view = d["view"]
        for k in ("animations", "display_lighting", "follow_selection"):
            if isinstance(d.get(k), bool):
                setattr(p, k, d[k])
        t = d.get("table") or {}
        if not isinstance(t, dict):
            log(f"[ui-prefs] table: not an object ({type(t).__name__}), defaults used")
            t = {}
        if isinstance(t.get("sort_key"), str) and t["sort_key"] in SORT_KEYS:
            p.table["sort_key"] = t["sort_key"]
        for k in ("ascending", "flat"):
            if isinstance(t.get(k), bool):
                p.table[k] = t[k]
        if isinstance(t.get("query"), str):
            p.table["query"] = t["query"][:200]
        if isinstance(t.get("chips"), list):
            p.table["chips"] = [c for c in t["chips"] if _valid_chip(c)]
        return p

    @classmethod
    def load(cls, path: Path, log: Callable[[str], None] = lambda m: None) -> "UiPrefs":
        path = Path(path)
        if not path.is_file():
            return cls()
        try:
            return cls.from_dict(json.loads(path.read_text()), log)
        except Exception as e:                             # noqa: BLE001  (a settings file must never stop the start)
            log(f"[ui-prefs] {path} could not be read ({type(e).__name__}: {e}): defaults used")
            return cls()

    def save(self, path: Path) -> Path:
        """Atomic write (temporary file in the same folder, then rename)."""
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        fd, tmp = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=str(path.parent))
        try:
            with os.fdopen(fd, "w") as fh:
                fh.write(json.dumps(self.to_dict(), indent=2, sort_keys=True) + "\n")
            os.replace(tmp, path)
        except BaseException:
            try:
                os.unlink(tmp)
            except OSError:
                pass
            raise
        return path


def _valid_chip(c) -> bool:
    return isinstance(c, str) and c not in COMING_CHIPS and (c in CHIPS_FIXED or (c.startswith("type:") and c[5:] in SENSOR_CHIP_TYPES))


# ======================================================================================================== undo / redo
UNDO_DEPTH = 200


@dataclass(frozen=True)
class UndoEntry:
    label: str
    before: dict
    after: dict


class UndoStack:
    """Linear history of rig snapshots. A new edit after an undo drops the redo branch."""

    def __init__(self, depth: int = UNDO_DEPTH):
        self.depth = int(depth)
        self._done: List[UndoEntry] = []
        self._undone: List[UndoEntry] = []

    def push(self, label: str, before: dict, after: dict) -> bool:
        if before == after:                                # nothing changed (a refused edit, a re-assign of the same)
            return False
        self._done.append(UndoEntry(label, copy.deepcopy(before), copy.deepcopy(after)))
        del self._done[:-self.depth]
        self._undone.clear()
        return True

    @property
    def can_undo(self) -> bool:
        return bool(self._done)

    @property
    def can_redo(self) -> bool:
        return bool(self._undone)

    @property
    def undo_label(self) -> Optional[str]:
        return self._done[-1].label if self._done else None

    @property
    def redo_label(self) -> Optional[str]:
        return self._undone[-1].label if self._undone else None

    def __len__(self):
        return len(self._done)

    def undo(self) -> Optional[UndoEntry]:
        """Moves one step back; the caller restores ``entry.before``."""
        if not self._done:
            return None
        e = self._done.pop()
        self._undone.append(e)
        return e

    def redo(self) -> Optional[UndoEntry]:
        """Moves one step forward; the caller restores ``entry.after``."""
        if not self._undone:
            return None
        e = self._undone.pop()
        self._done.append(e)
        return e

    def clear(self):
        self._done.clear()
        self._undone.clear()

    def rename(self, old: Optional[str], new: Optional[str]):
        """Save as: every snapshot that carries the rig name `old` carries `new` (an undo after Save as must not put
        the old name back into the new file). A snapshot with another name (an undoable rename edit) is kept."""
        for e in self._done + self._undone:
            for snap in (e.before, e.after):
                if snap.get("name") == old:
                    snap["name"] = new


def rig_snapshot(state) -> dict:
    return copy.deepcopy(state.rig.to_dict())


def record(stack: UndoStack, state, label: str, fn: Callable, *args, **kwargs):
    """Run one rig edit (an AppState command) and push its before / after snapshots. An edit that raises (refused by
    AppState) leaves the stack unchanged and re-raises."""
    before = rig_snapshot(state)
    result = fn(*args, **kwargs)
    stack.push(label, before, rig_snapshot(state))
    return result


def undo(stack: UndoStack, state) -> Optional[str]:
    """Undo the last edit on `state` (AppState.restore_rig_dict). Returns its label, or None when there is nothing to
    undo. A restore that fails leaves the history where it was."""
    e = stack.undo()
    if e is None:
        return None
    try:
        state.restore_rig_dict(e.before, f"Undo: {e.label}")
    except Exception:
        stack.redo()
        raise
    return e.label


def redo(stack: UndoStack, state) -> Optional[str]:
    e = stack.redo()
    if e is None:
        return None
    try:
        state.restore_rig_dict(e.after, f"Redo: {e.label}")
    except Exception:
        stack.undo()
        raise
    return e.label


EDIT_ACTIONS = ("assign", "rate", "remove", "rename")     # the AppState rig edits (S/core/state.py "rig" events)


def edit_label(state, detail: dict) -> str:
    """A short name for the undo / redo tooltip, e.g. 'assign OS1_REV7_128ch10hz1024res to Roof lidar'."""
    a, mount = detail.get("action"), detail.get("mount")
    sel = getattr(state.vehicle, "selectable", {}) or {}
    where = sel[mount].human_name if mount in sel else (mount or "")
    if a == "assign":
        s = state.sensor_on(mount) if mount else None
        return f"assign {(s.profile.get('name') if s else '') or detail.get('sensor', '')} to {where}"
    if a == "rate":
        s = state.sensor_on(mount) if mount else None
        hz = (s.params.get("rate_hz") if s else None)
        return f"rate {fmt_rate(hz) if hz is not None else ''} on {where}".replace("  ", " ")
    if a == "remove":
        return f"remove {detail.get('sensor', 'sensor')} from {where}"
    if a == "rename":
        return f"rename rig to {state.rig.name}"
    return str(a)


class UndoRecorder:
    """Undo / redo for every rig edit, whatever control made it: it listens to the AppState "rig" events and pushes
    the rig snapshots before / after each edit (EDIT_ACTIONS). Opening a rig (or a vehicle change, which opens a rig)
    clears the history; a save keeps it (a save is not an edit); an undo / redo ("restore") moves the reference
    snapshot without a new entry. ``undo()`` / ``redo()`` are what the top bar, the hotkeys and the Kit proof scripts
    call (tests/studio/ui_proof_ui_only.py uses ``ext.undo.undo()``)."""

    def __init__(self, state, stack: Optional[UndoStack] = None):
        self.state = state
        self.stack = stack if stack is not None else UndoStack()
        self._last = rig_snapshot(state)
        self.listeners: List[Callable[[], None]] = []
        state.subscribe(self._on_event)

    def _on_event(self, e):
        if e.kind != "rig":
            return
        a = e.detail.get("action")
        if a == "open":
            self.stack.clear()
            self._last = rig_snapshot(self.state)
        elif a in EDIT_ACTIONS:
            now = rig_snapshot(self.state)
            self.stack.push(edit_label(self.state, e.detail), self._last, now)
            self._last = now
        elif a == "restore":
            self._last = rig_snapshot(self.state)
        elif a == "save":                                  # a save is not an edit, but Save as renames the rig
            now = rig_snapshot(self.state)
            old, new = self._last.get("name"), now.get("name")
            if old != new:                                 # the history keeps the new name (the file is named by it)
                self.stack.rename(old, new)
            self._last = now
        else:                                              # open_refused: the rig did not change
            return
        for fn in list(self.listeners):
            fn()

    def undo(self) -> Optional[str]:
        return undo(self.stack, self.state)

    def redo(self) -> Optional[str]:
        return redo(self.stack, self.state)

    @property
    def can_undo(self) -> bool:
        return self.stack.can_undo

    @property
    def can_redo(self) -> bool:
        return self.stack.can_redo

    @property
    def undo_label(self) -> Optional[str]:
        return self.stack.undo_label

    @property
    def redo_label(self) -> Optional[str]:
        return self.stack.redo_label

    def __len__(self):
        return len(self.stack)


# ======================================================================================================== mount table
STATUS_ORDER = ("REFUSED", "error", "BLIND", "warning", "ok", "empty", "info only")
CATEGORY_ORDER = ("camera", "lidar", "ultrasonic", "radar")


@dataclass(frozen=True)
class MountRow:
    mount: str
    group: str
    human_name: str
    category: str                    # mount category (icon column)
    sensor_type: Optional[str]       # rig sensor type, None when the mount is empty
    sensor_id: Optional[str]
    sensor_name: str                 # display name of the chosen profile, "" when empty
    rate_hz: Optional[float]
    rate_source: str                 # where the rate comes from (tooltip)
    status: str                      # one of STATUS_ORDER
    status_text: str                 # the message behind the status (first refusal / error / warning / blind text)
    info_only: bool
    problems: int                    # errors + warnings of the sensor on the mount
    blind: bool = False              # BLIND in simulation (shown next to REFUSED / error too)

    @property
    def rate_text(self) -> str:
        return fmt_rate(self.rate_hz)

    @property
    def color_key(self) -> str:
        """The key of theme.SENSOR_COLOR: the sensor type, else the mount category."""
        return self.sensor_type or self.category


# Status column: status -> (icon name, label style name, word shown). Yellow only for warnings (warning, BLIND), red
# only for errors (error, REFUSED); the word is always written out, never only an icon.
STATUS_LOOK = {
    "REFUSED": ("status_refused", "error", "REFUSED"),
    "error": ("status_error", "error", "error"),
    "BLIND": ("status_blind", "blind", "BLIND"),             # Label::blind: the one BLIND colour (theme.BLIND_COLOR)
    "warning": ("status_warning", "warning", "warning"),
    "ok": ("status_ok", "ok", "ok"),
    "empty": (None, "muted", "empty"),
    "info only": ("status_info", "muted", "Coming in v0.3.0"),   # B4: radar mounts, ultrasonic heads (code unchanged)
}
# Icon column: the sensor type's icon (or the mount category's, when empty), tinted in its fixed colour.
ROW_ICON = {"camera": "sensor_camera", "lidar": "sensor_lidar",
            "ultrasonic_acoustic": "sensor_ultrasonic_acoustic", "radar": "sensor_radar_info",
            "ultrasonic": "sensor_ultrasonic_acoustic"}
TYPE_CHIPS = (("type:camera", "Camera"), ("type:lidar", "Lidar"), ("type:ultrasonic", "Ultrasonic"),
              ("type:radar", "Radar"))
# B4 (user 2026-12-24): these two filter buttons are drawn disabled ("Coming in v0.3.0"); a saved chip of them is
# dropped when the preferences load, and they can not be switched on
COMING_CHIPS = ("type:ultrasonic", "type:radar")
FLAG_CHIPS = (("has_sensor", "Has sensor"), ("has_problems", "Has problems"))
COLUMNS = (("icon", "Type"), ("mount", "Mount"), ("sensor", "Sensor"), ("rate", "Rate"), ("status", "Status"))

# Column widths of the mount table (fix round 2026-12-19, defect 6: mount names were cut, "Front c...amera",
# out_2026-12-17/ui_compare/after/02_mount_selected.png). The mount column gets the width of the longest mount name of
# the vehicle (the names are the table's key); the sensor column takes what is left (elided, full name in the tooltip
# and in the settings panel); the status column is as wide as the longest status shown, not a fixed 128 px. Text widths
# are ESTIMATES: BODY_CHAR_PX is measured on that screenshot (body text of the table: "Roof camera 1" 71 px = 5.46 px
# per character, "Left pill... camera" 5.38, "Roof lidar" 4.90, "Roof radar (left)" 4.71), rounded up to 5.6. Room:
# the old mount label was about 80 px wide and the old status column 128 px; the longest OR68 name, "Front centre
# ultrasonic" (23 characters), needs 129 + 8 px, paid for by the status column (about 69 px for "info only"). NOT
# CONFIRMED until the new screenshots.
BODY_CHAR_PX = 5.6
MOUNT_COL_PX = (80, 150)            # min, max
STATUS_COL_PX = (56, 128)           # min, max (128 = the former fixed width)
STATUS_ICON_PX, COL_GAP_PX = 14, 4
# Second fix round 2026-12-19 (item 3): the sensor column was cut to "Rea..455" (out_2026-12-19/ui_compare/after/
# 02_mount_selected.png: about 50 px). The rate column was a fixed 64 px for "10 Hz" (5 characters, 28 px): it is now
# as wide as the longest rate text shown (+ a gap), clamped to RATE_COL_PX, and the gap after it is s1 (4 px), not
# s2 (8 px): about 28 px more for the sensor column. ESTIMATE (BODY_CHAR_PX); NOT CONFIRMED until the new screenshots.
RATE_COL_PX = (40, 64)              # min ("Rate" header + sort icon), max (the former fixed width)


def text_px(text: str, char_px: float = BODY_CHAR_PX) -> int:
    return int(math.ceil(len(text or "") * char_px))


def mount_col_px(rows: Iterable["MountRow"]) -> int:
    """Width of the mount column: the longest mount name (+ a gap), clamped to MOUNT_COL_PX."""
    want = max((text_px(r.human_name) for r in rows), default=0) + 2 * COL_GAP_PX
    return int(max(MOUNT_COL_PX[0], min(MOUNT_COL_PX[1], want)))


def rate_col_px(rows: Iterable["MountRow"]) -> int:
    """Width of the rate column: the longest rate text (always with its unit; '-' when empty) + a gap, clamped."""
    want = max((text_px(r.rate_text) for r in rows), default=0) + 2 * COL_GAP_PX
    return int(max(RATE_COL_PX[0], min(RATE_COL_PX[1], want)))


def status_col_px(rows: Iterable["MountRow"]) -> int:
    """Width of the status column: icon + the longest status word shown (+ 'BLIND' next to it when both apply),
    clamped to STATUS_COL_PX."""
    want = 0
    for r in rows:
        w = STATUS_ICON_PX + COL_GAP_PX + text_px(STATUS_LOOK[r.status][2])
        if r.blind and r.status != "BLIND":
            w += COL_GAP_PX + text_px("BLIND")
        want = max(want, w)
    want = max(want, text_px("Status") + STATUS_ICON_PX + COL_GAP_PX)   # the header and its sort arrow
    return int(max(STATUS_COL_PX[0], min(STATUS_COL_PX[1], want)))


# Third round (user decision 2026-12-19, verbatim: "Sensor column wide enough for full names (or a tooltip with the
# full name)"). Chosen: keep the panel width, the full name in the ROW's tooltip. Why:
# - Width: the longest OR68 rig name "OS1_REV7_128ch10hz1024res" (25 characters) needs about 25 x BODY_CHAR_PX + gap
#   = 148 px (ESTIMATE), "RealSense D455" about 87 px; the sensor column measured about 60 px in
#   out_2026-12-19b/ui_compare/after/02_mount_selected.png (left panel 325 px, the 1920 px first start). Room for the
#   full names needs a left panel of about 415 px (ESTIMATE): that breaks the first-start rule "3D view about 60 %"
#   (core/ui_shell.DEFAULT_FRACTION, tests/unit/test_ui_shell.py) and at the 1440 px desktop the first-start panel is
#   245 px. Taking the room from the mount column cuts the mount names again (fix round defect 6).
# - Tooltip: the sensor label had a tooltip, but the row's InvisibleButton lies on top of the content and takes the
#   mouse (ui/widgets.click_row), so that tooltip is not expected to open (UNKNOWN until a Kit run). The full name now
#   goes into the row button's own tooltip, which opens beside the panel (tooltip_beside_px), for every row with a sensor.
# The sensor column still grows with the panel (it takes the rest): dragging the left panel wider shows more of the name.


def row_tooltip(r: "MountRow") -> str:
    """The row's tooltip: the full sensor name (the profile's display name, as the sensor column shows it) and the rig
    sensor id when a sensor is on the mount, then the status message for a problem status; "" for an empty mount
    without a problem."""
    lines = []
    if r.sensor_id:
        lines.append(f"Sensor: {r.sensor_name or '-'} (rig sensor {r.sensor_id})")
    if r.status in ("REFUSED", "error", "BLIND", "warning") and r.status_text:
        lines.append(f"{r.status}: {r.status_text}")
    return "\n".join(lines)


def toggle_sort(table_prefs: dict, key: str) -> dict:
    """Header click: the same column flips the direction, another column sorts ascending."""
    if key not in SORT_KEYS:
        raise KeyError(key)
    if table_prefs.get("sort_key") == key:
        table_prefs["ascending"] = not table_prefs.get("ascending", True)
    else:
        table_prefs["sort_key"], table_prefs["ascending"] = key, True
    return table_prefs


def toggle_chip(table_prefs: dict, chip: str) -> dict:
    chips = [c for c in (table_prefs.get("chips") or []) if c not in COMING_CHIPS]
    if chip in COMING_CHIPS:                            # B4: disabled filters can not be switched on
        table_prefs["chips"] = chips
        return table_prefs
    if not _valid_chip(chip):
        raise KeyError(chip)
    table_prefs["chips"] = [c for c in chips if c != chip] if chip in chips else chips + [chip]
    return table_prefs


def shown_order(groups: Sequence[Tuple[str, List["MountRow"]]]) -> List[str]:
    """The mount ids in the order the table shows them (Up / Down)."""
    return [r.mount for _t, rows in groups for r in rows]


def fmt_rate(hz: Optional[float]) -> str:
    """'10 Hz', '12.5 Hz'; '-' when there is no rate (empty mount). A number never appears without its unit.
    ASCII '-', not U+2014: the UI font has no em dash and drew it as '?' (second fix round 2026-12-19, item 3;
    out_2026-12-19/ui_compare/after/01_overview.png, the empty rows)."""
    if hz is None:
        return "-"
    return f"{float(hz):g} Hz"


def status_of(state, mount: str) -> Tuple[str, str]:
    """(status, text). Precedence REFUSED > error > BLIND > warning > ok > empty > info only. REFUSED is put before
    error (the design doc listed error first) because a REFUSED type is also a validation error and the word REFUSED
    must stay visible."""
    if state.is_info_only(mount):
        return "info only", ""
    s = state.sensor_on(mount)
    issues = state.issues_for(mount) if s else []
    blind = state.is_blind(mount)
    from .sensor_words import blind_text, developer      # S4 / S39: the mount's name (raw message: Developer mode)
    blind_words = blind_text(state, mount, developer(state)) if blind else ""
    also = f" | BLIND: {blind_words}" if blind else ""     # the table also shows the word BLIND
    from .plain_words import issue_text                 # P18: every level in the Studio's wording, not warnings only
    refused = [i for i in issues if i.code.endswith("_unsupported")]
    if refused:
        return "REFUSED", issue_text(refused[0], state) + also
    errs = [i for i in issues if i.level == "error"]
    if errs:
        return "error", issue_text(errs[0], state) + also
    if blind:
        return "BLIND", blind_words
    warns = [i for i in issues if i.level == "warning"]
    if warns:
        return "warning", issue_text(warns[0], state)
    return ("ok", "") if s else ("empty", "")


def _profile_name(state, s) -> str:
    p = state.profile_of(s)
    if p is not None:
        from .catalogue import sensor_label             # "microScan3 - Profile06_..." (user 2026-12-24)
        return sensor_label(p, p.display_name or p.name)
    return s.profile.get("name", "")


def _rate(state, mount: str, s) -> Tuple[Optional[float], str]:
    us = (getattr(state.vehicle, "ultrasonics", None) or {}).get(mount)
    if us is not None:                                     # ultrasonic heads: the vehicle's rate, named as such
        return float(us[1].rate_hz), "OR68 vehicle data (sensors.json rate_hz), not an NVIDIA value"
    if s is None:
        return None, ""
    from mybots_runtime.rig.validate import sensor_rate_hz
    p = state.profile_of(s)
    if "rate_hz" in s.params:
        src = "rig (params.rate_hz)"
    elif p is not None and getattr(p, "rate_hz", None):
        src = f"profile {p.name} (profile table)"
    else:
        src = "runtime default (no rate in the rig or the profile)"
    return sensor_rate_hz(s, state.profiles), src


def mount_rows(state) -> List[MountRow]:
    """Every selectable mount as a table row, in the group order of AppState.mount_groups (ultrasonic group naming
    unchanged)."""
    rows = []
    for title, ms in state.mount_groups(""):
        for mid, m in ms:
            s = state.sensor_on(mid)
            status, text = status_of(state, mid)
            hz, src = _rate(state, mid, s)
            issues = state.issues_for(mid) if s else []
            rows.append(MountRow(mount=mid, group=title, human_name=m.human_name, category=m.category,
                                 sensor_type=s.type if s else None, sensor_id=s.id if s else None,
                                 sensor_name=_profile_name(state, s) if s else "", rate_hz=hz if (s or hz) else None,
                                 rate_source=src, status=status, status_text=text, info_only=state.is_info_only(mid),
                                 problems=len(issues), blind=bool(state.is_blind(mid))))
    return rows


def filter_rows(rows: Iterable[MountRow], query: str = "", chips: Sequence[str] = ()) -> List[MountRow]:
    """Text filter (mount id, mount name, sensor id, sensor name; case-insensitive) and chips: 'type:<t>' (sensor type
    or mount category; several type chips combine with OR), 'has_sensor', 'has_problems' (AND with the rest)."""
    q = (query or "").strip().lower()
    types = {c[5:] for c in chips if c.startswith("type:") and c not in COMING_CHIPS}   # B4: never a disabled filter
    out = []
    for r in rows:
        if q and not any(q in (v or "").lower() for v in (r.mount, r.human_name, r.sensor_id, r.sensor_name)):
            continue
        if types and not ({r.sensor_type, r.category} & types):
            continue
        if "has_sensor" in chips and r.sensor_type is None:
            continue
        if "has_problems" in chips and r.status not in ("REFUSED", "error", "warning", "BLIND"):
            continue
        out.append(r)
    return out


def sort_rows(rows: Iterable[MountRow], key: str = "mount", ascending: bool = True) -> List[MountRow]:
    """Stable sort by a column. Rows with no value (no sensor, no rate) always go last, in both directions."""
    if key not in SORT_KEYS:
        raise KeyError(key)
    rows = list(rows)

    def k(r):
        if key == "icon":
            c = r.sensor_type or r.category
            base = c if c in CATEGORY_ORDER else ("ultrasonic" if c.startswith("ultrasonic") else c)
            return (CATEGORY_ORDER.index(base) if base in CATEGORY_ORDER else len(CATEGORY_ORDER), c)
        if key == "mount":
            return (r.human_name.lower(), r.mount)
        if key == "sensor":
            return (r.sensor_name.lower(), r.sensor_id or "")
        if key == "rate":
            return r.rate_hz
        return STATUS_ORDER.index(r.status)

    present = [r for r in rows if not ((key == "sensor" and r.sensor_type is None) or (key == "rate" and r.rate_hz is None))]
    missing = [r for r in rows if r not in present]
    return sorted(present, key=k, reverse=not ascending) + missing


def table(state, query: str = "", chips: Sequence[str] = (), sort_key: str = "mount", ascending: bool = True,
          flat: bool = False) -> List[Tuple[str, List[MountRow]]]:
    """Grouped (or flat) filtered and sorted rows. Groups keep their order and drop out when empty after filtering."""
    rows = filter_rows(mount_rows(state), query, chips)
    if flat:
        return [("", sort_rows(rows, sort_key, ascending))]
    out = []
    for title, _ms in state.mount_groups(""):
        g = [r for r in rows if r.group == title]
        if g:
            out.append((title, sort_rows(g, sort_key, ascending)))
    return out


# ======================================================================================================== motion
MOTION_MIN_S, MOTION_MAX_S = 0.100, 0.250


def clamp_duration(seconds: float) -> float:
    return max(MOTION_MIN_S, min(MOTION_MAX_S, float(seconds)))


def ease_out_cubic(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return 1.0 - (1.0 - t) ** 3


def linear(t: float) -> float:
    return max(0.0, min(1.0, t))


EASES = {"out_cubic": ease_out_cubic, "linear": linear}


def _lerp(a, b, u):
    if isinstance(a, (tuple, list)):
        return tuple(x + (y - x) * u for x, y in zip(a, b))
    return a + (b - a) * u


class Tween:
    """One value (float or tuple) from start to end. With animations off it is instant (done at once, value = end).
    ``cancel()`` stops where it is (the value stays)."""

    def __init__(self, start, end, duration: float, ease: str = "out_cubic", enabled: bool = True):
        self.start, self.end = start, end
        self.duration = clamp_duration(duration)
        self.ease = EASES[ease]
        self.t = 0.0
        self.cancelled = False
        self.value = start
        if not enabled:
            self.t, self.value = self.duration, end

    @property
    def done(self) -> bool:
        return self.cancelled or self.t >= self.duration

    def step(self, dt: float):
        if self.done:
            return self.value
        self.t = min(self.duration, self.t + max(0.0, float(dt)))
        self.value = self.end if self.t >= self.duration else _lerp(self.start, self.end, self.ease(self.t / self.duration))
        return self.value

    def cancel(self):
        self.cancelled = True


class Animator:
    """Running tweens by key. Starting a tween on a key replaces (interrupts) the one running there. The Kit driver
    subscribes to the update stream only while ``not idle`` and calls ``tick(dt)``."""

    def __init__(self):
        self._tweens: Dict[str, Tuple[Tween, Optional[Callable]]] = {}

    def start(self, key: str, tween: Tween, apply: Optional[Callable] = None) -> Tween:
        self._tweens[key] = (tween, apply)
        if tween.done and apply is not None:              # instant (animations off): applied at once
            apply(tween.value)
            del self._tweens[key]
        return tween

    def cancel(self, key: str):
        t = self._tweens.pop(key, None)
        if t:
            t[0].cancel()

    @property
    def idle(self) -> bool:
        return not self._tweens

    def value(self, key: str):
        """The current value of the tween running on `key`, or None (a new tween starts from here, no jump)."""
        t = self._tweens.get(key)
        return t[0].value if t else None

    def running(self) -> Tuple[str, ...]:
        return tuple(self._tweens)

    def tick(self, dt: float) -> Dict[str, object]:
        out = {}
        for key, (tw, apply) in list(self._tweens.items()):
            v = tw.step(dt)
            out[key] = v
            if apply is not None:
                apply(v)
            if tw.done:
                self._tweens.pop(key, None)
        return out


# carb.input event names (/opt/IsaacSim/kit/kernel/py/carb/input.pyi: KeyboardEventType :677-687, MouseEventType
# :1106-1124). Any key press, mouse button press or wheel cancels a camera move; plain mouse movement does not.
CANCEL_INPUTS = frozenset({"KEY_PRESS", "LEFT_BUTTON_DOWN", "MIDDLE_BUTTON_DOWN", "RIGHT_BUTTON_DOWN", "SCROLL"})
NON_CANCEL_INPUTS = frozenset({"MOVE", "KEY_RELEASE", "KEY_REPEAT", "CHAR", "LEFT_BUTTON_UP", "MIDDLE_BUTTON_UP",
                               "RIGHT_BUTTON_UP"})


def cancels(event_type_name: str) -> bool:
    return event_type_name in CANCEL_INPUTS


Vec3 = Tuple[float, float, float]


class CameraMove:
    """Viewport camera eye and target from the current view to a framing of a mount (ease-out, 250 ms by default).
    Each tick the caller writes the camera (scene_setup.frame_camera, session layer). ``cancel()`` (any user input)
    stops where it is; with animations off the move ends at once."""

    def __init__(self, eye0: Vec3, target0: Vec3, eye1: Vec3, target1: Vec3, duration: float = MOTION_MAX_S,
                 enabled: bool = True):
        self._eye = Tween(tuple(map(float, eye0)), tuple(map(float, eye1)), duration, "out_cubic", enabled)
        self._tgt = Tween(tuple(map(float, target0)), tuple(map(float, target1)), duration, "out_cubic", enabled)

    @property
    def done(self) -> bool:
        return self._eye.done

    @property
    def cancelled(self) -> bool:
        return self._eye.cancelled

    @property
    def pose(self) -> Tuple[Vec3, Vec3]:
        return self._eye.value, self._tgt.value

    def step(self, dt: float) -> Tuple[Vec3, Vec3]:
        if not self.done:
            self._eye.step(dt)
            self._tgt.step(dt)
        return self.pose

    def cancel(self):
        self._eye.cancel()
        self._tgt.cancel()

    def on_input(self, event_type_name: str) -> bool:
        """Feed a carb.input event type name; True if it cancelled the move."""
        if not self.done and cancels(event_type_name):
            self.cancel()
            return True
        return False
