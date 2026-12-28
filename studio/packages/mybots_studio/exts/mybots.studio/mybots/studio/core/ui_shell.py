"""Pure logic of the shared Studio shell (docs/ui/UI_REDESIGN_PROTOTYPE.md sections 3, 3.1 and 3.6). No omni import.

- Layout (D2 Option A): the viewport is docked once at start-up and never resized; the left panel, the right panel and
  the bottom panel are overlay panels over it. Sizes come from ``UiPrefs`` (clamped to ``PANEL_LIMITS``); a collapsed
  panel is a rail. ``fit`` shrinks what is drawn (never what is stored) so that the 3D view keeps a minimum size.
- Top bar: screen icons, the Sensors validation dot (as ``views.Stepper``, ``S/views.py:93-96``), rig status.
- Bottom panel: tab titles with counts, Problems rows (clicking a row selects its sensor's mount), Log rows (severity
  and text filter), the text of the Live view tab.
"""
from __future__ import annotations

import re
from dataclasses import dataclass
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

from .plain_words import issue_text, shown_level
from .ui_state import PANEL_LIMITS, PANELS, clamp_panel

# ======================================================================================================== layout
RAIL_PX = 28                         # a collapsed side panel (theme SIZE["rail"])
TAB_BAR_PX = 36                      # a collapsed bottom panel keeps its tab bar (theme SIZE["tab_bar"]); UI pass:
                                     # 36 px, the user's bottom tab height (was 32; look only, the lead's 6a)
RAIL = {"left": RAIL_PX, "right": RAIL_PX, "bottom": TAB_BAR_PX}
SPLITTER_PX = 6                      # theme SIZE["splitter"]
MIN_CENTER_W, MIN_CENTER_H = 360, 200    # the 3D view never gets smaller than this (px) when panels are drawn
# First start (no prefs file) and "Reset layout": the side panels take about 45 % of the viewport width, so the 3D view
# is about 55 % (tests/unit/test_ui_shell.py keeps it within 55-65 %). UI pass step B (the user's 3.7, "side panels
# about 432 px wide"): the left panel 0.215 (413 px at 1920; was 0.17, 326 px, too narrow for the mount table at 18 px
# text), the right panel unchanged (442 px); 0.22 would leave the 3D view 54.99 % at 1464 px.
DEFAULT_FRACTION = {"left": 0.215, "right": 0.23, "bottom": 0.28}


def default_sizes(viewport_w: float, viewport_h: float) -> Dict[str, int]:
    """Sizes for a first start, from the viewport size at start-up (clamped to PANEL_LIMITS)."""
    dim = {"left": viewport_w, "right": viewport_w, "bottom": viewport_h}
    return {k: clamp_panel(k, DEFAULT_FRACTION[k] * float(dim[k])) for k in PANELS}


def drag_size(name: str, size0: float, dx: float = 0.0, dy: float = 0.0) -> int:
    """New size of a panel while its splitter is dragged by (dx, dy) px from where the drag started. The left panel
    grows to the right, the right panel to the left, the bottom panel upwards. Clamped to PANEL_LIMITS."""
    delta = {"left": dx, "right": -dx, "bottom": -dy}[name]
    return clamp_panel(name, float(size0) + float(delta))


def fit(sizes: Dict[str, int], collapsed: Dict[str, bool], viewport_w: float, viewport_h: float) -> Dict[str, int]:
    """What is drawn: collapsed panels are rails; when the open panels would leave the 3D view smaller than
    MIN_CENTER_W x MIN_CENTER_H, they are shrunk proportionally (never below the rail). The stored sizes are not
    changed. Returns left, right, bottom and the resulting centre width / height."""
    out = {k: (RAIL[k] if collapsed.get(k) else int(sizes[k])) for k in PANELS}
    room_w = float(viewport_w) - MIN_CENTER_W - 2 * SPLITTER_PX
    open_side = [k for k in ("left", "right") if not collapsed.get(k)]
    fixed = sum(out[k] for k in ("left", "right") if collapsed.get(k))
    want = sum(out[k] for k in open_side)
    if open_side and want + fixed > room_w:
        f = max(0.0, room_w - fixed) / want
        for k in open_side:
            out[k] = max(RAIL_PX, int(out[k] * f))
    room_h = float(viewport_h) - MIN_CENTER_H - SPLITTER_PX
    if not collapsed.get("bottom") and out["bottom"] > room_h:
        out["bottom"] = max(RAIL["bottom"], int(room_h))
    out["center_w"] = int(max(0.0, viewport_w - out["left"] - out["right"] - 2 * SPLITTER_PX))
    out["center_h"] = int(max(0.0, viewport_h - out["bottom"] - SPLITTER_PX))
    return out


# 3A (owner message 14; the lead's round-2 brief item 7 and his message of 2026-12-26 11:20 PM): the 3D view's least
# share between the side panels. The lead's "about 40 %" is 35 % here, so that every size where everything fits today
# keeps both side panels (the closest: 1420x686 and 1440x776 at 100 % after a first start at 1920x1080, 36.5 % and
# 37.4 %; 1600x900 at 125 %, 37.7 %; 1920x1080 at 150 %, 38.2 %), while Developer mode switched on after a first start
# at 1920x1080 (the panels kept at 413 / 442 in a 1293 px view: 30-33 %, the lead's Recordings case) is not.
CENTER_SHARE = 0.35


def center_need(viewport_w: float) -> float:
    """3A: the width the 3D view needs between the side panels: MIN_CENTER_W, and CENTER_SHARE of a wide viewport."""
    return max(float(MIN_CENTER_W), CENTER_SHARE * float(viewport_w))


def one_at_a_time(viewport_w: float, left_w: float, right_w: float) -> bool:
    """3A: both side panels, at the widths they are drawn at (never narrower than their content and the scroll bar,
    the right one than its page and the bar: ui/layout.StudioLayout._draw), and the 3D view's need (center_need) do
    not fit the viewport width: then only one side panel is open at a time."""
    return float(left_w) + float(right_w) + 2 * SPLITTER_PX + center_need(viewport_w) > float(viewport_w)


def side_cap(viewport_w: float) -> int:
    """Bug 63: the widest a side panel is drawn while the other is its rail: the viewport less that rail and the two
    splitters, so the rail that opens the other panel stays on screen. Wider content scrolls sideways in the panel."""
    return int(max(float(RAIL_PX), float(viewport_w) - RAIL_PX - 2 * SPLITTER_PX))


def side_panel_height(drawn: Dict[str, int], viewport_h: float) -> int:
    """Height (px) of a side overlay panel as drawn: the viewport minus the bottom panel and its splitter (ui/layout.py
    builds the side panels in the row above them). 0 when the viewport size is not known yet."""
    if viewport_h <= 0:
        return 0
    return int(max(0.0, float(viewport_h) - float(drawn.get("bottom", 0)) - SPLITTER_PX))


PANEL_TITLES = {
    "left": {"Vehicle": "Vehicle and rigs", "Sensors": "Mounts", "Coverage": "Mounts", "Rig": "Rigs", "Drive": "Rig",
             "Recordings": "Recordings", "Calibration": "Rig"},
    "right": {"Vehicle": "Vehicle", "Sensors": "Sensor settings", "Coverage": "Coverage", "Rig": "Rig",
              "Drive": "Drive", "Recordings": "Recording", "Calibration": "Calibration room"},
    "bottom": {},
}


def panel_title(side: str, step: str) -> str:
    return PANEL_TITLES[side].get(step, step)


# ======================================================================================================== top bar
STEP_ICONS = {"Vehicle": "screen_vehicle", "Sensors": "screen_sensors", "Coverage": "screen_coverage",
              "Rig": "screen_rig", "Drive": "screen_drive", "Recordings": "screen_recordings",
              "Calibration": "screen_calibration"}


def step_dot(state, step: str) -> Optional[str]:
    """The status dot of a screen pill: Sensors "error" / "warning" / "ok" from the rig validation (it points to the
    screen); the other screens none. B3 (user 2026-12-24): the Vehicle dot was always "ok" and said nothing; dropped."""
    if step == "Sensors":                    # screen fix 4: a blind mount that refuses the run counts as an error
        from .plain_words import shown_counts
        ne, nw = shown_counts(state)
        return "error" if ne else ("warning" if nw else "ok")
    return None


def step_dot_tooltip(state, step: str) -> str:
    if step == "Sensors":
        from .plain_words import shown_counts
        ne, nw = shown_counts(state)
        return f"Rig validation: {ne} error{'s' if ne != 1 else ''}, {nw} warning{'s' if nw != 1 else ''}"
    return ""


def problem_counts(state) -> Tuple[int, int]:
    """(errors, warnings) as the Problems list counts them (problem_rows): the rig validation AND a refused rig file
    or vehicle change (P6, brand pass part B: the counts said 0 errors while Problems showed one). Every "N errors" /
    "N warnings" count of both UIs uses it."""
    return counts(problem_rows(state))


SIM_REFUSED_LINE = "Simulation refused: see the Rig screen and the Problems tab"
# screen fix 5 (2026-12-25): the status strip pointed to the Rig screen for a problem on Sensors too
DRIVE_UNAVAILABLE = "Drive unavailable: see the Problems tab"


def runtime_tone(state, text: str, blocked: bool) -> str:
    """Screen fix 5: the tone of the status strip's runtime line. The Drive-unavailable line is red while an error
    blocks the run (problem_counts, as the top bar counts it), else yellow; any other line as before (yellow while the
    run is refused, muted otherwise)."""
    if text == DRIVE_UNAVAILABLE:
        return "error" if problem_counts(state)[0] else "warning"
    return "warning" if blocked else "muted"


def problem_summary(state) -> List[Tuple[str, str]]:
    """B3 (user 2026-12-24): the one main place for problems, the top-bar count. [(text, kind)] with kind "error" /
    "warning", or [("No problems", "none")]. It counts the Problems list (problem_rows: a refused rig file and a
    refused vehicle change too), the same N as the Problems (N) tab; one click opens that tab."""
    from .plain_words import count_text
    ne, nw = problem_counts(state)
    out = ([(count_text(ne, "error"), "error")] if ne else []) + ([(count_text(nw, "warning"), "warning")] if nw else [])
    return out or [("No problems", "none")]


def is_own_channel(channel) -> bool:
    """A log line of this app (its channels start with "mybots"); every other channel is Isaac Sim's / NVIDIA's."""
    return str(channel or "").startswith("mybots")


def log_summary(store) -> dict:
    """B3 (user 2026-12-24): the status strip's log button. isaac: the lines of channels that are not "mybots*"
    (Isaac Sim's own messages); own: this app's lines; error: any ERROR / FATAL line, ours or NVIDIA's (the button
    turns red; never hidden); own_warnings: this app's WARN lines (the button turns yellow). A store without items
    (counts only) counts every line as Isaac Sim's and keeps its error count."""
    items = list(getattr(store, "items", None) or [])
    if not items and hasattr(store, "counts"):
        nw, ne = store.counts()
        return dict(isaac=nw + ne, own=0, error=bool(ne), own_warnings=0)
    own = [i for i in items if is_own_channel(i.get("channel"))]
    return dict(isaac=len(items) - len(own), own=len(own), error=any(i.get("level") in ("ERROR", "FATAL") for i in items),
                own_warnings=sum(1 for i in own if i.get("level") == "WARN"))


def log_button(store) -> Tuple[int, str]:
    """(N, kind) of the status strip's log button "Messages from Isaac Sim (N)"; kind error (any ERROR / FATAL line,
    ours or NVIDIA's), warning (a warning of this app) or muted."""
    s = log_summary(store)
    return s["isaac"], "error" if s["error"] else ("warning" if s["own_warnings"] else "muted")


def blind_count_text(n: int) -> str:
    """Screen fix 2 (2026-12-25, round 2): the simulation box's blocker count in the singular or the plural."""
    n = int(n)
    if n == 0:
        return "no sensor on a blind mount"
    return "1 sensor on a blind mount" if n == 1 else f"{n} sensors on blind mounts"


def is_blind_blocker(b) -> bool:
    """A simulation blocker that is a blind mount ("<sensor>: mount '<id>' is blind in simulation ..."), not another
    blocker such as a lidar rate fixed by its profile (2026-12-25: the box counted every blocker as a blind mount)."""
    return " is blind in simulation" in str(b)


def simulation_lines(state) -> Tuple[bool, list]:
    """The Rig screen's simulation box (both UIs): (allowed, [(text, kind)]). The verdict is the open rig's (errors and
    blind-mount blockers, unchanged); the counts are problem_counts (P6) and every error is listed in the Studio's own
    wording, as the Validation list and Problems show it (P16: issue_text; a refused rig file too)."""
    from .plain_words import count_text
    blk = state.simulation_blockers
    ok = not blk and not state.errors
    ne, nw = problem_counts(state)
    lines = [("Simulation: allowed" if ok else "Simulation: REFUSED", "head"),
             (f"{count_text(ne, 'error')} - {count_text(nw, 'warning')} - "
              + blind_count_text(sum(1 for b in blk if is_blind_blocker(b))), "text")]
    from .rig_words import blocker_text                      # brand pass part B (R16, R28, R29, R30)
    from .plain_words import BLOCKING_WARNING_CODES
    dev = bool(getattr(state, "developer", False))
    lines += [(blocker_text(b, state, dev), "text") for b in blk]

    def shown_above(r):
        """Screen fix 2 (2026-12-25, round 2): a blind-mount error whose blocker line is already in this box is not
        listed a second time here (Validation and Problems still list it)."""
        return (r.code in BLOCKING_WARNING_CODES and r.sensor_id is not None
                and any(str(b).startswith(f"{r.sensor_id}: mount ") for b in blk))
    lines += [(f"error: {r.message}" if dev else f"error: {(r.where or '').split(':')[-1] or r.mount_name}: {r.message}", "text")
              for r in problem_rows(state) if r.level == "error" and not shown_above(r)]
    return ok, lines


def rig_status(state) -> dict:
    """Rig name (file name without .rig.json, as the status strip, S/views.py:549), saved flag, counts (problem_counts)."""
    from pathlib import Path
    name = Path(state.rig_path).name.replace(".rig.json", "") if state.rig_path else state.rig.name
    ne, nw = problem_counts(state)
    return dict(name=name, saved=not state.dirty, errors=ne, warnings=nw, refused=bool(state.simulation_blockers))


# ======================================================================================================== bottom panel
TABS = ("live", "side", "problems", "log")
TAB_TITLES = {"live": "Live view", "side": "Side view", "problems": "Problems", "log": "Log"}


def tab_label(tab: str, n_problems: int = 0, n_log: int = 0) -> str:
    if tab == "problems":
        return f"Problems ({n_problems})"
    if tab == "log":
        return f"Log ({n_log})"
    return TAB_TITLES[tab]


_WHERE = re.compile(r"^sensors\[\d+\]:(?P<id>.+)$")


@dataclass(frozen=True)
class ProblemRow:
    level: str                       # "error" | "warning"
    code: str
    where: str                       # the validation's own "rig" / "sensors[i]:<id>"
    message: str
    sensor_id: Optional[str]
    mount: Optional[str]             # the mount to select; None for a rig-level problem
    mount_name: str                  # human mount name, or "rig"


def problem_rows(state) -> List[ProblemRow]:
    """Every validation error and warning of the rig (AppState.issues), errors first (stable otherwise). A problem
    that names a sensor maps to that sensor's mount (when the mount is selectable); others map to None. A refused rig
    file (pins_info "rig_load_error": unreadable, another vehicle, unsupported or removed sensor, D4) is the first
    row, an error with no mount."""
    out = []
    err = (getattr(state, "pins_info", None) or {}).get("rig_load_error")
    if err:
        from .vehicle_words import rig_error_text           # brand pass part B (V5-V12): plain words, full text in Developer mode
        out.append(ProblemRow(level="error", code="rig_not_opened", where="rig file",
                              message=rig_error_text(err, bool(getattr(state, "developer", False))), sensor_id=None,
                              mount=None, mount_name="Rig file"))   # brand pass B2 (SH22)
    veh = (getattr(state, "pins_info", None) or {}).get("vehicle_not_changed")
    if veh:                                         # P14: a refused vehicle change is not a refused rig file
        out.append(ProblemRow(level="error", code="vehicle_not_changed", where="vehicle", message=str(veh), sensor_id=None,
                              mount=None, mount_name="Vehicle not changed"))
    for i in state.issues:
        m = _WHERE.match(i.where or "")
        sid = m.group("id") if m else None
        s = state.rig.sensor(sid) if sid else None
        mount = s.mount if s is not None and s.mount in state.vehicle.selectable else None
        name = state.vehicle.selectable[mount].human_name if mount else ("rig" if not sid else sid)
        # screen fix 4: a blind mount that refuses the run is shown as an error (plain_words.shown_level)
        out.append(ProblemRow(level=shown_level(i, state), code=i.code, where=i.where, message=issue_text(i, state), sensor_id=sid,
                              mount=mount, mount_name=name))
    return sorted(out, key=lambda r: 0 if r.level == "error" else 1)


SELECTING_STEPS = ("Sensors", "Coverage")


def problem_target(row: ProblemRow, step: str) -> Optional[Tuple[Optional[str], str]]:
    """What a click on a problem row does: (screen to switch to or None, mount to select), or None when the problem
    has no mount (rig-level). The selection is shown on the Sensors screen (or kept on Coverage)."""
    if row.mount is None:
        return None
    return (None if step in SELECTING_STEPS else "Sensors", row.mount)


LOG_LEVELS = ("all", "error", "warning")


def log_rows(items: Iterable[dict], level: str = "all", query: str = "", limit: int = 300) -> List[dict]:
    """LogStore items (S/chrome.py:41-42: t, level WARN / ERROR / FATAL, channel, msg), newest first, filtered by
    severity and by text (message or channel, case-insensitive), at most `limit` (the Log window shows 300 too,
    S/chrome.py:113)."""
    if level not in LOG_LEVELS:
        raise ValueError(level)
    q = (query or "").strip().lower()
    out = []
    for it in reversed(list(items)):
        lv = it.get("level", "")
        if level == "error" and lv not in ("ERROR", "FATAL"):
            continue
        if level == "warning" and lv != "WARN":
            continue
        if q and q not in str(it.get("msg", "")).lower() and q not in str(it.get("channel", "")).lower():
            continue
        out.append(it)
        if len(out) >= limit:
            break
    return out


NO_RTX_TEXT = "No RTX output shown. Select a camera or lidar and press Show RTX output."


def lidar_points_summary(n_scan: int, n_shown: int, rate_hz: Optional[float], capture_s: float) -> str:
    """The RTX lidar output line (user 2026-12-24), with the real numbers of each capture: how many points the scan
    has and how many the 3D view draws (it draws every second point, a display limit; the scan itself is kept whole),
    what one scan is in time (one turn at the profile's scan rate), and what the seconds are (the whole capture:
    sensor start, warm-up and waiting for complete scans; rtx_output.RtxOutput._lidar), not the scan."""
    shown = ("all shown in the 3D view" if n_shown >= n_scan else f"{n_shown:,} shown in the 3D view")
    text = f"{n_scan:,} points in this scan; {shown}"
    if rate_hz and float(rate_hz) > 0:
        text += f". One scan = {1.0 / float(rate_hz):.2g} s at {float(rate_hz):g} Hz"
    return text + f"; the capture took {capture_s:g} s (sensor start, warm-up and waiting for complete scans)"


def live_tab(state) -> Tuple[str, str]:
    """(kind, text) of the Live view tab. kind: none | starting | failed | camera | lidar | coverage_live. The texts
    keep the existing ones (S/views.py:436-438, S/overlay.py:210)."""
    lv = state.live_view
    if lv and lv.get("state") in ("starting", "running"):
        return "coverage_live", (f"Coverage live view: {lv.get('sensor_id')} ({lv.get('state')}) - shown in the Coverage "
                                 f"panel (in-process, real RTX output)")
    ro = state.rtx_output
    if not ro:
        return "none", NO_RTX_TEXT
    sid = ro.get("sensor_id")
    if ro.get("state") == "starting":
        return "starting", f"RTX output: starting {sid} ..."
    if ro.get("state") == "failed":
        return "failed", f"RTX output failed: {ro.get('error', '')}"
    s = state.rig.sensor(sid) if sid else None
    summary = ro.get("summary", "")
    if s is not None and s.type == "lidar":
        return "lidar", (f"RTX output: {sid} - {summary}. Below, every point of the scan from above, except those "
                         "beyond the picture's edge (sensor frame, real RTX output).")
    return "camera", f"RTX output: {sid} (real RTX camera frame) - {summary}"


def side_tab_caption(state) -> str:
    scope = "all sensors of the rig" if state.coverage_scope == "all" else "the selected sensor"
    return f"Side view of {scope} (coverage scope; change it on the Coverage screen)"


def uncounted_lines(state) -> List[str]:
    """Developer mode only (user 2026-12-25, camera notes): the validation issues the app does not show or count
    (AppState.uncounted_issues: camera_unvalidated), each as "{sensor id}: [code] runtime text (not counted, ...)";
    [] in the normal view. Never part of problem_rows, so no count includes them."""
    if not getattr(state, "developer", False):
        return []
    from .plain_words import uncounted_text
    return [f"{(i.where or '').split(':')[-1]}: {uncounted_text(i)}" for i in getattr(state, "uncounted_issues", [])]


def counts(rows: Sequence[ProblemRow]) -> Tuple[int, int]:
    return sum(1 for r in rows if r.level == "error"), sum(1 for r in rows if r.level == "warning")


class RateLimit:
    """At most one run per `interval_s` (the bottom panel's log list under a flood of warnings). ``wait()`` -> seconds
    until a run is allowed (0: now); ``mark()`` after a run. Pure; the clock is injectable for tests."""

    def __init__(self, interval_s: float = 0.25, clock=None):
        import time
        self.interval_s = float(interval_s)
        self._clock = clock or time.monotonic
        self._last = None

    def wait(self) -> float:
        if self._last is None:
            return 0.0
        return max(0.0, self.interval_s - (self._clock() - self._last))

    def mark(self):
        self._last = self._clock()
