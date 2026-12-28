"""App chrome (owner decision 2026-11-22): for v0.1.0 the Studio shows only its own interface. Isaac's main menu bar,
toolbar, viewport menu bar/HUD, status line and editor windows are hidden; Isaac's warnings and errors go to the
Studio log panel. "Developer mode" (top bar toggle, or MYBOTS_STUDIO_DEVELOPER=1) restores the full Isaac interface.
"""
from __future__ import annotations

import collections
import math
import time

import carb
import omni.ui as ui

ISAAC_WINDOWS = ("Status Bar", "Main ToolBar", "Stage", "Property", "Content", "Console", "Layer", "Render Settings",
                 "Semantics Schema Editor", "Isaac Sim Assets", "Simulation Settings", "Asset Stores (beta)", "Isaac Assets")
DEV_WINDOWS = ("Stage", "Property", "Console", "Main ToolBar", "Status Bar")          # what developer mode brings back
HUD = "/persistent/app/viewport/Viewport/Viewport0/hud/visible"
# The docked header and status bar windows (S/extension.py _build_shell) and their docked heights: the bar and the
# 1 px line between it and the 3D view (UI pass 2026-12-25, step A: header 56 px, status bar 32 px).
BAR_WINDOWS = ("Steps", "Status")
# Bug 48 (the lead's decision 1, 2026-12-26 10:48 PM): the status bar's lines (ui/vehicle_screen.status_strip): 1, or 2
# where one line does not fit; the second line is a theme row high (vehicle_screen.STRIP_SECOND_PX). "width": the bar's
# drawn width the second line was made for (status_rows_kept)
_rows = {"status": 1, "width": None}


def bar_heights():
    from .ui import theme
    line = theme.BORDER["hairline"]
    second = theme.SIZE["row"] * (_rows["status"] - 1)
    return {"Steps": theme.SIZE["top_bar"] + line, "Status": theme.SIZE["status_strip"] + line + second}


def set_status_rows(n: int, width=None):
    """Bug 48: the status bar is built in `n` lines (1 or 2) for its drawn `width`. A change after start-up sets the
    docked bar to its new height by the deferred re-set (schedule_bar_heights, as after a window size change; it
    re-allocates the 3D view's render target like any change of the bars' heights); before start-up the bars are docked
    with it."""
    n = 2 if n == 2 else 1
    _rows["width"] = width if n == 2 else None
    if n == _rows["status"]:
        return
    _rows["status"] = n
    if _watch["started"]:
        schedule_bar_heights()


def status_rows_kept(width) -> bool:
    """Bug 48: the bar keeps its second line while its width stays the same. Each change of its height re-allocates
    the 3D view's render target (GPU memory Isaac Sim 6.1 does not give back), so a change of what it shows (a drive
    starting or stopping, a new message count) never makes it lower by itself; at a new width (a window size change,
    Developer mode switched; their own re-set of the bars) the lines are planned afresh."""
    w = _rows["width"]
    return _rows["status"] == 2 and w is not None and width is not None and round(float(width)) == round(float(w))


# How Kit docks the two bars (UI pass 2026-12-25, step A6; the lead's Kit probe on 401ac55, frame probe
# A_401ac55_probe1, probe.json): the dockspace starts 4 px below the top
# of the main window (26 px in Developer mode: Kit's 22 px menu bar), so the Viewport's dock node is the main window
# height minus that; dock splitters are 4 px. dock_in(vp, TOP, r) gives the new node floor((H - 4) * r); then
# dock_in(vp, BOTTOM, r) in the rest R = H - top - 4 gives (R - 4) - floor((R - 4) * (1 - r)). With the old ratios
# 0.05 / 0.04 a 682 px node gave 33 / 26 px, as measured; the header and status bar need 57 / 33 (bar_heights).
DOCKSPACE_TOP_PX = 4
DOCKSPACE_TOP_DEVELOPER_PX = 26
DOCK_SPLITTER_PX = 4
OLD_RATIOS = (0.05, 0.04)                                    # S/extension.py _dock before A6 (a fallback only)


def docked_heights(node_h: float, r_top: float, r_bottom: float):
    """The heights Kit gives the header (TOP) and the status bar (BOTTOM) docked into a Viewport node of `node_h` px
    with these ratios (Kit's docking arithmetic as measured, above)."""
    s = DOCK_SPLITTER_PX
    top = math.floor((node_h - s) * r_top)
    rest = node_h - top - s
    return top, (rest - s) - math.floor((rest - s) * (1.0 - r_bottom))


def dock_ratios(node_h: float):
    """The two dock_in ratios that give exactly bar_heights() (57 / 33 px) in a Viewport node of `node_h` px. Each is
    half a pixel off the height, on the side Kit's rounding needs, so a ratio rounded either way still lands on it:
    TOP floors the new node (57.5 -> 57); BOTTOM floors the node that stays ((R - 4) - 32.5 -> (R - 4) - 33)."""
    h, s = bar_heights(), DOCK_SPLITTER_PX
    rest = node_h - h["Steps"] - s
    return (h["Steps"] + 0.5) / (node_h - s), (h["Status"] - 0.5) / (rest - s)


def start_ratios(viewport_window, developer: bool):
    """The ratios S/extension.py _dock docks the header and the status bar with. Normal mode (step A6c, the lead's Kit
    probe of 701929e): the main window height minus the dockspace offset (4 px), the height the Viewport's dock node has
    once Kit's own windows are hidden; at docking time Kit's Console still shares the node (435 of 682 px in the probe,
    which gave a 90 px header and a 52 px status bar). Developer mode (Kit's windows stay; 2A, fix round 2026-12-26: the
    header is docked on top of Kit's whole dockspace, whose height is the main window height minus 26): that height,
    else the Viewport's dock node height just before docking; the deferred re-set corrects the status bar. Logged at
    info level only, with the height's source (the Log tab shows warnings and errors, and its count is a visible
    number)."""
    def node():
        try:
            return float(ui.Workspace.get_dock_id_height(viewport_window.dock_id))
        except Exception:                                   # noqa: BLE001
            return 0.0

    def main(offset):
        try:
            return float(ui.Workspace.get_main_window_height()) - offset
        except Exception:                                   # noqa: BLE001
            return 0.0
    off = DOCKSPACE_TOP_DEVELOPER_PX if developer else DOCKSPACE_TOP_PX
    tries = ((lambda: main(off), f"the main window height - {off}"), (node, "the Viewport dock node"))
    node_h, source = 0.0, "no height"
    for get, name in tries:
        node_h = get()
        if node_h > 0:
            source = name
            break
    r = dock_ratios(node_h) if node_h > sum(bar_heights().values()) + 3 * DOCK_SPLITTER_PX else OLD_RATIOS
    if not all(0.0 < x < 1.0 for x in r):
        r = OLD_RATIOS
    carb.log_info(f"[mybots.studio] header / status bar dock ratios {r[0]:.5f} / {r[1]:.5f} for a {node_h:.0f} px node"
                  f" (from {source})")
    return r


class LogStore:
    """Warnings and errors from every log channel (omni.log message consumer), newest last, max 1000."""

    def __init__(self):
        self.items = collections.deque(maxlen=1000)
        self.listeners = []
        self._consumer = None
        try:
            import omni.log
            self._consumer = omni.log.get_log().add_message_consumer(self._on)
        except Exception as e:                              # noqa: BLE001
            carb.log_warn(f"[mybots.studio] log capture unavailable: {e}")

    def _on(self, *args):
        try:
            # omni.log consumer: (channel, Level, module, filename, function, line, message, pid, tid, timestamp)
            channel, level = str(args[0]), str(args[1]).split(".")[-1].upper()
            msg = str(args[6]) if len(args) > 6 else str(args[-1])
        except Exception:                                   # noqa: BLE001
            return
        if level not in ("WARN", "WARNING", "ERROR", "FATAL"):
            return
        self.items.append(dict(t=time.strftime("%H:%M:%S"), level="WARN" if level.startswith("WARN") else level,
                               channel=channel, msg=msg.strip()))
        for fn in list(self.listeners):
            try:
                fn()
            except Exception:                               # noqa: BLE001
                pass

    def counts(self):
        c = collections.Counter(i["level"] for i in self.items)
        return c.get("WARN", 0), c.get("ERROR", 0) + c.get("FATAL", 0)

    def destroy(self):
        if self._consumer is not None:
            try:
                import omni.log
                omni.log.get_log().remove_message_consumer(self._consumer)
            except Exception:                               # noqa: BLE001
                pass


def apply(developer: bool, viewport_window=None):
    """Hide (developer=False) or restore (True) Isaac's interface."""
    try:
        import omni.kit.mainwindow as mw
        w = mw.get_main_window()
        w.get_main_menu_bar().visible = developer
        w.get_status_bar_frame().visible = developer
    except Exception as e:                                  # noqa: BLE001
        carb.log_warn(f"[mybots.studio] main window chrome: {e}")
    for n in ISAAC_WINDOWS:
        win = ui.Workspace.get_window(n)
        if win is not None:
            win.visible = developer and n in DEV_WINDOWS
    if viewport_window is not None:
        try:                                                # the viewport toolbar (RTX mode, camera, lights) is a layer
            layer = viewport_window._find_viewport_layer("Menubar")
            if layer is not None:
                layer.visible = developer
        except Exception as e:                              # noqa: BLE001
            carb.log_warn(f"[mybots.studio] viewport menu bar: {e}")
    carb.settings.get_settings().set(HUD, developer)
    # Kit's status line is the 'Status Bar' window (hidden above). Never unload extensions here: unloading the
    # status-bar plugin made Kit recreate the viewport's render view, where the intermittent RTX hang was seen.
    frame(developer, viewport_window)


def frame(developer: bool, viewport_window=None):
    """UI pass 2026-12-25, step A (the user's PART3 3.4), looks only: Kit's tab strip of the 3D view and the small
    handle that would show the bars' hidden tab bar: Developer mode only. Called by apply, so at start-up (in the frame
    S/extension.py _dock docks the windows) and when Developer mode is switched.
    The bars' heights (steps A6, A6c): at start-up the dock ratios give them (start_ratios) and this only starts the
    resize watch; S/extension.py _settle_layout schedules the one deferred re-set once the layout has settled (it sets
    nothing when the bars are right). A Developer mode switch (Kit's menu bar comes or goes, and Kit scales the bars
    with the dockspace) and every window size change (watch_resizes) schedule it too (schedule_bar_heights). A screen
    change never calls this."""
    if viewport_window is not None:                         # the "Viewport" tab strip: Developer mode only (3.4)
        try:
            viewport_window.dock_tab_bar_visible = developer
            viewport_window.dock_tab_bar_enabled = developer    # no handle to show it either
        except Exception as e:                              # noqa: BLE001
            carb.log_warn(f"[mybots.studio] viewport tab strip: {e}")
    for title in bar_heights():
        win = ui.Workspace.get_window(title)
        if win is None:
            continue
        try:
            win.dock_tab_bar_enabled = developer            # the tab bar stays hidden; no handle to show it
        except Exception as e:                              # noqa: BLE001
            carb.log_warn(f"[mybots.studio] {title} bar tab handle: {e}")
    if _watch["started"]:
        schedule_bar_heights()                              # a Developer mode switch
    else:
        _watch["started"] = True                            # the start-up: the dock ratios gave the heights
        watch_resizes()


# ---- the one deferred re-set of the bar heights (step A6). Kit scales the docked bars with every later change of the
# dockspace (window size, Developer mode's menu bar: the probe measured 65 / 36 fullscreen, 37 / 21 with Developer
# mode on, 89 / 49 off again). Each height change re-allocates the 3D view's render target (a known limitation:
# +145 to +265 MiB GPU each), so the heights are set once, after the size has stopped changing, and only when a bar
# is at least 1 px off. No per-frame work otherwise: the coroutine exists only between a change and its re-set.
# Step A6c (the lead's probe of 701929e): Kit re-scales the bottom split when the top split changes, so the header is
# set first and the status bar is read again APPLY_FRAMES frames later (both in one frame left it 1-2 px off).
QUIET_FRAMES = 30
APPLY_FRAMES = 3
MAX_ROUNDS = 2
_watch = {"started": False, "sub": None, "task": None, "left": 0}


def watch_resizes():
    """Subscribe to the app window's resize events (omni.appwindow): each one (re)schedules the re-set."""
    if _watch["sub"] is not None:
        return
    try:
        import omni.appwindow
        stream = omni.appwindow.get_default_app_window().get_window_resize_event_stream()
        _watch["sub"] = stream.create_subscription_to_pop(lambda e: schedule_bar_heights(),
                                                          name="mybots.studio header / status bar heights")
    except Exception as e:                                  # noqa: BLE001
        carb.log_info(f"[mybots.studio] no window resize events ({e}): bar heights re-set after a Developer switch only")


def schedule_bar_heights():
    """(Re)start the wait: QUIET_FRAMES frames without a new request, then set_bar_heights. One coroutine at most. Also
    called once by S/extension.py _settle_layout at start-up, so the wait counts from the settled layout."""
    _watch["left"] = QUIET_FRAMES
    if _watch["task"] is None:
        import omni.kit.async_engine
        _watch["task"] = omni.kit.async_engine.run_coroutine(_bar_heights_when_quiet())


async def _bar_heights_when_quiet():
    import omni.kit.app
    next_frame = omni.kit.app.get_app().next_update_async
    try:
        while True:
            while _watch["left"] > 0:
                _watch["left"] -= 1
                await next_frame()
            await set_bar_heights(next_frame)
            if _watch["left"] <= 0:                         # no new request came while the bars were being set
                break
    finally:
        _watch["task"] = None


def _bar_off(title: str, log: bool = True):
    """(dock id, height) of the docked bar `title` when it is at least 1 px off bar_heights(), else None."""
    h = bar_heights()[title]
    win = ui.Workspace.get_window(title)
    if win is None:
        return None
    try:
        dock_id = win.dock_id
        if not dock_id:
            if log:
                carb.log_info(f"[mybots.studio] {title} bar: not docked yet, height not set")
            return None
        if abs(float(ui.Workspace.get_dock_id_height(dock_id)) - h) >= 1.0:
            return dock_id, h
    except Exception as e:                                  # noqa: BLE001
        carb.log_warn(f"[mybots.studio] {title} bar height: {e}")
    return None


def set_bar(title: str) -> bool:
    """One docked bar back to its height when it is at least 1 px off; True when it was set."""
    off = _bar_off(title)
    if off is None:
        return False
    try:
        ui.Workspace.set_dock_id_height(off[0], off[1])
        return True
    except Exception as e:                                  # noqa: BLE001
        carb.log_warn(f"[mybots.studio] {title} bar height: {e}")
        return False


async def set_bar_heights(next_frame):
    """The docked header and status bar back to bar_heights() (57 / 33 px), in two phases (step A6c): the header first,
    when it is at least 1 px off; APPLY_FRAMES frames later (`next_frame`: one frame per await) the status bar is read
    again and set only when it is still at least 1 px off. When a bar is still off after that, one more round at most,
    then an info line. Returns the (title, height) pairs it set."""
    done, still = [], []
    for _ in range(MAX_ROUNDS):
        for title in BAR_WINDOWS:                           # "Steps" (the header), then "Status"
            if set_bar(title):
                done.append((title, bar_heights()[title]))
                for _ in range(APPLY_FRAMES):
                    await next_frame()
        still = [t for t in BAR_WINDOWS if _bar_off(t, log=False) is not None]
        if not still:
            return done
    carb.log_info(f"[mybots.studio] {' and '.join(still)} bar still off after {MAX_ROUNDS} rounds: left as it is")
    return done


def release():
    """At shutdown (S/extension.py on_shutdown): end the resize watch and a pending re-set."""
    task = _watch["task"]
    if task is not None and hasattr(task, "cancel"):
        try:
            task.cancel()
        except Exception:                                   # noqa: BLE001
            pass
    _watch.update(started=False, sub=None, task=None, left=0)
    _rows.update(status=1, width=None)


class LogPanel:
    """The "Log" window (ui/vehicle_screen.log_window)."""

    def __init__(self, window, store):
        self.win, self.store = window, store
        store.listeners.append(self._schedule)
        self._pending = False
        self.build()

    def _schedule(self):
        if self._pending or not self.win.visible:
            return
        self._pending = True
        from .views import defer

        def run():
            self._pending = False
            self.build()
        defer(run)

    def build(self):
        self.win.frame.clear()
        from .ui import vehicle_screen
        with self.win.frame:
            vehicle_screen.log_window(self)
