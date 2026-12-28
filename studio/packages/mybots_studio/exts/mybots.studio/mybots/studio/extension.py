"""MyBots Studio extension (M5: Vehicle + Sensors + Coverage)."""
from __future__ import annotations

import json
import os
import shutil
import sys
import time
from pathlib import Path

import carb
import omni.ext
import omni.kit.app
import omni.kit.async_engine
import omni.ui as ui

REPO = Path(os.environ.get("MYBOTS_STUDIO_REPO") or Path(__file__).resolve().parents[6])
# Test tooling: another pin file (an exact campus or vehicle candidate), as cli_run --compat. Runs started from the Studio keep the normal pins.
COMPAT = Path(os.environ.get("MYBOTS_STUDIO_COMPAT") or REPO / "data" / "compatibility.json")
if str(REPO / "packages" / "mybots_runtime") not in sys.path:
    sys.path.insert(0, str(REPO / "packages" / "mybots_runtime"))

_live = None                                              # the running instance (UI test / screenshot scripts)
LOGS = REPO / "workspace" / "logs"
WATCHDOG_DIR = LOGS / "watchdog"
CAPTURE_BUDGET_S = 45.0                                   # an RTX capture / live-view start that stalls the app longer is aborted
STARTUP_BUDGET_S = 900.0                                  # startup stage load (cold caches on a first launch)
IDLE_BUDGET_S = 300.0                                     # UI frames stopped (was 900 s: a 15 min freeze, 2026-11-24)


def live():
    return _live


def asks_on_close() -> bool:
    """D3: the close question is asked in an interactive session. A session started with --exec or -e (the UI test
    and screenshot scripts of tests/studio and tools/gates, run_studio.sh --exec) quits by itself (post_quit) and
    nobody is there to answer, so it closes as before."""
    try:
        if carb.settings.get_settings().get("/app/exec"):
            return False
    except Exception:                                       # noqa: BLE001  (no settings: the command line decides)
        pass
    try:
        args = Path("/proc/self/cmdline").read_bytes().split(b"\0")
    except OSError:
        args = [a.encode() for a in sys.argv]
    return not any(a in (b"--exec", b"-e") for a in args)


# The UI: the redesign (docs/ui/UI_REDESIGN_PROTOTYPE.md: top bar, overlay panels, bottom panel). The docked v0.1
# layout and its code were removed (audit item 17, owner 2026-12-27); no environment variable or setting selects a UI.

class MyBotsStudio(omni.ext.IExt):
    def on_startup(self, ext_id):
        global _live
        _live = self
        self.ready = False
        self.state = self.overlay = self.rtx = self.live_view = self._swap_task = self.vehicle_shown = self._rtx_lock = self.view_clip = None
        self.display_lighting = None                        # display-only studio lights + the guard (core/display_lighting.py)
        self.undo = self.anim = self.layout = self.layout_settings = self.top_bar = self.bottom_panel = None
        self.mount_table = self.sensor_settings = self.help_overlay = self.hotkeys = self.shortcuts = None
        self.camera = None                                  # smooth, interruptible camera moves (ui/camera_move.py)
        from .ui.question import QUESTION                   # D3-D6 (fix round 2026-12-25): the one open question
        self.question = QUESTION                            # (open, cancel()): the shortcuts do nothing while open
        self._quit_answered, self._close_message, self._quit_sub = False, None, None
        self._watch_quit()
        # Kit scripts that place the camera themselves set this (not saved): selections then do not move the camera
        self.follow_selection_paused = False
        self.ext_id = ext_id
        self.prefs = self.prefs_path = None
        self._prefs_found = False
        self._rtx_request, self._run_busy = 0, False
        self.windows = {}
        self.timing = {}
        self._t0 = time.time()
        from .chrome import LogStore
        self.log_store = LogStore()                          # Isaac warnings/errors -> Studio log panel (from the start)
        self.watchdog = self._start_watchdog()
        self._task = omni.kit.async_engine.run_coroutine(self._start())

    def on_shutdown(self):
        global _live
        if self.live_view:
            self.live_view.stop()
        self.save_prefs()
        if self.hotkeys:
            self.hotkeys.destroy()                          # deregister the shortcuts, pop the Studio hotkey context
            from .core.shortcuts import FOCUS
            FOCUS.defer = None
            FOCUS.clear()
        if self.help_overlay:
            self.help_overlay.destroy()
        if self.anim:
            self.anim.destroy()
        if self.camera:
            self.camera.destroy()
        if self.layout_settings:
            self.layout_settings.win.destroy()
        if self.overlay:
            self.overlay.destroy()
        for w in self.windows.values():
            w.destroy()
        if self.layout:
            self.layout.destroy()
        self.question.destroy()
        self._quit_sub = None                               # D3: the close question's quit observer ends
        self.log_store.destroy()
        from .chrome import release; release()             # noqa: E702  UI pass A6: end the bar heights' resize watch
        if self.watchdog:
            self.watchdog.stop()
        self._upd = None
        self.view_clip = None
        _live = None

    # ------------------------------------------------------------------ D3: closing with unsaved rig changes
    def _watch_quit(self):
        """D3 (owner rule 2026-12-25): unsaved rig changes: "Ask the same when the user closes the app." Kit lets an
        extension ask at closing (omni.kit.window.file file_window.py:141-154: on GLOBAL_EVENT_POST_QUIT it calls
        app.try_cancel_shutdown and posts the quit again later). Kit's own stage question never appears in this app
        (isaacsim.exp.base.kit:195-196: fastShutdown, file.ignoreUnsavedStage); /app/file/ignoreUnsavedOnExit = true
        (mybots.studio.app.kit) also keeps file_window's quit handler out (it held the first quit, stopped the timeline,
        cleared the stage's pending edit and posted a second quit), so only this question holds the close. No scene
        file is ever saved here."""
        try:
            from carb.eventdispatcher import get_eventdispatcher
            self._quit_sub = get_eventdispatcher().observe_event(
                event_name=omni.kit.app.GLOBAL_EVENT_POST_QUIT, on_event=self._on_quit,
                observer_name="mybots.studio close question", order=0)
        except Exception as e:                              # noqa: BLE001  (logged: the app closes without asking)
            carb.log_warn(f"[mybots.studio] the close question is not available: {e}")

    def _on_quit(self, _event=None):
        """A quit was posted (the window's close button, File > Exit, another extension's post_quit). Unanswered
        question shown: the close is held again (a quit posted again, e.g. by file_window), never asked twice."""
        st = self.state
        asked = self.question.key == "close"
        if not asked and (self._quit_answered or st is None or not st.dirty or not asks_on_close()):
            return
        if not omni.kit.app.get_app().try_cancel_shutdown("OpenRobotaxi: unsaved rig changes, asking first"):
            carb.log_warn("[mybots.studio] closing with unsaved rig changes: the close could not be held to ask")
            return
        if asked:
            return
        self._close_message = None
        self.question.show("close", self._close_question, lambda: None)

    def _close_question(self):
        from .ui.question import unsaved_close            # drawn in ui/ (the extension draws no widget itself)
        unsaved_close(self.state, self._close_save, self._close_now, self._close_message)

    def _close_save(self):
        """Save: as the Rig screen's Save (AppState.save), then close; a failed save says why and closes nothing. An
        example rig (owner, message 8, R-A5): the Save as window opens in place of the save, the app closes after it
        saved; its Cancel keeps the app open (ui/question.example_save_as)."""
        from .ui.question import example_save_as
        if example_save_as(self.state, self._close_now):
            return
        try:
            self.state.save()
        except Exception as e:                              # noqa: BLE001
            from .core.rig_words import developer, not_saved_text
            self._close_message = not_saved_text(e, developer(self.state))
            self.question.show("close", self._close_question, lambda: None)
            return
        self._close_now()

    def _close_now(self):
        """Don't save (or after Save): the app closes; the unsaved changes are dropped, the rig file is not written."""
        self.question.hide("close")
        self._quit_answered = True
        omni.kit.app.get_app().post_quit()

    # ------------------------------------------------------------------ watchdog (as the runtime's)
    def _start_watchdog(self):
        from mybots_runtime.watchdog import Watchdog
        self.watchdog_notice = None
        prev = WATCHDOG_DIR / "watchdog.json"
        if prev.exists():                                   # the last session was aborted: keep its files, tell the user
            stamp = time.strftime("%Y%m%d-%H%M%S", time.gmtime(prev.stat().st_mtime))
            dst = LOGS / f"watchdog-{stamp}"
            dst.mkdir(parents=True, exist_ok=True)
            for f in WATCHDOG_DIR.iterdir():
                shutil.move(str(f), str(dst / f.name))
            try:
                self.watchdog_notice = dict(json.loads((dst / "watchdog.json").read_text()), saved_to=str(dst))
            except Exception:                               # noqa: BLE001
                self.watchdog_notice = dict(saved_to=str(dst))
        log_path = carb.settings.get_settings().get("/log/file")
        wd = Watchdog(IDLE_BUDGET_S, WATCHDOG_DIR, kit_log=lambda: log_path).start()
        stream = omni.kit.app.get_app().get_update_event_stream()
        self._upd = stream.create_subscription_to_pop(lambda e: (wd.beat("ui"), self._keep_car_visible()), name="mybots.studio.watchdog")
        return wd

    # ------------------------------------------------------------------ startup
    async def _start(self):
        try:
            await self._start_inner()
        except Exception as e:                              # noqa: BLE001
            import traceback
            carb.log_error(f"[mybots.studio] startup failed: {e}\n{traceback.format_exc()}")
            self.startup_error = str(e)

    async def _start_inner(self):
        from mybots_runtime.pins import Pins
        from mybots_runtime.profiles import ProfileTable
        from mybots_runtime.rig.model import Rig
        from mybots_runtime.vehicle.release import VehicleRelease
        from .scene_setup import frames, load_spawns, open_garage
        pins = Pins.load(COMPAT)
        self.pins = pins
        chk = pins.check_all()
        if not chk.ok:
            raise RuntimeError("pins check failed: " + "; ".join(chk.problems))
        profiles = ProfileTable.load(pins.isaac_version)
        self.spawns = load_spawns(pins)
        from .core.startup import start_files            # V11-startup-refused-rig: refused, named (profile + file)
        from .core.state import start_state              # bug 35: a damaged start rig never stops the start
        vehicle = VehicleRelease.from_pin(pins.vehicle)
        pi = dict(stage_fixes=[], campus_tag=pins.environment.tag, isaac=pins.isaac_version, watchdog_notice=self.watchdog_notice,
                  **self._vehicle_info(pins))
        self.state = start_state(vehicle, profiles, pins.vehicle, pi, *start_files(REPO, pins.vehicle), log=carb.log_error)
        self.state.developer = os.environ.get("MYBOTS_STUDIO_DEVELOPER") == "1"
        self.question.attach(self.state)                    # another screen or a rig change ends an open question
        from .core.ui_state import UndoRecorder
        self.undo = UndoRecorder(self.state)                # every rig edit, whatever control made it (top bar, Kit scripts)
        self._load_prefs()
        self._init_display_lighting()
        with self.watchdog.phase("startup: stage load", STARTUP_BUDGET_S):
            self.stage, self.veh_xyz, self.veh_yaw, problems = await open_garage(pins, self.state.car_place)
        self.state.pins_info["stage_fixes"] = problems
        if self.prefs.display_lighting:                     # the user's remembered choice (D5: default OFF)
            try:
                self.display_lighting.set_enabled(True)
            except Exception as e:                          # noqa: BLE001  (logged by the guard; the Studio starts without it)
                carb.log_error(f"[mybots.studio] display lighting not switched on at start: {e}")
        self.timing["stage_metric_problems"] = problems
        self.timing["scene_ready_s"] = round(time.time() - self._t0, 1)
        self._frame_view()
        await frames(5)
        self._build_ui()
        await frames(5)
        self._dock()
        from .rtx_output import LiveView
        self.rtx = self._guarded_rtx(vehicle, profiles)
        self.live_view = LiveView(self.state, self.rtx, self.watchdog)
        self.coverage_panel.live = self.live_view
        self.vehicle_shown = pins.vehicle.tag
        self.state.subscribe(self._on_event)
        self.ready = True
        self.timing["ready_s"] = round(time.time() - self._t0, 1)
        carb.log_info(f"[mybots.studio] ready {self.timing}")

    @staticmethod
    def _vehicle_info(pins):
        return dict(vehicle_tag=pins.vehicle.tag, vehicle_commit=pins.vehicle.commit, vehicle_candidate=pins.vehicle.candidate,
                    vehicle_data_dir=str(pins.vehicle.data_dir),          # the pinned vehicle's data folder (mounts.json, sensors.json)
                    vehicles=[(v["tag"], v.get("display_name", v["name"])) for v in pins.vehicle_entries(pins.doc)])

    def _refuse(self, path, err):                            # V11-supported: the current rig stays open
        carb.log_warn(f"[mybots.studio] {err}")              # also in the Log tab; shown in Problems (core/ui_shell)
        self.state.pins_info["rig_load_error"] = err
        self.state._emit("rig", action="open_refused", path=str(path), error=err)

    def select_vehicle(self, tag):
        """Vehicle screen: back to the product's vehicle after an old rig (its start rig's working copy, as at start). Other vehicles cannot be chosen."""
        from mybots_runtime.pins import Pins
        from .core.startup import start_files, start_rig
        if tag == self.state.pinned_vehicle_tag or tag not in dict(self.state.pins_info["vehicles"]):
            return
        if self.state.dirty:                                 # P14: said as a vehicle change refused, not "Rig not opened"
            msg = f"Vehicle not changed: rig '{self.state.rig.name}' has unsaved changes. Save it on the Rig screen first."
            carb.log_warn(f"[mybots.studio] {msg}")
            self.state.pins_info["vehicle_not_changed"] = msg
            self.state._emit("rig", action="vehicle_not_changed", error=msg)
            return
        self.state.pins_info.pop("vehicle_not_changed", None)
        try:
            rig, path, err = start_rig(*start_files(REPO, Pins.load(COMPAT, tag).vehicle), tag)
        except Exception as e:                              # noqa: BLE001  (Bug 68: as open_rig, the open rig stays)
            import traceback
            from .core.state import VEHICLE_ERROR
            carb.log_error(f"[mybots.studio] vehicle {tag} not opened: {e}\n{traceback.format_exc()}")
            msg = VEHICLE_ERROR.format(tag=tag)
            self.state.pins_info["vehicle_not_changed"] = msg
            self.state._emit("rig", action="vehicle_not_changed", error=msg)
            return
        self.open_rig(path, rig=None if Path(path).exists() else rig)   # D4: the empty start rig is not a file yet
        if err:
            self._refuse(path, err)

    def _guarded_rtx(self, vehicle, profiles):
        """``ext.rtx``: the RTX output with the display-lighting guard inside every capture and live-view sensor
        (core/display_lighting.GuardedRtx), whoever calls it (the Studio, or a Kit script run with --exec)."""
        from .core.display_lighting import GuardedRtx
        from .rtx_output import RtxOutput
        return GuardedRtx(RtxOutput(self.stage, vehicle, profiles), self.display_lighting)

    def _capture_lock(self):
        import asyncio
        if self._rtx_lock is None:
            self._rtx_lock = asyncio.Lock()
        return self._rtx_lock

    async def _swap_vehicle(self):
        from .scene_setup import swap_vehicle
        t0 = time.time()
        try:
            async with self._capture_lock():               # a running capture ends first
                await self.live_view.wait_stopped()
                with self.watchdog.phase("vehicle change: stage load", STARTUP_BUDGET_S):
                    await swap_vehicle(self.stage, self.pins.vehicle.entry_path)
        except Exception as e:                              # noqa: BLE001
            carb.log_error(f"[mybots.studio] vehicle change failed: {e}")
            self._refuse(self.state.rig_path, f"The picture of vehicle {self.pins.vehicle.tag} could not be loaded: {e}. Restart OpenRobotaxi.")
            raise
        self.rtx = self._guarded_rtx(self.state.vehicle, self.state.profiles)
        self.live_view.rtx = self.rtx
        self.timing["vehicle_change_s"] = round(time.time() - t0, 1)
        self.vehicle_shown = self.pins.vehicle.tag
        carb.log_info(f"[mybots.studio] vehicle {self.vehicle_shown} shown after {self.timing['vehicle_change_s']} s")

    def _keep_car_visible(self):
        if not self.ready or self.stage is None or self._run_busy or self.view_clip is None:
            return
        try:
            self.view_clip.update(self.stage, self.veh_xyz)
        except Exception as e:                              # noqa: BLE001   (a view aid must not stop the Studio)
            self.view_clip = None
            carb.log_error(f"[mybots.studio] view through the walls switched off: {e}")

    def _frame_view(self):
        from .core import fov as F
        from .core import view3d as V
        from .scene_setup import frame_camera
        eye = F.vehicle_to_world(V.EYE_3D, self.veh_xyz, self.veh_yaw)   # right-rear of the car, inside the garage
        tgt = F.vehicle_to_world(V.TARGET_3D, self.veh_xyz, self.veh_yaw)
        if self.state.car_place.startswith("hall"):          # open hall: a wider look from the side
            eye = F.vehicle_to_world(V.EYE_3D_HALL, self.veh_xyz, self.veh_yaw)
        frame_camera(self.stage, eye, tgt)
        if self.prefs is not None and self.prefs.view != "3d" and self.overlay is not None:
            self.set_view(self.prefs.view, animate=False)   # the remembered view (Front / Side / Top)

    def _build_ui(self):
        from omni.kit.viewport.utility import get_active_viewport_window
        from .chrome import LogPanel
        from .coverage_view import CoverageModel, CoveragePanel, SideView
        from .overlay import ViewportOverlay
        from .views import Inspector, LeftPanel, StatusBar
        st = self.state
        mk = lambda name, **kw: self.windows.setdefault(name, ui.Window(name, **kw))  # noqa: E731
        self.viewport_window = get_active_viewport_window()
        self._build_shell(mk)                               # top bar + panel layout; "Panel" / "Inspector" are overlay panels
        self.left_panel = LeftPanel(self.windows["Panel"], st, self.open_rig)
        self.left_panel.on_vehicle = self.select_vehicle
        self.inspector = Inspector(self.windows["Inspector"], st, self.request_rtx)
        from .ui.mount_table import MountTable              # the Sensors screen: mount table + settings panel / picker
        from .ui.sensor_settings import SensorSettings
        from .views import defer
        self.mount_table = MountTable(st, self.prefs, self.save_prefs)
        self.sensor_settings = SensorSettings(st, self.request_rtx)
        self.sensor_settings.request_rebuild = lambda: defer(self.inspector.build)
        self.left_panel.mount_table = self.mount_table
        self.inspector.sensor_settings = self.sensor_settings
        self.left_panel.build()
        self.inspector.build()
        StatusBar(mk("Status", height=30, flags=ui.WINDOW_FLAGS_NO_SCROLLBAR), st, self.log_store, self.toggle_log)
        self.log_panel = LogPanel(mk("Log", width=700, height=260), self.log_store)
        self.windows["Log"].visible = False
        from .ui import theme
        for n in ("Status", "Log"):
            self.windows[n].frame.style = theme.style()
        self.coverage_model = CoverageModel(st)
        self.side_view = SideView(None, st, self.coverage_model)   # drawn over the viewport (overlay), not a docked window
        self.coverage_panel = CoveragePanel(st, self.coverage_model, self.side_view, None)
        self.inspector.coverage_panel = self.coverage_panel
        from .drive_view import DriveView, RunController
        from .rig_view import RigView
        self.inspector.rig_view = RigView(st)
        self.question.save_as = self.inspector.rig_view.open_save_as   # R-A5: an example rig's Save opens Save as
        self.run_controller = RunController(st, release_hook=self.release_for_run, restore_hook=self.restore_after_run,
                                            busy_hook=lambda: self._run_busy)
        from .ui import calibration_screen, drive_screen
        self.run_controller.start = drive_screen.start_handler(st, self.run_controller)   # D4: asks before saving
        self.drive_view = DriveView(st, self.run_controller)
        self.inspector.drive_view = self.drive_view
        from .recordings_view import RecordingsView
        self.recordings_view = RecordingsView(st, self.run_controller)
        self.inspector.recordings_view = self.recordings_view
        from .calibration_view import CalibrationController, CalibrationView
        self.calibration_controller = CalibrationController(st, self.run_controller, release_hook=self.release_for_run,
                                                            restore_hook=self.restore_after_run,
                                                            busy_hook=lambda: self._run_busy,
                                                            lighting_hook=lambda: self.display_lighting)
        self.calibration_controller.start = calibration_screen.start_handler(st, self.calibration_controller)   # D4
        self.inspector.calibration_view = CalibrationView(st, self.calibration_controller)
        self.left_panel.recordings_view = self.recordings_view
        from .scene_setup import ViewClip
        self.view_clip = ViewClip(self.viewport_window.viewport_api)
        self.overlay = ViewportOverlay(st, self.veh_xyz, self.veh_yaw, self.viewport_window,
                                       view=lambda: self.prefs.view if self.prefs is not None else "3d",
                                       follow=lambda: bool(self.prefs is not None and self.prefs.follow_selection))
        self.overlay.drive_view = self.drive_view
        self.overlay.recordings_view = self.recordings_view
        self.overlay.rig_view = self.inspector.rig_view
        self.overlay.side_view = self.side_view
        from .ui.camera_move import CameraMover
        self.camera = CameraMover(lambda: self.stage, lambda: bool(self.prefs.animations), carb.log_info)
        self.overlay.view_hooks = dict(set_view=self.set_view, frame_selected=self.frame_selected,
                                       set_follow=self.set_follow)
        self.overlay.rebuild()
        self._build_bottom()
        self._build_hotkeys()

    # ------------------------------------------------------------------ redesigned shell (top bar, panels, bottom panel)
    def _build_shell(self, mk):
        from .ui.anim import AnimDriver
        from .ui.layout import LayoutSettings, StudioLayout
        from .ui.top_bar import TopBar
        st, vpw = self.state, self.viewport_window
        vpw.get_frame("mybots.studio.scene")                # z order: the overlay's frames lie under the panel layout
        vpw.get_frame("mybots.studio.overlay")
        self.anim = AnimDriver(lambda: bool(self.prefs.animations))
        self.layout = StudioLayout(vpw, self.prefs, self.save_prefs, self.anim, developer=lambda: st.developer,
                                   step=lambda: st.step)
        self.windows["Panel"], self.windows["Inspector"] = self.layout.hosts["left"], self.layout.hosts["right"]
        self.layout_settings = LayoutSettings(self.layout, self.prefs, self.save_prefs)
        from .ui.help_overlay import HelpOverlay
        self.help_overlay = HelpOverlay(developer=lambda: st.developer)
        self.top_bar = TopBar(mk("Steps", height=48, flags=ui.WINDOW_FLAGS_NO_SCROLLBAR), st, self.undo,
                              self.display_lighting, self.prefs, self.save_prefs, self.toggle_layout,
                              on_help=self.help_overlay.toggle)

    def _build_bottom(self):
        from .coverage_view import SideView
        from .ui.bottom_panel import BottomPanel
        self.overlay.set_frame(self.layout.center)          # the 3D-view controls in the free middle, not under a panel
        self.bottom_side_view = SideView(None, self.state, self.coverage_model)
        self.bottom_panel = BottomPanel(self.layout.bottom, self.state, self.layout, self.log_store, self.prefs,
                                        self.save_prefs, self.overlay, self.bottom_side_view,
                                        lambda: getattr(self, "last_rtx", None), self.toggle_log)
        self.overlay.inset_elsewhere = self.bottom_panel.shows_inset
        if self.top_bar is not None:                        # B3: the top-bar problem count opens the Problems tab
            self.top_bar.on_problems = lambda: self.bottom_panel.set_tab("problems")
            self.top_bar.schedule()

    def _build_hotkeys(self):
        """Keyboard shortcuts (core/shortcuts.SHORTCUTS) in the Studio's hotkey context; the same Commands object is
        what a Kit test calls (``ext.shortcuts.run("undo")``)."""
        from .core.shortcuts import FOCUS, Commands
        from .ui.hotkeys import StudioHotkeys, StudioShortcutHooks
        from .views import defer
        FOCUS.defer = defer                                 # end_edit drops a field one frame later (core/shortcuts.EditFocus)
        self.shortcuts = Commands(self.state, self.undo, StudioShortcutHooks(self), log=carb.log_info)
        self.hotkeys = StudioHotkeys(self.ext_id, self.shortcuts)
        self.hotkeys.set_active(not self.state.developer)   # Developer mode: no keyboard shortcut (ui/hotkeys.py)

    # ------------------------------------------------------------------ 3D view: views, framing, camera moves (redesign)
    def _view_frame(self):
        """(camera, hfov, viewport w, h, free-middle offset px, free-middle w, h) of the 3D view now."""
        from .core import view3d as V
        from .ui.camera_move import read_camera
        cam = read_camera(self.stage) if self.stage is not None else None
        hfov = cam[2] if cam else 60.0                      # the Kit viewport camera's own value when it can be read
        vw, vh = self.layout.viewport_size() if self.layout else (0.0, 0.0)
        d = self.layout.drawn if self.layout else {}
        left, right, bottom = (float(d.get(k, 0)) for k in ("left", "right", "bottom"))
        off = V.free_middle_offset(vw, vh, left, right, bottom) if vw > 0 and vh > 0 else (0.0, 0.0)
        fw, fh = max(1.0, vw - left - right), max(1.0, vh - bottom)
        return cam, hfov, vw, vh, off, fw, fh

    def set_view(self, view: str, animate: bool = True):
        """Front / Side / Top / 3D: the camera moves to the view of the car (remembered in the prefs file). The top
        view shows the distance grid. Never resizes or re-allocates the viewport (only the camera transform moves).
        Top with a mount selected whose guide the Top view FILLS (core/zones.filled_zones), when a selection moves the
        camera today (Follow selection on, not paused, Sensors / Coverage; see _on_event): the Top view of that mount
        fitted to its whole guide and the car (_frame_mount, as frame_selected; user 2026-12-23 item 2, shot 14)."""
        from .core import view3d as V
        if view not in V.VIEWS or self.stage is None or self._run_busy:
            return None
        self.prefs.view = view
        self.save_prefs()
        cam, hfov, vw, vh, off, fw, fh = self._view_frame()
        free_hfov, aspect = (V.narrowed_hfov(hfov, fw, vw), fw / fh) if vw > 0 and vh > 0 else (hfov, 16 / 9)
        eye, tgt = V.view_pose(view, V.car_box(self.state.vehicle.geometry), self.veh_xyz, self.veh_yaw, free_hfov,
                               aspect, hall=self.state.car_place.startswith("hall"))
        why = f"{view} view"
        fit = self._top_fit_target() if view == "top" else None
        if fit is not None:                                 # the Top look direction (view_pose), the mount framed
            eye, tgt = self._frame_mount(fit[0], fit[1], "top", eye, tgt, hfov, vw, vh, fw, fh)
            why = f"top view, fit {self.state.selected_mount}"
        if view != "3d":
            eye, tgt = V.shift_to_free_middle(eye, tgt, off[0], off[1], vw, vh, hfov)
        self._move_camera(eye, tgt, why, animate)
        from .views import defer
        defer(self.overlay.rebuild)                         # the grid (top view) and the view buttons
        return view

    def _top_fit_target(self):
        """(mount, filled zones) when choosing Top frames the selected mount fitted to its filled guide, else None:
        the same conditions as the camera move on a selection (_on_event: Follow selection on, not paused, Sensors /
        Coverage) and a guide the Top view fills for that mount."""
        from .core import zones as Z
        st = self.state
        if not (st.selected_mount and self.prefs.follow_selection and not self.follow_selection_paused
                and st.step in ("Sensors", "Coverage")):
            return None
        m = st.vehicle.selectable.get(st.selected_mount)
        fills = Z.filled_zones(getattr(self.overlay, "zones", None) or [], st.selected_mount, st.step, "top")
        return (m, fills) if m is not None and fills else None

    def _frame_mount(self, m, fills, view, eye0, tgt0, hfov, vw, vh, fw, fh):
        """(eye, target) framing mount `m` in `view` from the look direction eye0 -> tgt0 (before the free-middle
        shift). The eye stays outside every zone the view FILLS (`fills`, core/zones.zone_plan; since the user decision
        2026-12-19 only the Top view fills, and only the selected zone), each zone tested from its own mount. Top with
        a filled guide: the whole drawn guide and the car corners in the free middle with MARGIN (V.fit_top_pose;
        shot 14), the mount the target, the look direction kept."""
        from .core import fov as F
        from .core import view3d as V
        from .core import zones as Z
        st = self.state
        lo, hi = V.car_box(st.vehicle.geometry)
        centre = F.vehicle_to_world(tuple((lo[i] + hi[i]) / 2 for i in range(3)), self.veh_xyz, self.veh_yaw)
        own = [(z, st.vehicle.selectable.get(z.mount)) for z in fills]
        own = [(z, zm) for z, zm in own if zm is not None]
        blocked = (lambda p: any(Z.zone_contains(z, zm, self.veh_xyz, self.veh_yaw, p) for z, zm in own)) if own else None
        mw = F.mount_world(m, self.veh_xyz, self.veh_yaw)
        eye, tgt = V.mount_pose(view, mw, centre, eye0, tgt0, blocked)
        if view == "top" and fills:                         # shot 14: the whole drawn guide (and the car) in the picture
            pts = [p for z in fills if z.flat is not None for p in z.flat.positions]
            pts += [F.vehicle_to_world((x, y, lo[2]), self.veh_xyz, self.veh_yaw) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])]
            free_hfov, aspect = (V.narrowed_hfov(hfov, fw, vw), fw / fh) if vw > 0 and vh > 0 else (hfov, 16 / 9)
            eye, tgt = V.fit_top_pose(mw, eye, tgt, pts, free_hfov, aspect)
        return eye, tgt

    def frame_selected(self):
        """Move the camera to the selected mount (F, follow selection); with nothing selected, to the current view of
        the car."""
        from .core import view3d as V
        from .core import zones as Z
        st = self.state
        if self.stage is None or self._run_busy:
            return None
        m = st.vehicle.selectable.get(st.selected_mount) if st.selected_mount else None
        if m is None:
            return self.set_view(self.prefs.view)
        cam, hfov, vw, vh, off, fw, fh = self._view_frame()
        if cam is None:
            return None
        fills = Z.filled_zones(getattr(self.overlay, "zones", None) or [], st.selected_mount, st.step, self.prefs.view)
        eye, tgt = self._frame_mount(m, fills, self.prefs.view, cam[0], cam[1], hfov, vw, vh, fw, fh)
        eye, tgt = V.shift_to_free_middle(eye, tgt, off[0], off[1], vw, vh, hfov)
        self._move_camera(eye, tgt, f"frame {st.selected_mount}")
        return st.selected_mount

    def set_follow(self, on: bool):
        self.prefs.follow_selection = bool(on)
        self.save_prefs()

    def _move_camera(self, eye, tgt, why: str, animate: bool = True):
        if self.camera is None:
            from .scene_setup import frame_camera
            frame_camera(self.stage, eye, tgt)
            return
        if animate:
            self.camera.move_to(eye, tgt, why)
        else:
            self.camera.stop()
            self.camera._apply(eye, tgt)

    def toggle_layout(self):
        if self.layout_settings is not None:
            self.layout_settings.toggle()

    def _load_prefs(self):
        """The Studio's own per-user UI settings file (workspace/studio_ui/prefs-<user>.json); Kit's persistent
        settings stay off (mybots.studio.app.kit:52)."""
        from .core.ui_state import PREFS_ENV, UiPrefs, prefs_path
        self.prefs_path = prefs_path(REPO)
        if os.environ.get(PREFS_ENV):
            carb.log_info(f"[ui-prefs] {PREFS_ENV}: {self.prefs_path} (not the per-user file)")
        self._prefs_found = self.prefs_path.is_file()
        self.prefs = UiPrefs.load(self.prefs_path, carb.log_warn)

    def save_prefs(self):
        if self.prefs is None or self.prefs_path is None:
            return
        try:
            self.prefs.save(self.prefs_path)
        except Exception as e:                              # noqa: BLE001  (a settings file must not stop the Studio)
            carb.log_warn(f"[ui-prefs] {self.prefs_path} not written: {e}")

    def _dock(self):
        vp = ui.Workspace.get_window("Viewport")
        w = self.windows
        from .chrome import start_ratios                     # UI pass A6: exactly 57 / 33 px in Kit's dock arithmetic
        top, bottom = start_ratios(vp, self.state.developer)
        # 2A (owner message 14; fix round 2026-12-26): the header spans the whole window in both modes. It is docked on
        # top of Kit's whole dockspace (its root node), so in Developer mode Kit's toolbar, Stage and Property panels
        # start below it and it covers none of them (Kit's menu bar is above the dockspace). Without that window (Kit's
        # debug builds): on top of the Viewport, as before.
        root = ui.Workspace.get_window("DockSpace") or vp
        w["Steps"].dock_in(root, ui.DockPosition.TOP, top)
        w["Status"].dock_in(vp, ui.DockPosition.BOTTOM, bottom)
        for win in w.values():
            if not isinstance(win, ui.Window):              # the overlay panels of the redesigned layout
                continue
            try:
                win.dock_tab_bar_visible = False
            except Exception:
                pass
        # Fixed layout (owner decision 2026-11-23): the 3D viewport is allocated once at one size and kept. Every screen
        # uses the same docked windows at the same widths; non-3D screens draw over the viewport. Each re-allocation of
        # the viewport's RTX render target leaks ~150 MiB (a known limitation), so screens never hide, resize or toggle it.
        # Redesign (D2 Option A): only the top bar and the status strip are docked; the side and bottom panels are
        # overlay panels over the viewport (ui/layout.py), so resizing them never touches the viewport.
        omni.kit.async_engine.run_coroutine(self._settle_layout())
        self._apply_step()
        self._apply_chrome()

    async def _settle_layout(self):
        """After the dock has laid out: first start (no prefs file) sizes from the viewport (3D view about 60 %)."""
        from .core.ui_shell import default_sizes
        from .scene_setup import frames
        await frames(10)
        vw, vh = self.layout.viewport_size()
        if not self._prefs_found and vw > 0 and vh > 0:
            for k, px in default_sizes(vw, vh).items():
                self.prefs.set_panel_size(k, px)
            self.save_prefs()
        self.layout.apply(force=True)
        from .chrome import schedule_bar_heights; schedule_bar_heights()   # noqa: E702  UI pass A6c: bars' re-set
        await frames(10)
        if self.prefs.view != "3d":
            self.set_view(self.prefs.view, animate=False)   # the remembered view, once the panel sizes are known
        self.timing["layout"] = dict(mode="overlay", panels=dict(self.layout.drawn),
                                     viewport=[round(self.viewport_window.width), round(self.viewport_window.height)])

    def _apply_chrome(self):
        from .chrome import apply
        apply(self.state.developer, self.viewport_window)

    def _apply_step(self):
        """A screen change only changes window CONTENTS (fixed layout, see _dock). It never touches the viewport."""
        omni.kit.async_engine.run_coroutine(self._sample_gpu_mem())

    async def _sample_gpu_mem(self, settle_frames: int = 60):
        """The Studio's GPU memory after a screen change (restart notice above +2 GiB, core/run_mode.py)."""
        from mybots_runtime import gpu_env
        from .scene_setup import frames
        import asyncio
        await frames(settle_frames)
        mib = await asyncio.get_event_loop().run_in_executor(None, gpu_env.process_mem_mib, os.getpid())   # off the UI thread
        self.state.set_gpu_mem(mib)

    def toggle_log(self):
        w = self.windows["Log"]
        w.visible = not w.visible
        if w.visible:
            self.log_panel.build()

    # ------------------------------------------------------------------ events
    def _on_event(self, e):
        from .views import defer
        st = self.state
        self._sync_display_lighting()                       # first: a live view announces "starting" before its sensor exists
        if e.kind == "step":
            defer(self._apply_step)
            defer(self.overlay.rebuild)
            if self.layout:
                defer(self.layout.refresh)
            if st.step != "Sensors" and st.rtx_output:
                self.request_rtx(None)
            if st.step != "Coverage" and self.live_view:
                self.live_view.stop()
        elif e.kind == "place":
            defer(self._place)
        elif e.kind == "display" and "developer" in e.detail:
            defer(self._apply_chrome)
            if self.hotkeys:
                self.hotkeys.set_active(not st.developer)   # Developer mode: no keyboard shortcut (ui/hotkeys.py)
            if self.help_overlay is not None and self.help_overlay.open:
                defer(self.help_overlay.build)              # its Developer mode line
            defer(self.overlay.rebuild)
            if self.layout:
                defer(self.layout.refresh)
        elif e.kind == "display" and "side_view" in e.detail:
            defer(self.overlay.rebuild)
        elif e.kind in ("run", "run_tick") or (e.kind == "display" and "drive" in e.detail):
            if st.step == "Drive":
                self._drive_overlay_tick()
        elif e.kind == "rec":
            if st.step == "Recordings":
                self._drive_overlay_tick()
        elif e.kind in ("selection", "rig", "display", "rtx"):
            if e.kind == "rig" and st.rtx_output and e.detail.get("sensor") == st.rtx_output.get("sensor_id") \
                    and e.detail.get("action") in ("assign", "remove"):
                self._clear_rtx()                           # the sensor changed: its RTX output is stale
            if e.kind == "rig" and st.live_view and e.detail.get("sensor") == st.live_view.get("sensor_id"):
                self.live_view.stop()
            if e.kind == "rig" and e.detail.get("action") == "restore":   # undo / redo: any sensor may have changed
                if st.rtx_output:
                    self._clear_rtx()
                if self.live_view:
                    self.live_view.stop()
            defer(self._rebuild_overlay)                    # one frame later: the event may come from a control that the rebuild deletes
            if e.kind == "selection" and e.detail.get("mount") and self.camera is not None \
                    and self.prefs.follow_selection and not self.follow_selection_paused and st.step in ("Sensors", "Coverage"):
                defer(self.frame_selected)                  # smooth move to the mount; any input stops it

    def _rebuild_overlay(self):
        t = time.perf_counter()
        self.overlay.rebuild()
        self.timing["last_overlay_update_ms"] = round((time.perf_counter() - t) * 1000, 2)

    def _drive_overlay_tick(self):
        from .views import defer
        if getattr(self, "_drive_pending", False):
            return
        self._drive_pending = True

        def run():
            self._drive_pending = False
            self.overlay._frame_widgets()
        defer(run)

    def _place(self):
        from .scene_setup import place_vehicle
        sp = self.spawns[self.state.car_place]
        self.veh_xyz, self.veh_yaw = tuple(float(v) for v in sp["xyz_m"]), float(sp["yaw_deg"])
        if self.live_view:
            self.live_view.stop()
        self._clear_rtx()
        place_vehicle(self.stage, self.veh_xyz, self.veh_yaw)
        self.overlay.move_vehicle(self.veh_xyz, self.veh_yaw)
        if self.display_lighting:
            self.display_lighting.refresh()                 # the display lights follow the car
        self._frame_view()

    # ------------------------------------------------------------------ run architecture (owner decision 2026-11-23)
    async def release_for_run(self, variant="garage_10hz", force=frozenset()):
        """Before a run (core/run_mode.py): stop every Studio sensor, stop viewport rendering and - in the closed_10hz
        variant - close the stage. Each step that fails is returned as a fallback (never silent); `force` makes a step
        fail on purpose (tests). Returns stage / viewport actually in effect and the Studio's GPU memory (nvidia-smi)."""
        import omni.usd
        from mybots_runtime import gpu_env
        from .core import run_mode as RM
        from .scene_setup import frames
        plan = RM.VARIANTS[variant]
        self._run_busy = True                               # until restore_after_run has finished
        fallbacks = []
        try:                                                # display lighting OFF for the whole run (released in restore_after_run)
            self.display_lighting.hold_while("run", True, "run start")
        except Exception as e:                              # noqa: BLE001  (logged by the guard; recorded, never silent)
            fallbacks.append(RM.fallback("display_lighting_off", e, "display lighting state unknown"))
        before = gpu_env.process_mem_mib(os.getpid())
        if self.live_view:
            self.live_view.stop()
        self._clear_rtx()
        await frames(5)
        # The viewport is never paused by toggling updates (each re-enable re-allocates the render target and leaks);
        # it renders at the run monitor's 10 Hz loop rate, which re-allocates nothing (tests/studio/probe_gpu_memory.py).
        viewport = "on" if self.viewport_window.viewport_api.updates_enabled else "off"
        stage = "kept"
        if plan["stage"] == "closed":
            try:
                if "stage_close" in force:
                    raise RuntimeError("forced fallback (test)")
                await omni.usd.get_context().close_stage_async()
                self.stage = None
                stage = "closed"
            except Exception as e:                          # noqa: BLE001
                fallbacks.append(RM.fallback("stage_close", e, "garage kept loaded"))
        for _ in range(3):
            await frames(30)
        after = gpu_env.process_mem_mib(os.getpid())
        carb.log_info(f"[mybots.studio] run monitor: stage {stage}, viewport {viewport}; Studio GPU memory {before} -> {after} MiB")
        return dict(before_mib=before, after_release_mib=after, stage=stage, viewport=viewport, fallbacks=fallbacks)

    async def restore_after_run(self, run_dir, release=None):
        """After a run (finished or stopped): back to the garage (reload it only if it was closed, otherwise just
        resume viewport rendering) and open the run in Recordings."""
        import time as _t
        from mybots_runtime import gpu_env
        from .scene_setup import open_garage
        t0 = _t.time()
        reloaded = self.stage is None or (release or {}).get("stage") == "closed"
        try:
            if reloaded:
                self.stage, self.veh_xyz, self.veh_yaw, _p = await open_garage(self.pins, self.state.car_place)
        finally:
            self._run_busy = False
            if self.display_lighting:
                self.display_lighting.hold_while("run", False)   # the user's choice again (on the reloaded stage too)
        if reloaded:
            self.rtx = self._guarded_rtx(self.state.vehicle, self.state.profiles)
            self.live_view.rtx = self.rtx
            self.overlay.move_vehicle(self.veh_xyz, self.veh_yaw)
            self._frame_view()
        if run_dir is not None:
            self.state.select_recording(str(run_dir))
            self.state.set_step("Recordings")               # Recordings draws over the viewport
        mib = gpu_env.process_mem_mib(os.getpid())
        self.state.set_gpu_mem(mib)
        return dict(reloaded=reloaded, s=round(_t.time() - t0, 2), mib=mib)

    def _clear_rtx(self):
        self._rtx_request += 1                              # a capture that is still running shows nothing any more
        self.overlay.rtx_points = self.overlay.rtx_dist = self.overlay.rtx_range = self.overlay.rtx_scan_m = None
        self.overlay.set_inset(None)
        self.state.rtx_output = None
        if self.display_lighting:
            self.display_lighting.hold_while("rtx_output", False)

    # ------------------------------------------------------------------ display lighting (display only) and its guard
    def _init_display_lighting(self):
        from .core.display_lighting import DisplayLighting, author_display_light, is_authored
        self.display_lighting = DisplayLighting(
            author=lambda on: author_display_light(self.stage, on, self.veh_xyz or (0.0, 0.0, 0.0), self.veh_yaw or 0.0),
            log=carb.log_info, log_error=carb.log_error, wish=False,   # D5: OFF at start
            probe=lambda: is_authored(self.stage))

    def _sync_display_lighting(self):
        """The guard for in-process sensor work that is announced through the state: the Coverage live view
        (LiveView._run emits "live" with state "starting" before it creates its sensor) and the end of RTX output."""
        dl, st = self.display_lighting, self.state
        if dl is None:
            return
        if not st.rtx_output:
            dl.hold_while("rtx_output", False)
        live = bool(st.live_view and st.live_view.get("state") in ("starting", "running"))
        try:
            dl.hold_while("live_view", live, "live view")
        except Exception:                                   # noqa: BLE001  (logged by the guard): no sensor with the light state unknown
            if self.live_view:
                self.live_view.stop()

    def open_rig(self, path, rig=None):
        """Open the rig file `path` (refusals: core/startup.open_rig, incl. D4 removed sensors). `rig`: an in-memory rig
        already checked by core/startup.start_rig (the empty D4 start rig, not yet a file). Bug 35 (owner message 12):
        every check runs first (_open_checks); the open rig, its path, its saved / unsaved state and the vehicle are
        replaced only after all of them passed. A refusal, or an error while the file is read or checked, keeps them."""
        if not path:
            return
        try:
            checked = self._open_checks(path, rig)
        except Exception as e:                              # noqa: BLE001  (an error refuses the file: the open rig stays)
            import traceback
            from .core.startup import refused_message
            from .core.state import OPEN_ERROR
            carb.log_error(f"[mybots.studio] rig {path} not opened: {e}\n{traceback.format_exc()}")
            checked = refused_message(Path(path), OPEN_ERROR)
        if isinstance(checked, str):
            return self._refuse(path, checked)
        rig, pins, vehicle, unused, issues = checked
        swap = pins.vehicle.tag != self.pins.vehicle.tag
        if swap:
            if self.live_view:
                self.live_view.stop()
            self._clear_rtx()
            self.pins = pins
            self.state.set_vehicle(vehicle, pins.vehicle.tag, self._vehicle_info(pins))
        self.state.pins_info.pop("rig_load_error", None)
        self.state.pins_info.pop("vehicle_not_changed", None)
        self.state.rig, self.state.rig_path, self.state.dirty = rig, Path(path), False
        self.state.fields_not_used, self.state.issues = unused, issues     # Q8 and the rig check, made by _open_checks
        self.state._emit("rig", action="open", path=str(path))
        if swap:
            import asyncio
            self._swap_task = asyncio.ensure_future(self._swap_vehicle())

    def _open_checks(self, path, rig):
        """open_rig's checks, before anything changes: the refusal (text), or (rig, pins, vehicle, the fields of the file
        this version does not use, the rig's issues with that vehicle)."""
        if rig is None:
            from .core.startup import open_rig as _open
            rig, err = _open(path)
            if err:
                return err
        from mybots_runtime.pins import Pins
        tag = (rig.vehicle or {}).get("tag")
        if not Pins.installed(tag, COMPAT):   # never opened with another vehicle in its place
            why = f"was made for vehicle {tag}, which is not installed" if tag else "does not say which vehicle it was made for"
            return f"Rig not opened: '{rig.name}' {why}. ({path})"
        pins = Pins.for_rig(rig, COMPAT)   # a rig opens with the vehicle it was made for
        vehicle, vehicle_tag = self.state.vehicle, self.state.pinned_vehicle_tag
        if pins.vehicle.tag != self.pins.vehicle.tag:
            if self._run_busy or (self.state.run or {}).get("state") in ("releasing", "starting", "running"):
                return f"Rig '{rig.name}' needs vehicle {pins.vehicle.tag}: the vehicle cannot change during a run."
            if self._swap_task is not None and not self._swap_task.done():
                return "The vehicle is still being changed. Try again in a moment."
            chk = pins.check("vehicle")
            if not chk.ok:
                return f"Rig '{rig.name}' needs vehicle {pins.vehicle.tag}: " + "; ".join(chk.problems)
            from mybots_runtime.vehicle.release import VehicleRelease
            vehicle, vehicle_tag = VehicleRelease.from_pin(pins.vehicle), pins.vehicle.tag
        from .core.state import fields_not_used
        unused = fields_not_used(path)   # Q8: this file's fields that this version does not use
        return rig, pins, vehicle, unused, self.state.check_rig(rig, Path(path), vehicle, vehicle_tag, unused)

    # ------------------------------------------------------------------ RTX output (on request)
    def request_rtx(self, sensor_id):
        if sensor_id is None:
            self._clear_rtx()
            self.state.set_rtx_output(None)
            return
        omni.kit.async_engine.run_coroutine(self._rtx(sensor_id))

    async def _rtx(self, sensor_id):
        import asyncio
        from .rtx_output import points_to_world
        st = self.state
        self._clear_rtx()
        mine = self._rtx_request
        st.set_rtx_output(dict(sensor_id=sensor_id, state="starting"))
        try:
            self.display_lighting.hold_while("rtx_output", True, "RTX output")   # before any sensor exists; released in _clear_rtx
            if self._swap_task is not None:
                await self._swap_task                       # the vehicle is being changed
            async with self._capture_lock():                # one capture at a time
                s = st.rig.sensor(sensor_id)
                if mine != self._rtx_request or s is None:
                    return
                # a stalled main thread is aborted by the watchdog (watchdog.json + Kit log); a slow one by this timeout
                with self.watchdog.phase(f"RTX output: {sensor_id} ({s.type})", CAPTURE_BUDGET_S):
                    res = await asyncio.wait_for(self.rtx.capture(s), timeout=CAPTURE_BUDGET_S + 15)
            if mine != self._rtx_request:                   # hidden, another sensor, rig or vehicle meanwhile
                return
            if res["type"] == "lidar":
                pts = res["points_sensor"]
                if not len(pts):
                    raise RuntimeError(f"no lidar returns in {res['seconds']} s ({res['diag']})")
                # display limit (unchanged since the first Studio commit): the 3D view draws every second point of
                # the scan; the full scan stays in res["points_sensor"] (self.last_rtx, the top-down picture). The
                # RTX output is never recorded; recordings and ROS 2 output have their own full-scan path.
                self.overlay.rtx_points = points_to_world(pts[::2], res["pose"])
                # colour by distance from the sensor (user 2026-12-24)
                import numpy as np
                from .core import view3d as V
                from .core.zones import lidar_range
                self.overlay.rtx_dist = np.linalg.norm(np.asarray(pts[::2], float)[:, :3], axis=1)
                self.overlay.rtx_range = lidar_range(st, s)
                # the scale top ONCE, over ALL points of the scan; the same value for the top-down picture
                res["scale_m"] = self.overlay.rtx_scan_m = V.scan_scale_m(
                    np.linalg.norm(np.asarray(pts, float)[:, :3], axis=1))
                from .core.ui_shell import lidar_points_summary
                prof = st.profile_of(s)
                summ = lidar_points_summary(len(pts), len(self.overlay.rtx_points),
                                            getattr(prof, "rate_hz", None) if prof is not None else None,
                                            res["seconds"])
            else:
                if res["rgb"] is None:
                    raise RuntimeError(f"no camera frame in {res['seconds']} s")
                self.overlay.set_inset(res["rgb"])
                summ = f"{res['rgb'].shape[1]}x{res['rgb'].shape[0]} frame (the capture took {res['seconds']} s)"
            self.last_rtx = res
            st.set_rtx_output(dict(sensor_id=sensor_id, state="shown", summary=summ))
        except asyncio.TimeoutError:
            if mine != self._rtx_request:
                return
            carb.log_error(f"[mybots.studio] RTX output {sensor_id}: no result in {CAPTURE_BUDGET_S + 15:.0f} s - aborted")
            st.set_rtx_output(dict(sensor_id=sensor_id, state="failed",
                                   error=f"no result in {CAPTURE_BUDGET_S + 15:.0f} s - capture aborted (see Log)"))
        except Exception as e:                              # noqa: BLE001
            carb.log_error(f"[mybots.studio] RTX output failed: {e}")
            if mine != self._rtx_request:
                return
            st.set_rtx_output(dict(sensor_id=sensor_id, state="failed", error=str(e)))
