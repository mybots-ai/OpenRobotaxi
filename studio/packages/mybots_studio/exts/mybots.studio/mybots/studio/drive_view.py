"""Drive (M5_SCREENS.md screens 5-7): setup (rig + route + time + mode), Run with rig, Preview drive (keyboard).

Both modes run the REAL runtime in a separate process, the path the M4 tests use:
    python3 -m mybots_runtime.cli_run --rig <saved rig> --route R --run-dir workspace/runs/<id> --mode record|preview ...
(cli_run -> Isaac python.sh -m mybots_runtime.sim.run_route -> Session). The Studio never simulates itself; it reads
the run directory (events, sensor frames, summary, manifest, live/ chase images) and writes only two files there:
control.json (held keys, Preview drive) and stop (graceful Stop).
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import omni.kit.app
import omni.kit.async_engine
import omni.ui as ui

from .core import active_runs as AR
from .core import drive_core as D
from .core import run_mode as RM
from .core.rig_words import rig_display_name  # screen fix 1: the file name, as the top bar
from .core.paths import repo_root


def fps_text(fps) -> str:
    """Preview window line with the LIVE visible frame rate (updated as frames arrive). D22: "the simulation"."""
    return f"Chase camera (streamed from the simulation) - {fps or 0} fps shown live - this is not a sensor"

KEYS = {"W": "W", "S": "S", "A": "A", "D": "D", "UP": "UP", "DOWN": "DOWN", "LEFT": "LEFT", "RIGHT": "RIGHT",
        "SPACE": "SPACE", "R": "R"}


def _rgba(rgb):
    h, w = rgb.shape[:2]
    return np.concatenate([rgb[..., :3], np.full((h, w, 1), 255, np.uint8)], axis=-1)


class RunController:
    def __init__(self, state, release_hook=None, restore_hook=None, busy_hook=None):
        self.state = state
        self.release_hook, self.restore_hook = release_hook, restore_hook   # run architecture (owner 2026-11-23)
        self.busy_hook = busy_hook                          # True while the Studio returns to the garage after a run
        self.gpu_log = []
        self.proc = None
        self.run_dir = None
        self.keys = set()
        self._seq = 0
        self._kb_sub = None
        # Bug 11 (fix round 2026-12-26): set by ui/hotkeys.StudioShortcutHooks in the redesigned app; True while the
        # help or the Layout window (or a question) is in front of the screen
        self.window_in_front = None
        state.subscribe(self._on_state)
        self.snapshot = None
        self.trail = []
        self.started = None

    # ------------------------------------------------------------------ start / stop
    def start(self, override: dict = None):
        """Start a run. override (Recordings 'Re-run with same inputs'): {'rig': path, 'route', 'time_of_day', 'mode',
        'driver'} - the run's own rig copy is used as is."""
        omni.kit.async_engine.run_coroutine(self._start(override))

    def _click_info(self, override=None) -> dict:
        """Review fix S1-M3 (2026-12-25): what this Start or Re-run click asked for: its mode, route and rig name (the
        open rig's name as the top bar shows it; a Re-run: the name in the recording's rig copy, as Recordings shows
        it) and, for a Re-run, the recording it re-runs. Nothing of an earlier run."""
        st = self.state
        o = override or {}
        dv = dict(st.drive, **{k: v for k, v in o.items() if k in ("route", "time_of_day", "mode", "driver")})
        if o.get("rig"):
            from .core.recordings_core import run_rig_name
            rig = run_rig_name(Path(o["rig"]).parent)
        else:
            rig = rig_display_name(st)
        info = dict(mode=dv.get("mode"), route=dv.get("route"), rig=rig)
        if o.get("rerun_of"):
            info["rerun_of"] = o["rerun_of"]
        return info

    async def _start(self, override=None):
        """Never fails silently (acceptance run 2026-11-23: an exception here left the Studio in 'releasing' for good):
        any error becomes a visible failed run, and the Studio goes back to the garage. Review fix S1-M3 (2026-12-25):
        the failure is built from this click only (_click_info, plus what this click itself stored before it failed),
        never merged into the earlier run's state: a failed save of the rig or a failed variant read used to keep the
        old run folder ("Last drive - rig <old>" over the error) or an old refusal (only "Refused: <old>" drawn)."""
        self.release = None
        st = self.state
        before = st.run
        try:
            await self._start_run(override)
        except Exception as e:                              # noqa: BLE001
            import traceback
            import carb
            carb.log_error(f"[mybots.studio] run start failed: {type(e).__name__}: {e}\n{traceback.format_exc()}")
            try:
                self._throttle(False)
                self._stop_stream_display()
            except Exception:                               # noqa: BLE001
                pass
            own = st.run if (st.run is not before and (st.run or {}).get("state") in ("releasing", "starting")) else {}
            try:
                click = self._click_info(override)
            except Exception:                               # noqa: BLE001  (the error below is drawn all the same)
                click = {}
            st.set_run(dict(own, **click, state="failed", error=f"the run could not start: {type(e).__name__}: {e}"))
            restored = None
            if self.restore_hook is not None and self.release is not None:
                try:
                    restored = await self.restore_hook(None, self.release)
                except Exception as e2:                     # noqa: BLE001
                    restored = dict(error=str(e2))
            st.set_run(dict(st.run, restored=restored or dict(reloaded=False)))

    def busy(self):
        """What blocks a start (core/run_mode.busy_run: a Drive or calibration run, or the garage return), else None."""
        return RM.busy_run(self.state.run, self.state.cal_run, bool(self.busy_hook and self.busy_hook()))

    def refusal(self, fresh: bool = False):
        """The visible Start refusal (core/run_mode.start_block): this Studio's own run first, then a run outside this
        Studio or a failed process check (core/active_runs.start_check; user-approved guard 2026-12-22), else None."""
        busy = self.busy()
        return RM.start_block(self.state.run, self.state.cal_run, bool(self.busy_hook and self.busy_hook()),
                              None if busy else AR.start_check(str(repo_root()), fresh=fresh))

    def recheck(self):
        """The "Check again" button: read the process list now (it refreshes the 1 s cache) and rebuild the setup
        screen."""
        AR.start_check(str(repo_root()), fresh=True)
        r = self.state.run or {}
        if r.get("refused") and self.refusal() is None:      # B1 (user 2026-12-23): the check passes, so the stored
            self.state.set_run(None)                          # refusal of the earlier click is cleared
        self.state.recheck_runs()

    def forget_result(self):
        """A Start or Re-run click: the result on screen belongs to the earlier run and must not be drawn under this
        click's outcome (user 2026-12-23: "Clear the old run summary when Start is clicked, including when Start is
        refused"). Kept only while this Studio's own Drive run is active (that run's live picture)."""
        if self.busy() != "a Drive run":
            self.snapshot = None

    async def _start_run(self, override=None):
        st = self.state
        self.forget_result()                                # before any refusal: a refused click shows no old summary
        busy = self.busy()
        # one run at a time, both directions (review 2026-12-17), and none next to a run outside this Studio (2026-12-22)
        refused = RM.busy_refusal(busy) if busy else AR.start_check(str(repo_root()), fresh=True)
        if refused:
            import carb
            carb.log_error(f"[mybots.studio] run not started: {refused}")
            if busy != "a Drive run":                       # never overwrite the state of the Drive run that is active
                st.set_run(dict(state="failed", refused=refused, error=f"the run was not started: {refused}"))
            return
        dv = dict(st.drive, **({k: v for k, v in (override or {}).items() if k in ("route", "time_of_day", "mode", "driver")}))
        rig_path = (override or {}).get("rig")
        if rig_path is None:
            if st.errors or st.simulation_blockers:
                st.set_run(dict(state="failed", refused="the rig cannot be simulated - see the Rig screen",
                                error="the rig cannot be simulated - see the Rig screen"))
                return
            if st.dirty:
                st.save()                                   # Drive uses the saved file ("Save and start")
            rig_path = st.rig_path
        # Run architecture (owner 2026-11-23): the Studio becomes a 10 Hz run monitor (core/run_mode.py). Every step that
        # does not happen as planned is a recorded, visible fallback - never silent.
        variant, force = RM.variant_of(os.environ), RM.forced(os.environ)
        if dv["mode"] == "preview":
            variant = "preview_30hz"                        # the Studio shows the streamed chase camera (no sensors)
        st.set_run(dict(state="releasing", mode=dv["mode"], route=dv["route"], variant=variant))
        fallbacks = []
        self.release = dict(stage="kept", viewport="on")
        if self.release_hook is not None:
            try:
                self.release = await self.release_hook(variant, force)
            except Exception as e:                          # noqa: BLE001  (the hook records its own step failures)
                self.release = dict(stage="kept", viewport="on")
                fallbacks.append(RM.fallback("release", e, "garage kept loaded, viewport on"))
        else:
            fallbacks.append(RM.fallback("release", "no release hook", "garage kept loaded, viewport on"))
        fallbacks += self.release.get("fallbacks", [])
        loop_hz = self._throttle(True, fail="loop_rate" in force, hz=RM.VARIANTS[variant]["loop_hz"])
        if loop_hz != RM.VARIANTS[variant]["loop_hz"]:
            fallbacks.append(RM.fallback("loop_rate", f"rate limit read back as {loop_hz}", "Studio loop unthrottled"))   # saved in the run context (manifest): unchanged
        ctx = RM.context(variant, os.getpid(), self.release.get("stage", "kept"), self.release.get("viewport", "on"),
                         loop_hz, fallbacks)
        try:                                                # warm / cold Studio caches, for the RTF tables
            from mybots_runtime.kit_isolation import cache_state
            ctx["studio_kit_cache"] = cache_state("studio")
        except Exception:                                   # noqa: BLE001
            pass
        if fallbacks:
            import carb
            carb.log_error(f"[mybots.studio] run monitor fallbacks: {fallbacks}")
        stamp = time.strftime("%Y%m%dT%H%M%S", time.gmtime())
        preview = dv["mode"] == "preview"
        self.run_dir = repo_root() / "workspace" / "runs" / f"{stamp}_{dv['route']}{'_preview' if preview else ''}"
        self.run_dir.mkdir(parents=True, exist_ok=True)
        cmd = [sys_python(), "-m", "mybots_runtime.cli_run", "--rig", str(rig_path), "--route", dv["route"],
               "--run-dir", str(self.run_dir), "--mode", "preview" if preview else "record", "--time-of-day", dv["time_of_day"],
               "--driver", dv["driver"] if preview else "route", "--max-time", "1800" if (preview and dv["driver"] == "keyboard") else "150",
               *D.DRIVE_TIMEOUT_ARGS]                 # Q18: no wall-clock limit once started (start-up: B-1); a frozen run is ended by its watchdog
        self.stream_path = None
        if preview:
            # frame streaming (shared memory, every tick) instead of PNG snapshots - not sensor data, not recorded
            self.stream_path = Path("/dev/shm") / f"mybots_preview_{os.getpid()}_{stamp}.rgb"
            cmd += ["--live-stream", str(self.stream_path)]
            if os.environ.get("MYBOTS_PREVIEW_KEYS"):     # scripted keys (the events gate)
                cmd += ["--keys-script", os.environ["MYBOTS_PREVIEW_KEYS"]]
        env = dict(os.environ, PYTHONPATH=str(repo_root() / "packages" / "mybots_runtime"))
        env[RM.ENV] = RM.to_env(ctx)                        # metadata for the manifest; the run path is the CLI's
        for k in ("PYTHONHOME", "PYTHONPATH_ORIG", "CARB_APP_PATH", "EXP_PATH", "ISAAC_PATH", "LD_LIBRARY_PATH", "LD_PRELOAD"):
            env.pop(k, None)
        self.keys = set(); self._write_keys()
        self.trail = []
        self.started = time.time()
        self.first_event_wall = None
        with open(self.run_dir / "studio_launch.log", "w") as log:   # the child keeps its own copy (no fd leak)
            self.proc = subprocess.Popen(cmd, cwd=str(repo_root()), env=env, stdout=log, stderr=subprocess.STDOUT)
        if self.stream_path is not None:
            self._start_stream_display()
        st.set_run(dict(state="starting", mode=dv["mode"], route=dv["route"], driver=dv["driver"] if preview else "route",
                        record=dv["record"] and not preview, run_dir=str(self.run_dir), cmd=" ".join(cmd[1:]),
                        studio_gpu=self.release, studio_context=ctx, rerun_of=(override or {}).get("rerun_of")))
        omni.kit.async_engine.run_coroutine(self._sample_studio_gpu())
        if preview and dv["driver"] == "keyboard":
            self._subscribe_keyboard()
        omni.kit.async_engine.run_coroutine(self._monitor())

    def stop(self):
        if self.run_dir is not None and self.proc is not None and self.proc.poll() is None:
            (self.run_dir / "stop").write_text("stop\n")    # graceful: the runtime writes summary + manifest
            if self.state.run:
                self.state.set_run(dict(self.state.run, stopping=True))

    async def _monitor(self):
        app = omni.kit.app.get_app()
        st = self.state
        t_stop = None
        while True:
            for _ in range(15):
                await app.next_update_async()
            if self.keys and not self.keys_allowed():       # Bug 11: a field is edited / a window came in front
                self.release_keys()
            snap = D.read_run(self.run_dir, self.started, first_event_wall=self.first_event_wall)
            self.snapshot = snap
            ev = snap.get("events")
            if ev is not None and self.first_event_wall is None:
                self.first_event_wall = time.time()
            if ev is not None and (not self.trail or abs(self.trail[-1][0] - ev["x"]) + abs(self.trail[-1][1] - ev["y"]) > 0.3):
                self.trail.append((ev["x"], ev["y"]))
            code = self.proc.poll()
            if code is None:
                if st.run and st.run.get("stopping") and t_stop is None:
                    t_stop = time.time()
                if t_stop and time.time() - t_stop > 60:
                    self.proc.terminate()
                if ev is not None and st.run and st.run.get("state") == "starting":
                    st.set_run(dict(st.run, state="running"))
                else:
                    st._emit("run_tick")
                continue
            snap = D.read_run(self.run_dir, self.started, first_event_wall=self.first_event_wall)
            self.snapshot = snap
            info = dict(st.run or {}, state="finished" if snap.get("summary") else "failed", exit_code=code,
                        wall_s=round(time.time() - self.started, 1))
            if snap.get("watchdog"):
                info["error"] = f"runtime watchdog abort: {snap['watchdog'].get('last_progress')}"
            elif snap.get("error"):
                info["error"] = snap["error"]
            if info.get("record") is False and (self.run_dir / "sensors").is_dir():
                shutil.rmtree(self.run_dir / "sensors")     # Recording off: shown live, not kept
                info["sensors_deleted"] = True
            self._unsubscribe_keyboard()
            t_end = time.time()
            self._throttle(False)
            stream_stats = self._stop_stream_display()
            if stream_stats:
                info["preview_display"] = stream_stats
            info["studio_gpu"] = dict(self.release or {}, during_mib_max=max(self.gpu_log) if self.gpu_log else None,
                                      during_samples=len(self.gpu_log))
            st.set_run(info)
            if self.restore_hook is not None:
                info["restored"] = await self.restore_hook(self.run_dir, self.release)
                info["restored"]["s_after_runtime_exit"] = round(time.time() - t_end, 2)
                # Review fix S1-garage (2026-12-25): a click during the garage reload stores its own outcome (a refused
                # Start or Re-run, a Re-run with missing inputs); it is kept. Written back only while the stored run is
                # still this run (same run folder and state).
                now = st.run or {}
                if now.get("run_dir") == info.get("run_dir") and now.get("state") == info.get("state"):
                    st.set_run(dict(info))
            return

    async def _sample_studio_gpu(self):
        """The Studio's own GPU memory while the run is active (nvidia-smi, every ~3 s)."""
        from mybots_runtime import gpu_env
        self.gpu_log = []
        app = omni.kit.app.get_app()
        while self.state.run and self.state.run.get("state") in ("starting", "running"):
            m = gpu_env.process_mem_mib(os.getpid())
            if m is not None:
                self.gpu_log.append(m)
            for _ in range(90):
                await app.next_update_async()

    # ------------------------------------------------------------------ Preview frame stream (option (c), 2026-11-23)
    def _start_stream_display(self):
        """Show every new streamed frame at the Studio's frame rate (30 Hz in Preview) without rebuilding widgets, and
        count the frames actually displayed per second (the visible fps)."""
        import numpy as np
        import omni.ui as _ui
        from mybots_runtime.preview_stream import FrameStreamReader
        self.stream_provider = getattr(self, "stream_provider", None) or _ui.ByteImageProvider()
        self._stream_reader = FrameStreamReader(self.stream_path)
        self._stream_times = []
        self.stream_stats = dict(fps=None, frames=0, size=None)

        def on_update(_e):
            r = self._stream_reader.read_new()
            if r is None:
                return
            px, n, _t = r
            h, w = px.shape[:2]
            rgba = np.empty((h, w, 4), np.uint8); rgba[..., :3] = px; rgba[..., 3] = 255
            self.stream_provider.set_data_array(rgba.reshape(-1), [w, h])
            now = time.perf_counter()
            self._stream_times.append(now)
            self._stream_times = [t for t in self._stream_times if now - t <= 1.0]
            self.stream_stats.update(fps=len(self._stream_times), frames=self.stream_stats["frames"] + 1, size=[w, h])
            self._fps_samples.append(len(self._stream_times))
            lab = getattr(self, "fps_label", None)                 # live fps in the Preview window (owner 2026-11-27)
            if lab is not None and now - getattr(self, "_fps_label_t", 0.0) >= 0.5:
                self._fps_label_t = now
                try:
                    lab.text = fps_text(self.stream_stats["fps"])
                except Exception:                                  # noqa: BLE001  (widget rebuilt meanwhile)
                    self.fps_label = None
        self._fps_samples = []
        self._stream_sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            on_update, name="mybots.preview.stream")

    def _stop_stream_display(self):
        sub = getattr(self, "_stream_sub", None)
        if sub is None:
            return None
        try:
            sub.unsubscribe()
        except Exception:                                   # noqa: BLE001
            pass
        self._stream_sub = None
        s = sorted(self._fps_samples[30:]) or [0]           # skip the first second
        out = dict(frames_shown=self.stream_stats.get("frames"), fps_median=s[len(s) // 2], fps_p10=s[int(0.1 * (len(s) - 1))],
                   size=self.stream_stats.get("size"), transport="shared-memory stream (/dev/shm), every tick")
        try:
            Path(self.stream_path).unlink()
        except OSError:
            pass
        return out

    # ------------------------------------------------------------------ the 10 Hz run monitor (the design, owner 2026-11-23)
    RUN_UI_HZ = RM.MONITOR_HZ

    def _throttle(self, on: bool, fail: bool = False, hz: int = None):
        """While the runtime runs, the Studio's main loop is capped at 10 Hz (the run monitor). Returns the rate limit
        actually in effect (read back), so that a failure is recorded as a fallback. Measured 2026-11-23 on
        garage_exit_short: unthrottled Studio -> runtime RTF 0.12-0.13 with lidar skips/collapses; at 10 Hz -> RTF
        0.19, clean (a known limitation)."""
        import carb
        cs = carb.settings.get_settings()
        if on:
            self._prev_rate = (cs.get("/app/runLoops/main/rateLimitEnabled"), cs.get("/app/runLoops/main/rateLimitFrequency"))
            if not fail:                                    # fail: forced fallback (tests)
                cs.set("/app/runLoops/main/rateLimitEnabled", True)
                cs.set("/app/runLoops/main/rateLimitFrequency", hz or self.RUN_UI_HZ)
            en, hz = cs.get("/app/runLoops/main/rateLimitEnabled"), cs.get("/app/runLoops/main/rateLimitFrequency")
            return int(hz) if en and hz else None           # what is actually in effect
        elif getattr(self, "_prev_rate", None) is not None:
            en, hz = self._prev_rate
            cs.set("/app/runLoops/main/rateLimitEnabled", bool(en))
            if hz:
                cs.set("/app/runLoops/main/rateLimitFrequency", hz)
            self._prev_rate = None

    # ------------------------------------------------------------------ keyboard (Preview drive)
    def _write_keys(self):
        if self.run_dir is None:
            return
        self._seq += 1
        tmp = self.run_dir / "control.json.tmp"
        tmp.write_text(json.dumps(dict(keys=sorted(self.keys), seq=self._seq)))
        os.replace(tmp, self.run_dir / "control.json")

    def keys_allowed(self) -> bool:
        """Bug 11 (fix round 2026-12-26; the owner's D1 "Keys act only on what is in front and visible"): the driving
        keys of a Keyboard preview drive act only while the Drive screen is shown, no text field of the app is being
        edited (core/shortcuts.FOCUS) and no window is in front of it: no question (ui/question.QUESTION; D6 "No key
        reaches anything behind the question"), not the help or the Layout window (window_in_front)."""
        from .core.shortcuts import FOCUS
        if self.state.step != "Drive" or FOCUS.active:
            return False
        try:
            from .ui.question import QUESTION
            if getattr(QUESTION, "open", False):
                return False
        except Exception:                                   # noqa: BLE001  (no question window in this app)
            pass
        front = self.window_in_front
        return not (front is not None and front())

    def release_keys(self):
        """Let go of every held key at once (control.json): the car never keeps a held key."""
        if self.keys:
            self.keys.clear()
            self._write_keys()
            self.state._emit("run_tick")

    def _on_state(self, ev):
        if ev.kind == "step" and self.keys and not self.keys_allowed():
            self.release_keys()                             # another screen: the held keys are let go at once

    def key_event(self, key: str, pressed: bool):
        """Held-key state (the keyboard subscription and the UI tests both call this). Bug 11: a press acts only while
        keys_allowed(); a press that does not act lets go of every held key; a release always acts."""
        k = KEYS.get(key.upper())
        if k is None:
            return
        if pressed and not self.keys_allowed():
            self.release_keys()
            return
        before = set(self.keys)
        (self.keys.add if pressed else self.keys.discard)(k)
        if self.keys != before:
            self._write_keys()
            self.state._emit("run_tick")

    def _subscribe_keyboard(self):
        try:
            import carb.input
            import omni.appwindow
            kb = omni.appwindow.get_default_app_window().get_keyboard()
            inp = carb.input.acquire_input_interface()

            def on_key(e, *_):
                name = str(e.input).split(".")[-1].upper()
                if e.type == carb.input.KeyboardEventType.KEY_PRESS:
                    self.key_event(name, True)
                elif e.type == carb.input.KeyboardEventType.KEY_RELEASE:
                    self.key_event(name, False)
                return True
            self._kb_sub = (inp, kb, inp.subscribe_to_keyboard_events(kb, on_key))
        except Exception as e:                              # noqa: BLE001
            import carb
            carb.log_warn(f"[mybots.studio] keyboard capture unavailable: {e}")

    def _unsubscribe_keyboard(self):
        if self._kb_sub:
            inp, kb, sub = self._kb_sub
            try:
                inp.unsubscribe_to_keyboard_events(kb, sub)
            except Exception:                               # noqa: BLE001
                pass
            self._kb_sub = None


def sys_python():
    """System python (Lanelet2 for the route), as the CLI is documented: python3 -m mybots_runtime.cli_run."""
    for p in ("/usr/bin/python3", shutil.which("python3")):
        if p and Path(p).exists():
            return p
    return "python3"


class DriveView:
    """Inspector side (setup / run status) + the view over the viewport (map / Run with rig / Preview drive)."""

    def __init__(self, state, run: RunController):
        self.state, self.run = state, run
        self.routes = None
        self.map_provider = ui.ByteImageProvider()
        self.cam_provider = ui.ByteImageProvider()
        self.lidar_provider = ui.ByteImageProvider()
        self.chase_provider = ui.ByteImageProvider()
        self._img_cache = {}

    # ------------------------------------------------------------------ data
    def load_routes(self):
        if self.routes is not None:
            return self.routes
        campus = self.state.pins_info["campus_tag"]
        cache = repo_root() / "workspace" / "cache" / f"routes-{campus}.json"
        if not cache.exists():
            env = dict(os.environ, PYTHONPATH=str(repo_root() / "packages" / "mybots_runtime"))
            for k in ("PYTHONHOME", "CARB_APP_PATH", "EXP_PATH", "LD_LIBRARY_PATH", "LD_PRELOAD"):
                env.pop(k, None)
            subprocess.run([sys_python(), "-m", "mybots_runtime.cli_routes", "--out", str(cache)], cwd=str(repo_root()),
                           env=env, capture_output=True, timeout=120)
        self.routes = json.loads(cache.read_text()) if cache.exists() else {"routes": {}, "lane_bounds": []}
        return self.routes

    def _set_image(self, provider, key, rgb):
        provider.set_bytes_data(_rgba(rgb).flatten().tolist(), [rgb.shape[1], rgb.shape[0]])
        self._img_cache[key] = rgb.shape

    def _load_file_image(self, provider, key, path, max_w=None):
        try:
            mt = Path(path).stat().st_mtime
        except OSError:
            return False
        if self._img_cache.get(key + ":src") == (path, mt):
            return True
        from PIL import Image
        try:
            im = Image.open(path); im.load(); im = im.convert("RGB")
        except Exception:                                   # noqa: BLE001  (a file still being written: keep the last image)
            return self._img_cache.get(key) is not None
        if max_w and im.width > max_w:
            im = im.resize((max_w, int(im.height * max_w / im.width)))
        self._set_image(provider, key, np.asarray(im))
        self._img_cache[key + ":src"] = (path, mt)
        return True

    # ------------------------------------------------------------------ inspector side
    def build_panel(self):
        from .ui import drive_screen
        return drive_screen.panel(self)

    def refusal_shown_live(self) -> bool:
        """A refused click whose reason the setup shows right now (with Check again): drawn once, there (B1)."""
        r = self.state.run or {}
        return bool(r.get("refused")) and (self.run.refusal() or "").strip() == str(r["refused"]).strip()

    # ------------------------------------------------------------------ over the viewport
    def build_overlay(self):
        from .ui import drive_screen
        return drive_screen.overlay(self)
