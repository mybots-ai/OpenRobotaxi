"""Calibration screens (SENSOR_ADAPTERS.md section 3.5, row C): start, progress, STOP, result table.

Thin Kit code. Every decision (start refusals, the command, the state sequence, the P2 note, the P3 terminate fallback,
the result rows) is in core/calibration_core.py and unit-tested there. The screen is drawn by ui/calibration_screen.py
(the classic drawing of this file was removed with the classic UI, audit item 17, 2026-12-27).

The runner (Agent C's tools/v020/calibration/runner.py) runs as a child process, the way Drive runs cli_run
(drive_view.py `_start_run`): the same release hook before the start (where the UI branch puts its display-lighting
guard), the 10 Hz run monitor, MYBOTS_STUDIO_CONTEXT, and the restore hook after the exit (without switching screens).
The child gets a session of its own so the P3 fallback can end the whole process group (Isaac's python.sh and anything
it starts), not only the first process.
"""
from __future__ import annotations

import os
import shutil
import signal
import subprocess
import time

import omni.kit.app
import omni.kit.async_engine

from .core import active_runs as AR
from .core import calibration_core as K
from .core import run_mode as RM
from .core.paths import repo_root

LOG_NAME = "studio_calibration.jsonl"                       # the Studio's own log of the run (exit time: 3.5)


def calibration_runs():
    """The calibration run folders: a new run's folder, and the look at the newest run after a restart (Q18)."""
    return repo_root() / "workspace" / "calibration"


class CalibrationController:
    def __init__(self, state, run_controller, release_hook=None, restore_hook=None, busy_hook=None, lighting_hook=None):
        self.state, self.run = state, run_controller
        self.release_hook, self.restore_hook = release_hook, restore_hook
        self.busy_hook = busy_hook                          # True while the Studio returns to the garage after a run
        self.lighting_hook = lighting_hook                  # () -> core/display_lighting.DisplayLighting (or None)
        self.light_hold = None                              # the display-lighting hold of the room run
        self.proc = None
        self.run_dir = None
        self.monitor = None
        self.release = None
        self._logged = 0
        self.values = K.load_limit_values(repo_root() / K.LIMITS_REL)
        if state.cal_run is None:                           # Q18: how the newest run ended, also after a restart
            try:
                end = K.last_run_end(calibration_runs(), self.values, LOG_NAME, AR.fresh_snapshot)
            except Exception as e:                          # noqa: BLE001  (a damaged run folder never stops the app)
                import carb
                carb.log_warn(f"[mybots.studio] the newest calibration run could not be read: {type(e).__name__}: {e}")
                end = None
            if end is not None:
                state.set_cal_run(end)

    # ------------------------------------------------------------------ start checks (shown on the setup screen)
    def plan(self, fresh: bool = False) -> dict:
        """fresh: read the process list now (the Start click), else at most once a second (the setup screen)."""
        st = self.state
        infos = K.sensor_infos(st.rig, st.profiles)
        exp = K.expected_run(infos, st.calibration["ultrasonic"])
        busy = RM.busy_run(st.run, st.cal_run, bool(self.busy_hook and self.busy_hook()))   # one run at a time
        # a run outside this Studio (an earlier Studio's runner, a drive, a judged run) or a failed check (2026-12-22)
        outside = None if busy else AR.start_check(str(repo_root()), fresh=fresh)
        refusals = K.start_refusals(runner_present=(repo_root() / K.RUNNER_REL).is_file(),
                                    rig_errors=[str(i) for i in st.errors], blockers=list(st.simulation_blockers),
                                    sensor_types=[s["type"] for s in infos],
                                    free_bytes=shutil.disk_usage(str(repo_root())).free,
                                    expected_gb=exp["total_gb"], busy=busy, rehearsal=st.calibration["rehearsal"],
                                    outside=outside)
        return dict(expected=exp, refusals=refusals, sensors=infos, lidars=K.rig_lidars(st.rig), outside=outside)

    def recheck(self):
        """The "Check again" button: read the process list now (it refreshes the 1 s cache) and rebuild the setup
        screen. A refusal left from an earlier Start click is cleared, so it does not contradict the new check."""
        AR.start_check(str(repo_root()), fresh=True)
        if (self.state.cal_run or {}).get("state") == "refused":
            self.state.set_cal_run(None)
        else:
            self.state.recheck_runs()

    # ------------------------------------------------------------------ start / stop
    def start(self):
        omni.kit.async_engine.run_coroutine(self._start())

    async def _start(self):
        """Never fails silently: any error becomes a visible failed start, and the Studio is restored."""
        self.release = None
        try:
            await self._start_run()
        except Exception as e:                              # noqa: BLE001
            import traceback
            import carb
            carb.log_error(f"[mybots.studio] calibration start failed: {type(e).__name__}: {e}\n{traceback.format_exc()}")
            self.run._throttle(False)
            if self.restore_hook is not None and self.release is not None:
                await self.restore_hook(None, self.release)
            self._release_light()
            self.state.set_cal_run(dict(state="exited", status_line=f"the runner could not start: {type(e).__name__}: {e}",
                                        notes=[], table=None))

    async def _start_run(self):
        st = self.state
        p = self.plan(fresh=True)
        if p["refusals"]:
            st.set_cal_run(dict(state="refused", status_line="refused", notes=p["refusals"], table=None))
            return
        if st.dirty:
            st.save()                                       # as Drive: the saved rig file is what runs
        variant, force = RM.variant_of(os.environ), RM.forced(os.environ)
        st.set_cal_run(dict(state="releasing", status_line="preparing the run", notes=[], table=None))
        # Display lighting OFF for the whole room run, before anything is started (docs/ui/THEME_GUIDE.md section 7;
        # core/display_lighting.py). The release hook below holds it too ("run start"); this hold names the reason.
        # If the lights cannot be switched off, the guard has logged it and KEEPS its hold (the error carries it), so
        # the hold is still released when the run ends or cannot start; the failure is a recorded fallback and the
        # room run goes on, exactly as Drive treats it (extension.release_for_run, "display_lighting_off"). The lights
        # are display only, in this process's session layer: the runner is another process and cannot see them.
        fallbacks = []
        dl = self.lighting_hook() if self.lighting_hook is not None else None
        if dl is not None:
            try:
                self.light_hold = dl.guard_off("calibration")
            except Exception as e:                          # noqa: BLE001  (logged by the guard; recorded, never silent)
                self.light_hold = getattr(e, "display_lighting_hold", None)
                fallbacks.append(RM.fallback("display_lighting_off", e, "display lighting state unknown"))
        self.release = dict(stage="kept", viewport="on")
        if self.release_hook is not None:
            try:
                self.release = await self.release_hook(variant, force)
            except Exception as e:                          # noqa: BLE001
                self.release = dict(stage="kept", viewport="on")
                fallbacks.append(RM.fallback("release", e, "garage kept loaded, viewport on"))
        else:
            fallbacks.append(RM.fallback("release", "no release hook", "garage kept loaded, viewport on"))
        fallbacks += self.release.get("fallbacks", [])
        loop_hz = self.run._throttle(True, fail="loop_rate" in force, hz=RM.VARIANTS[variant]["loop_hz"])
        if loop_hz != RM.VARIANTS[variant]["loop_hz"]:
            fallbacks.append(RM.fallback("loop_rate", f"rate limit read back as {loop_hz}", "Studio loop unthrottled"))   # saved in the run context (manifest): unchanged
        ctx = RM.context(variant, os.getpid(), self.release.get("stage", "kept"), self.release.get("viewport", "on"),
                         loop_hz, fallbacks)
        stamp = time.strftime("%Y%m%dT%H%M%S", time.gmtime())
        self.run_dir = calibration_runs() / f"{stamp}_{st.rig.name}"
        self.run_dir.mkdir(parents=True, exist_ok=True)
        opts = st.calibration
        cmd = K.build_command(repo=repo_root(), rig_path=st.rig_path, run_dir=self.run_dir,
                              campus_tag=st.pins_info["campus_tag"], rehearsal=opts["rehearsal"],
                              ultrasonic=opts["ultrasonic"], expected_gb=p["expected"]["total_gb"],
                              isaac_python=os.environ.get("ISAAC_PYTHON", K.ISAAC_PYTHON_DEFAULT))
        env = K.launch_env(os.environ, repo_root(), RM.to_env(ctx))
        self.monitor = K.CalibrationMonitor(time.time(), str(self.run_dir))
        self._logged = 0
        with open(self.run_dir / "runner.log", "w") as log:   # the child keeps its own copy; ours is closed (no fd leak)
            self.proc = subprocess.Popen(cmd, cwd=str(repo_root()), env=env, stdout=log, stderr=subprocess.STDOUT,
                                         start_new_session=True)
        self.monitor.events[0].update(pid=self.proc.pid, cmd=cmd, studio_context=ctx)
        self._write_log()
        st.set_cal_run(dict(self.monitor.snapshot(time.time()), run_dir=str(self.run_dir), cmd=" ".join(cmd),
                            expected=p["expected"], options=dict(opts), table=None))
        omni.kit.async_engine.run_coroutine(self._monitor())

    def stop(self):
        if self.monitor is None or self.proc is None or self.proc.poll() is not None:
            return
        text = self.monitor.request_stop(time.time())
        if text:
            (self.run_dir / "stop").write_text(text)
            self._write_log()
            self.state.set_cal_run(dict(self.state.cal_run or {}, **self.monitor.snapshot(time.time())))

    # ------------------------------------------------------------------ monitor (every 15 frames, as Drive)
    async def _monitor(self):
        app = omni.kit.app.get_app()
        st, m = self.state, self.monitor
        while True:
            for _ in range(15):
                await app.next_update_async()
            code = self.proc.poll()
            now = time.time()
            snap = m.tick(now, code is None, code, K.read_json(self.run_dir / "progress.json"),
                          K.read_json(self.run_dir / "result.json") if code is not None else None)
            if snap.get("action") == "terminate":
                self._terminate()
            self._write_log()
            if code is None:
                st.set_cal_run(dict(st.cal_run or {}, **snap), tick=True)
                continue
            table = K.result_table(m.result, self.values, m.progress)
            self.run._throttle(False)
            st.set_cal_run(dict(st.cal_run or {}, **snap, table=table))
            if self.restore_hook is not None:
                restored = await self.restore_hook(None, self.release)   # back to the garage; stays on this screen
                st.set_cal_run(dict(st.cal_run, restored=restored))
            self._release_light()
            return

    def _release_light(self):
        """The room run has ended (or did not start): the user's display-lighting choice again."""
        if self.light_hold is not None:
            self.light_hold.release()
            self.light_hold = None

    def _terminate(self):
        """P3: end the runner's whole process group (SIGTERM, then SIGKILL after limit.py's 10 s)."""
        try:
            os.killpg(self.proc.pid, signal.SIGTERM)
        except OSError:
            return

        async def kill_later():
            t = time.time()
            while time.time() - t < K.KILL_AFTER_TERM_S:
                await omni.kit.app.get_app().next_update_async()
            if self.proc.poll() is None:
                try:
                    os.killpg(self.proc.pid, signal.SIGKILL)
                except OSError:
                    pass
        omni.kit.async_engine.run_coroutine(kill_later())

    def _write_log(self):
        new = self.monitor.events[self._logged:]
        if not new:
            return
        with open(self.run_dir / LOG_NAME, "a") as f:
            for line in K.log_lines(new):
                f.write(line + "\n")
        self._logged = len(self.monitor.events)


class CalibrationView:
    """Inspector side: setup (rig, room release, options, expected disk and minutes, Start), progress (state, phase,
    deck angle, speed, frames per sensor, Stop), result table."""

    def __init__(self, state, controller: CalibrationController):
        self.state, self.ctl = state, controller

    def build_panel(self):
        from .ui import calibration_screen
        return calibration_screen.panel(self, LOG_NAME)
