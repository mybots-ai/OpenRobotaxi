"""Watchdog for the Isaac process (pure Python threading; no Kit imports).

If the simulation loop stops making progress (e.g. RTX "Out of resource descriptors" hangs the renderer), the watchdog
aborts the process within `timeout_s` with a clear error instead of letting it hang until an outer test timeout:
it writes `<run_dir>/watchdog.json` (what stalled, where, how long), copies the Kit log to `<run_dir>/kit.log`, prints
one `[watchdog]` line and hard-exits with WATCHDOG_EXIT_CODE.

    wd = Watchdog(timeout_s=60, run_dir=..., kit_log=lambda: carb_log_path)
    wd.start()
    with wd.phase("startup", timeout_s=300): ...          # longer budget for a phase
    wd.beat("step 1234")                                  # every loop iteration
    wd.stop()
"""
from __future__ import annotations

import contextlib
import json
import os
import shutil
import threading
import time
import traceback
import sys
from pathlib import Path
from typing import Callable, Optional

WATCHDOG_EXIT_CODE = 75


class Watchdog:
    NATIVE_GRACE_S = 30.0

    def __init__(self, timeout_s: float, run_dir, kit_log: Optional[Callable[[], Optional[str]]] = None,
                 exit_fn: Callable[[int], None] = os._exit, poll_s: float = 0.5, native: Optional[bool] = None):
        self.timeout_s = float(timeout_s)
        self.run_dir = Path(run_dir)
        self.kit_log = kit_log
        self.exit_fn = exit_fn
        self.poll_s = poll_s
        self._last = time.monotonic()
        self._where = "start"
        self._budget = self.timeout_s
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, name="mybots-watchdog", daemon=True)
        self._main_ident = threading.main_thread().ident
        self.fired: Optional[dict] = None
        # Native backstop (2026-11-23: an in-Studio RTX render-view hang held the GIL, so this Python thread never ran):
        # faulthandler's C watchdog thread needs no GIL; it dumps every Python stack to watchdog_native.txt and exits.
        self.native = (exit_fn is os._exit) if native is None else bool(native)     # only when it really exits
        self._native_armed, self._native_file = 0.0, None
        # External supervisor (mybots_runtime.supervise, 2026-11-24): a heartbeat file it reads, and a SIGUSR1 stack dump
        self._hb_path = os.environ.get("MYBOTS_WATCHDOG_HEARTBEAT")
        self._hb_last = 0.0
        self._stacks_file = None

    def start(self):
        self._last = time.monotonic()
        self._thread.start()
        self._arm_native(force=True)
        if self._hb_path:
            import faulthandler
            import signal
            try:
                self.run_dir.mkdir(parents=True, exist_ok=True)
                self._stacks_file = open(self.run_dir / "watchdog_stacks.txt", "w")
                faulthandler.register(signal.SIGUSR1, file=self._stacks_file, all_threads=True)
            except (OSError, ValueError, RuntimeError, AttributeError):
                pass
        self._heartbeat(force=True)
        return self

    def _heartbeat(self, force: bool = False):
        """{'t': wall time of the last progress, 'budget_s', 'where'} for the external supervisor; at most once a second."""
        if not self._hb_path:
            return
        now = time.monotonic()
        if not force and now - self._hb_last < 1.0:
            return
        self._hb_last = now
        try:
            tmp = self._hb_path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(dict(t=time.time() - (now - self._last), budget_s=self._budget, where=self._where, pid=os.getpid()), f)
            os.replace(tmp, self._hb_path)
        except OSError:
            pass

    def beat(self, where: str = ""):
        self._last = time.monotonic()
        if where:
            self._where = where
        self._arm_native()
        self._heartbeat()

    def _arm_native(self, force: bool = False):
        """(Re-)arm faulthandler's GIL-independent timer at budget + grace; at most once a second."""
        if not self.native or self._stop.is_set():
            return
        now = time.monotonic()
        if not force and now - self._native_armed < 1.0:
            return
        import faulthandler
        try:
            if self._native_file is None:
                self.run_dir.mkdir(parents=True, exist_ok=True)
                self._native_file = open(self.run_dir / "watchdog_native.txt", "w")
            faulthandler.dump_traceback_later(self._budget + self.NATIVE_GRACE_S, repeat=False, file=self._native_file, exit=True)
            self._native_armed = now
        except (OSError, ValueError, RuntimeError):
            self.native = False

    @contextlib.contextmanager
    def phase(self, name: str, timeout_s: Optional[float] = None):
        prev = self._budget
        self._budget = float(timeout_s or self.timeout_s)
        self._native_armed = 0.0                        # the budget changed: re-arm now
        self.beat(name)
        self._heartbeat(force=True)
        try:
            yield
        finally:
            self._budget = prev
            self._native_armed = 0.0
            self.beat(f"after {name}")
            self._heartbeat(force=True)

    SHUTDOWN_BUDGET_S = 600.0

    def stop(self):
        self._stop.set()
        self._budget, self._where, self._last = self.SHUTDOWN_BUDGET_S, "shutdown", time.monotonic()
        self._heartbeat(force=True)                     # the supervisor allows the Kit shutdown this long
        if self.native:
            import faulthandler
            faulthandler.cancel_dump_traceback_later()

    def _run(self):
        while not self._stop.wait(self.poll_s):
            stalled = time.monotonic() - self._last
            if stalled > self._budget:
                self._fire(stalled)
                return

    def _fire(self, stalled: float):
        frames = sys._current_frames().get(self._main_ident)
        stack = "".join(traceback.format_stack(frames)) if frames else ""
        info = dict(error="simulation stalled: no progress", stalled_s=round(stalled, 1), budget_s=self._budget,
                    last_progress=self._where, main_thread_stack=stack[-4000:], kit_log=None,
                    utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()))
        try:
            self.run_dir.mkdir(parents=True, exist_ok=True)
            src = self.kit_log() if self.kit_log else None
            if src and Path(src).is_file():
                dst = self.run_dir / "kit.log"
                if Path(src).resolve() != dst.resolve():
                    shutil.copyfile(src, dst)
                info["kit_log"] = str(dst)
                tail = Path(src).read_text(errors="replace")[-20000:]
                hints = [l for l in tail.splitlines() if "[Fatal]" in l or "Out of resource" in l or "[Error]" in l][-10:]
                info["log_errors"] = hints
            (self.run_dir / "watchdog.json").write_text(json.dumps(info, indent=1) + "\n")
        finally:
            self.fired = info
            print(f"[watchdog] ABORT: no progress for {stalled:.1f} s (budget {self._budget:.0f} s) after "
                  f"'{self._where}'; details {self.run_dir / 'watchdog.json'}", flush=True)
            self.exit_fn(WATCHDOG_EXIT_CODE)
