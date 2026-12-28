"""External watchdog supervisor (pure Python, system python; owner requirement 2026-11-24: any hang -> exit 75 with a
clear message, never a silent freeze).

The in-process Watchdog (mybots_runtime.watchdog) cannot act when a native call blocks the main thread while holding
the GIL (seen 2026-11-23 / 24: PhysX load on Play with a cold cooking cache, a Replicator timeline handler after ~140
captures). Its faulthandler backstop dumps the stacks but exits with code 1 and writes no watchdog.json. This supervisor
runs the Kit process as its child and reads the heartbeat file the in-process watchdog writes (at most once a second:
time, current budget, last progress). If the heartbeat is older than its budget + GRACE_S:
  1. SIGUSR1 to the child: faulthandler (registered by the watchdog) writes every thread's stack to watchdog_stacks.txt;
  2. watchdog.json with the message, budget, last progress, Kit-log errors; one "[watchdog] ABORT" line on stderr;
  3. SIGKILL to the child's process group; exit WATCHDOG_EXIT_CODE (75).
A child that exits through the native backstop (watchdog_native.txt "Timeout") is also reported as 75 with watchdog.json.
startup_limit_s (drives started by the app only: mybots-run --startup-limit): a start-up that has not reached the
simulation's first step by then is ended the same way (watchdog.json names the limit), and a SIGTERM that reaches this
process during the start-up ends the child's process group too (B-1, 2026-12-27; see supervise()). With it, no
start-up phase without inner beats is ended before that limit: neither this supervisor's no-heartbeat budget nor the
runtime's start-up phases, to which the limit is passed (MYBOTS_STARTUP_LIMIT_S; round 4, Q18).

    python3 -m mybots_runtime.supervise --dir WD_DIR --heartbeat HB.json [--kit-log LOG] [--startup-budget S] -- CMD ...
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path
from typing import List, Optional

WATCHDOG_EXIT_CODE = 75
GRACE_S = 15.0
ENV_HEARTBEAT = "MYBOTS_WATCHDOG_HEARTBEAT"
ENV_STARTUP_LIMIT = "MYBOTS_STARTUP_LIMIT_S"  # the start-up limit, for the runtime's start-up phases (app drives only)
RUNNING_BEATS = ("grid step ", "tick ")      # the heartbeat of the simulation's steps (sim/session.py step()): started


def _read(p: Path) -> Optional[dict]:
    try:
        return json.loads(p.read_text())
    except (OSError, ValueError):
        return None


def _log_errors(kit_log: Optional[str]) -> List[str]:
    if not kit_log or not Path(kit_log).is_file():
        return []
    tail = Path(kit_log).read_text(errors="replace")[-30000:]
    return [l[:300] for l in tail.splitlines() if "[Fatal]" in l or "[Error]" in l][-10:]


def _report(wd_dir: Path, info: dict, kit_log: Optional[str], what: Optional[str] = None):
    wd_dir.mkdir(parents=True, exist_ok=True)
    info["log_errors"] = _log_errors(kit_log)
    if kit_log and Path(kit_log).is_file():
        dst = wd_dir / "kit.log"
        try:
            if Path(kit_log).resolve() != dst.resolve():
                shutil.copyfile(kit_log, dst)
            info["kit_log"] = str(dst)
        except OSError:
            pass
    (wd_dir / "watchdog.json").write_text(json.dumps(info, indent=1) + "\n")
    what = what or f"no progress for {info.get('stalled_s')} s (budget {info.get('budget_s')} s)"
    print(f"[watchdog] ABORT: {info['error']} - {what} "
          f"after '{info.get('last_progress')}'. Details: {wd_dir / 'watchdog.json'}", file=sys.stderr, flush=True)


def supervise(cmd: List[str], wd_dir, heartbeat, kit_log: Optional[str] = None, startup_budget_s: float = 900.0,
              timeout_s: Optional[float] = None, poll_s: float = 1.0, env=None, cwd=None, stdout=None,
              startup_limit_s: Optional[float] = None) -> int:
    """startup_limit_s (B-1, 2026-12-27; only drives started by the app pass it, through mybots-run --startup-limit;
    the gates, the command line and the Studio's own supervisor do not): the runtime's stage-load loop beats its
    watchdog after every update, also when loading does not move on, so with no wall-clock limit (--timeout 0, Q18) a
    start-up that never finishes was never ended. Owner's answer Q18: where a slow run cannot be told from a frozen one,
    3 x the app's own estimate, at least 30 minutes for a drive (the app has no estimate of a drive's start-up). Once
    the heartbeat shows the simulation's steps (RUNNING_BEATS) the limit is gone for good: a drive making progress is
    never ended because it takes long. Round 4 (Q18, writer note 1): with the limit, the start-up parts in which slow
    and frozen cannot be told apart are not ended before it: the no-heartbeat budget (Python and SimulationApp start,
    until the runtime's Watchdog starts) is at least the limit, and the limit is passed to the Kit process
    (ENV_STARTUP_LIMIT) for the runtime's start-up phases (sim/session.py); without it the variable is removed and
    every budget is as before."""
    wd_dir, heartbeat = Path(wd_dir), Path(heartbeat)
    try:
        heartbeat.unlink()
    except OSError:
        pass
    env = dict(os.environ if env is None else env)
    env[ENV_HEARTBEAT] = str(heartbeat)
    if startup_limit_s is not None:
        startup_budget_s = max(startup_budget_s, float(startup_limit_s))
        env[ENV_STARTUP_LIMIT] = str(float(startup_limit_s))
    else:
        env.pop(ENV_STARTUP_LIMIT, None)
    t0 = time.time()
    p = subprocess.Popen(cmd, env=env, cwd=cwd, stdout=stdout, stderr=subprocess.STDOUT if stdout else None,
                         start_new_session=True)
    started = False                                         # the heartbeat has shown the simulation's steps
    prev_term = _end_child_on_term(p, lambda: started) if startup_limit_s is not None else None
    try:
        while True:
            try:
                rc = p.wait(timeout=poll_s)
                break
            except subprocess.TimeoutExpired:
                pass
            now = time.time()
            hb = _read(heartbeat)
            last, budget, where = (hb["t"], float(hb["budget_s"]), hb.get("where")) if hb else (t0, startup_budget_s, "startup (no heartbeat yet)")
            started = started or (hb is not None and str(where or "").startswith(RUNNING_BEATS))
            if now - last > budget + GRACE_S:
                stacks = _collect_stacks(p, wd_dir)
                _report(wd_dir, dict(error="the application stopped making progress (main thread blocked)",
                                     detected_by="external supervisor (mybots_runtime.supervise)",
                                     stalled_s=round(now - last, 1), budget_s=budget, last_progress=where,
                                     stacks=stacks or "not available (no stack dump within 25 s)",
                                     utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())), kit_log)
                _kill(p)
                return WATCHDOG_EXIT_CODE
            if startup_limit_s is not None and not started and where != "shutdown" and now - t0 > startup_limit_s:
                stacks = _collect_stacks(p, wd_dir)
                _report(wd_dir, dict(error=f"the start-up did not finish within {startup_limit_s / 60:g} minutes",
                                     detected_by="external supervisor (mybots_runtime.supervise), start-up limit",
                                     startup_limit_s=startup_limit_s, elapsed_s=round(now - t0, 1),
                                     last_progress=where, stacks=stacks or "not available (no stack dump within 25 s)",
                                     utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())), kit_log,
                        what=f"still starting after {now - t0:.0f} s (start-up limit {startup_limit_s:.0f} s)")
                _kill(p)
                return WATCHDOG_EXIT_CODE
            if timeout_s is not None and now - t0 > timeout_s:
                _kill(p)
                return 124
    except KeyboardInterrupt:
        _kill(p)
        raise
    finally:
        if prev_term is not None:
            signal.signal(signal.SIGTERM, prev_term)
    if (wd_dir / "watchdog.json").is_file() and (wd_dir / "watchdog.json").stat().st_mtime >= t0:
        return WATCHDOG_EXIT_CODE                           # the in-process watchdog fired
    nat = wd_dir / "watchdog_native.txt"
    if rc != 0 and nat.is_file() and nat.stat().st_mtime >= t0 and nat.read_text(errors="replace").startswith("Timeout"):
        hb = _read(heartbeat) or {}
        _report(wd_dir, dict(error="the application stopped making progress (main thread blocked)",
                             detected_by="native backstop (faulthandler), reported by the supervisor",
                             stalled_s=None, budget_s=hb.get("budget_s"), last_progress=hb.get("where"),
                             stacks=str(nat), exit_code_of_child=rc,
                             utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())), kit_log)
        return WATCHDOG_EXIT_CODE
    return rc


def _collect_stacks(p, wd_dir: Path, wait_s: float = 25.0) -> Optional[str]:
    """SIGUSR1 (faulthandler, registered by the in-process watchdog); if that writes nothing (seen once in a PhysX hang),
    wait for the native backstop (faulthandler timer at budget + 30 s, watchdog_native.txt). Returns the stacks file."""
    try:
        os.kill(p.pid, signal.SIGUSR1)
    except OSError:
        pass
    t = time.time()
    while time.time() - t < wait_s:
        for f in ("watchdog_stacks.txt", "watchdog_native.txt"):
            q = wd_dir / f
            if q.is_file() and q.stat().st_size > 0:
                time.sleep(1.0)                              # let the dump finish
                return str(q)
        if p.poll() is not None:
            break
        time.sleep(0.5)
    return None


def _end_child_on_term(p, started):
    """B-1: the app's Stop ends a drive that has not ended 60 s after Stop was clicked with SIGTERM to mybots-run (this
    process; drive_view.RunController._monitor), which never reached the Kit process (its own session, start_new_session
    above). During
    the start-up (`started()` False: nothing is recorded yet) that signal now ends the Kit process's group first; then,
    and after the start-up, the signal does what it did before (by default this process ends; a drive that has started
    goes on and ends by itself, writing its result). Returns the handler it replaced; None if none was installed (not
    the main thread)."""
    def on_term(signum, frame):
        if not started():
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except OSError:
                pass
        signal.signal(signum, prev if prev is not None else signal.SIG_DFL)
        os.kill(os.getpid(), signum)
    try:
        prev = signal.signal(signal.SIGTERM, on_term)
    except ValueError:
        return None
    return prev if prev is not None else signal.SIG_DFL


def _kill(p):
    try:
        os.killpg(p.pid, signal.SIGKILL)
    except OSError:
        pass
    try:
        p.wait(timeout=30)
    except subprocess.TimeoutExpired:
        pass


def main(argv=None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if "--" not in argv:
        print("usage: python3 -m mybots_runtime.supervise --dir D --heartbeat F [--kit-log L] -- CMD ...", file=sys.stderr)
        return 2
    i = argv.index("--")
    ap = argparse.ArgumentParser()
    ap.add_argument("--dir", required=True); ap.add_argument("--heartbeat", required=True)
    ap.add_argument("--kit-log"); ap.add_argument("--startup-budget", type=float, default=900.0)
    a = ap.parse_args(argv[:i])
    return supervise(argv[i + 1:], a.dir, a.heartbeat, a.kit_log, a.startup_budget)


if __name__ == "__main__":
    sys.exit(main())
