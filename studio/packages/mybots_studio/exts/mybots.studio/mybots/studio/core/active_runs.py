"""Runs that are alive on this computer right now, from the process list (pure, no Kit; user-approved guards
2026-12-22).

Two guards use it:
  (1) Start (Calibration and Drive) is refused while a real run is alive, also one that an earlier, closed Studio
      started (start_refusal).
  (2) Recordings refuses to move to the trash or delete a recording that is still being written (delete_refusal).
No lock file: a crashed run leaves nothing behind that could block the user. A dead process is simply not in the list.

What counts as a run, by command line only (never "any Kit process"):
  calibration   an argument .../calibration/runner.py with --run-dir (Agent C's runner, started by python.sh, kit
                python, or a wrapper such as limit.py that names it)
  drive         -m mybots_runtime.cli_run (the Drive wrapper) or -m mybots_runtime.sim.run_route (its Isaac session),
                with --run-dir
  judged queue  an argument named c4a_job.sh (the C4a queue job); a calibration process whose environment has
                MYBOTS_C4A_QUEUE is shown as a judged run
The Studio itself, a second idle Studio (run_studio.sh, the mybots.studio Kit app) and any other Isaac or Kit app do not
match. The JUDGED_RUN_ACTIVE flag file is NOT read: it exists only while a judged runner is alive, and that runner is
found by its command line; a flag left behind after a crash must not block anything.

If the process list cannot be read, the result carries `error` and both guards refuse with the reason. It is never
read as "nothing is running".
"""
from __future__ import annotations

import os
import re
import shlex
import time
from pathlib import Path
from typing import Dict, List, Optional

# Time limits, for the way out of a run that never ends (cited where they are set):
RUNNER_MAX_WALL_DEFAULT_S = 1200.0   # tools/v020/calibration/runner.py:707 (--max-wall-s default); the Studio passes
#                                      core/calibration_core.MAX_WALL_S (Q18: 3 x its estimate, at least 40 min). A
#                                      threading.Timer (guards.py:45-70). With --limit-outside-recording (the Studio's
#                                      runs since review B-4) its clock stops during the recording, where the runtime's
#                                      watchdog ends a run that stops making progress (outside_recording)
DRIVE_TIMEOUT_DEFAULT_S = 1800.0     # mybots_runtime/cli_run.py (--timeout default), enforced by the supervisor process
#                                      (supervise.py:94-96), which also ends a drive that stops making progress (watchdog,
#                                      supervise.py:82-92). The Studio passes --timeout 0 since Q18 (drive_core
#                                      .DRIVE_TIMEOUT_ARGS): no wall-clock limit, the watchdog only (watchdog_only);
#                                      since B-1 (2026-12-27) with --startup-limit 1800: a start-up that has not
#                                      finished then is ended (startup_limit_s, supervise.py)
QUEUE_ENV = "MYBOTS_C4A_QUEUE"       # exported by the C4a job to every process of a launch (plan section 13d)
CACHE_S = 1.0                        # the screens rebuild often; one /proc scan per second at most
QUEUE_STOP = "tools/v020/calibration/c4a_queue_detached.sh"   # the queue's stop command, run in ITS run checkout: the
#                                      script finds its stop file from `git rev-parse --show-toplevel` of the folder it
#                                      is run in (branch feature/v020-c4a-p2-exclusion), so another checkout misses it
QUEUE_CTL_SUFFIX = "/workspace/v020/judged/c4a_queue/c4a_job.sh"   # <run checkout> + this = the queue's job text
QUEUE_UNIT = "c4a-queue"             # the queue's user service (systemd-run --user --unit=c4a-queue)
# Next to a Start refused for a run outside this Studio, the setup screens show a "Check again" button (never a check
# every frame: the screens read the process list at most once a second, the button reads it now). Shown with it:
RECHECK_BUTTON = "Check again"
RECHECK_HINT = ("Start stays off while this is shown. When that run has ended, press Check again. Check again also "
                "repeats a check that failed.")

KINDS = ("calibration", "drive", "queue")


class CheckFailed(Exception):
    pass


class _Ended(Exception):
    """The process ended while it was read (message 3 D4): it is not a run any more."""


# ---------------------------------------------------------------------------------------------- reading /proc
def _read_bytes(p: Path) -> bytes:
    with open(p, "rb") as f:
        return f.read()


def _ended(proc_root: Path, pid: int) -> bool:
    """Whether a process whose /proc entry could not be read ended meanwhile (message 3 D4, a job that ends exactly
    while the Studio reads it): its entry is gone, or it is a zombie now (an empty command line). False when it is
    still running and only that one entry was not readable or not there (another user's process; a test's /proc)."""
    try:
        return not _read_bytes(proc_root / str(pid) / "cmdline").strip(b"\0")
    except (FileNotFoundError, ProcessLookupError):
        return True
    except OSError:
        return not (proc_root / str(pid)).exists()


def _boot_time(proc_root: Path) -> Optional[float]:
    try:
        for line in _read_bytes(proc_root / "stat").decode(errors="replace").splitlines():
            if line.startswith("btime "):
                return float(line.split()[1])
    except (OSError, ValueError, IndexError):
        pass
    return None


def _start_wall(proc_root: Path, pid: int, btime: Optional[float]) -> Optional[float]:
    if btime is None:
        return None
    try:
        rest = _read_bytes(proc_root / str(pid) / "stat").decode(errors="replace").rsplit(")", 1)[1].split()
        return btime + int(rest[19]) / float(os.sysconf("SC_CLK_TCK"))      # field 22: starttime in clock ticks
    except (OSError, ValueError, IndexError):
        return None


def _in_unit(proc_root: Path, pid: int, unit: str) -> bool:
    """The process runs in the systemd service `unit` (its /proc/<pid>/cgroup names <unit>.service). _Ended when the
    process ended while it was read."""
    try:
        return f"/{unit}.service" in _read_bytes(proc_root / str(pid) / "cgroup").decode(errors="replace")
    except OSError:
        if _ended(proc_root, pid):
            raise _Ended(pid) from None
        return False


def _queue_checkout(argv: List[str], cwd: Optional[str]) -> Optional[str]:
    """The run checkout the C4a queue runs from: the folder above workspace/v020/judged/c4a_queue/c4a_job.sh, else
    its working folder (the unit's WorkingDirectory is the checkout), else None (not known)."""
    for a in argv:
        if Path(a).name == "c4a_job.sh":
            full = _abs(a, cwd)
            if full and full.endswith(QUEUE_CTL_SUFFIX):
                return full[: -len(QUEUE_CTL_SUFFIX)] or "/"
    return cwd


def _env_has(proc_root: Path, pid: int, key: str) -> bool:
    """_Ended when the process ended while it was read."""
    try:
        return any(e.startswith(key.encode() + b"=") for e in _read_bytes(proc_root / str(pid) / "environ").split(b"\0"))
    except OSError:                                    # another user's process: its environment is not readable
        if _ended(proc_root, pid):
            raise _Ended(pid) from None
        return False


def snapshot(proc_root="/proc", own_pid: Optional[int] = None) -> dict:
    """Every process with a command line: {'procs': [{pid, argv, cwd, start}], 'error': None | reason}.
    A process that ends while it is read is skipped: before its command line is read, or after it, while its working
    folder or its start time is read (message 3 D4: it was listed as a run that had ended). Any other read failure
    is an error (never an empty list)."""
    root = Path(proc_root)
    own = os.getpid() if own_pid is None else int(own_pid)
    try:
        names = os.listdir(root)
    except OSError as e:
        return dict(procs=[], error=f"the process list {root} could not be read: {type(e).__name__}: {e}")
    pids = sorted(int(n) for n in names if n.isdigit())
    if own not in pids:
        return dict(procs=[], error=f"the process list {root} does not show OpenRobotaxi itself (process {own})")
    btime = _boot_time(root)
    procs, unreadable = [], []
    for pid in pids:
        try:
            raw = _read_bytes(root / str(pid) / "cmdline")
        except (FileNotFoundError, ProcessLookupError):
            continue                                   # ended while the list was read
        except OSError as e:
            if (root / str(pid)).exists():
                unreadable.append(f"{pid} ({type(e).__name__})")
            continue
        argv = [a.decode(errors="replace") for a in raw.split(b"\0") if a]
        if not argv:
            continue                                   # kernel thread or zombie: not a running program
        try:
            cwd = os.readlink(root / str(pid) / "cwd")
        except OSError:
            if _ended(root, pid):
                continue                               # ended after its command line was read
            cwd = None                                 # another user's process: its working folder is not readable
        start = _start_wall(root, pid, btime)
        if start is None and btime is not None and _ended(root, pid):
            continue                                   # ended while its start time was read
        procs.append(dict(pid=pid, argv=argv, cwd=cwd, start=start, judged=None, _root=str(root)))
    if unreadable:
        return dict(procs=procs, error=f"the command line of {len(unreadable)} process(es) could not be read: "
                                       f"{', '.join(unreadable[:5])}")
    return dict(procs=procs, error=None)


# ---------------------------------------------------------------------------------------------- what a process is
def _arg_value(argv: List[str], flag: str) -> Optional[str]:
    for i, a in enumerate(argv):
        if a == flag and i + 1 < len(argv):
            return argv[i + 1]
        if a.startswith(flag + "="):
            return a.split("=", 1)[1]
    return None


def _abs(path: Optional[str], cwd: Optional[str]) -> Optional[str]:
    if not path:
        return None
    if not os.path.isabs(path) and cwd:
        path = os.path.join(cwd, path)
    return os.path.normpath(path)


def kind_of(argv: List[str]) -> Optional[str]:
    """'calibration' | 'drive' | 'queue' | None, from the command line alone."""
    has_run_dir = _arg_value(argv, "--run-dir") is not None
    for i, a in enumerate(argv):
        p = Path(a)
        if p.name == "c4a_job.sh" and (i == 0 or Path(argv[0]).name in ("bash", "sh", "dash")):
            return "queue"
        if p.name == "runner.py" and p.parent.name == "calibration" and has_run_dir:
            return "calibration"
        mod = argv[i + 1] if a == "-m" and i + 1 < len(argv) else None
        if has_run_dir and (mod in ("mybots_runtime.cli_run", "mybots_runtime.sim.run_route") or
                            a.endswith(("mybots_runtime/cli_run.py", "mybots_runtime/sim/run_route.py"))):
            return "drive"
    return None


def _role(argv: List[str]) -> str:
    if any(Path(a).name == "limit.py" for a in argv):
        return "limit"
    if "mybots_runtime.cli_run" in argv or any(a.endswith("mybots_runtime/cli_run.py") for a in argv):
        return "wrapper"
    return "main"


def _num(v) -> Optional[float]:
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def active_runs(snap: dict, exclude: Optional[set] = None) -> List[dict]:
    """The runs alive in a snapshot, one per run folder (all its processes together), oldest first:
    {kind, judged, run_dir, pids, start, limit_s, outer_limit_s}. A process that has ended when its service or its
    environment is read is left out (message 3 D4)."""
    exclude = set(exclude or ())
    groups: Dict[tuple, dict] = {}
    for p in snap.get("procs", []):
        if p["pid"] in exclude:
            continue
        k = kind_of(p["argv"])
        if k is None:
            continue
        root = Path(p["_root"]) if p.get("_root") else None
        try:                                            # read first: a process that ended is not a run
            service = k == "queue" and root is not None and _in_unit(root, p["pid"], QUEUE_UNIT)
            queued = k == "calibration" and root is not None and _env_has(root, p["pid"], QUEUE_ENV)
        except _Ended:
            continue
        run_dir = _abs(_arg_value(p["argv"], "--run-dir"), p.get("cwd")) if k != "queue" else None
        key = (k, run_dir if k != "queue" else p.get("cwd") or str(p["pid"]))
        g = groups.setdefault(key, dict(kind=k, judged=k == "queue", run_dir=run_dir, pids=[], start=None,
                                        limit_s=None, outer_limit_s=None, has_wrapper=False))
        if k == "queue":
            g["checkout"] = _queue_checkout(p["argv"], p.get("cwd"))
            g["service"] = service
        g["pids"].append(p["pid"])
        if p.get("start") is not None:
            g["start"] = p["start"] if g["start"] is None else min(g["start"], p["start"])
        if k == "calibration":
            if queued:
                g["judged"] = True
            role = _role(p["argv"])
            if role == "limit":
                i = next(i for i, a in enumerate(p["argv"]) if Path(a).name == "limit.py")
                g["outer_limit_s"] = _num(p["argv"][i + 1]) if i + 1 < len(p["argv"]) else None
            mw = _num(_arg_value(p["argv"], "--max-wall-s"))
            g["limit_s"] = mw if mw is not None else (g["limit_s"] or RUNNER_MAX_WALL_DEFAULT_S)
            if "--limit-outside-recording" in p["argv"]:              # B-4: not while it records
                g["outside_recording"] = True
        elif k == "drive" and _role(p["argv"]) == "wrapper":
            g["has_wrapper"] = True
            t = _num(_arg_value(p["argv"], "--timeout"))
            g["watchdog_only"] = t is not None and t <= 0             # Q18: --timeout 0, no wall-clock limit
            g["limit_s"] = None if g["watchdog_only"] else t if t is not None else DRIVE_TIMEOUT_DEFAULT_S
            sl = _num(_arg_value(p["argv"], "--startup-limit"))      # B-1: the app's start-up limit
            g["startup_limit_s"] = sl if sl is not None and sl > 0 else None
    for g in groups.values():
        g["pids"].sort()
    return sorted(groups.values(), key=lambda g: (g["start"] is None, g["start"] or 0, g["pids"]))


# ---------------------------------------------------------------------------------------------- the words on screen
def _hhmm(t: Optional[float]) -> Optional[str]:
    return time.strftime("%H:%M", time.localtime(t)) if t is not None else None


def _folder(run_dir: Optional[str], repo: Optional[str]) -> str:
    if run_dir and repo and run_dir.startswith(os.path.normpath(repo) + "/"):
        return os.path.relpath(run_dir, repo)
    return run_dir or "unknown"


def _minutes(s: float) -> str:
    return f"{s / 60:.0f} min"


class Refusal(str):
    """A refusal: its text is the full detail (folder, process ids, stop file, kill commands: Developer mode), and
    ``plain`` is what the normal view shows (brand pass B2, D6-D8 / REC55-REC58, user 2026-12-24). Both are true;
    the refusal itself and its disabled button are unchanged."""
    def __new__(cls, details: str, plain: str):
        obj = str.__new__(cls, details)
        obj.plain = plain
        return obj


def _what_plain(r: dict) -> str:
    if r["kind"] == "queue":
        return "a series of calibration test runs"
    return {"calibration": "an official calibration test run" if r.get("judged") else "a calibration run",
            "drive": "a drive"}.get(r["kind"], "another program")


def _started_plain(r: dict) -> str:
    return f"started at {_hhmm(r['start'])}" if r.get("start") is not None else "started at an unknown time"


def _end_plain(r: dict) -> str:
    """When it should end (times local, whole minutes)."""
    if r["kind"] == "queue":
        return ""
    if r.get("watchdog_only") and r.get("startup_limit_s"):     # B-1: a drive this app started, its start-up limit
        return ("Once it has started, it has no time limit while it is making progress; it is ended automatically if "
                f"it stops making progress, or if it has not finished starting within {_minutes(r['startup_limit_s'])}.")
    if r.get("watchdog_only"):                          # Q18: a drive the app started
        return ("It has no time limit while it is making progress; it is ended automatically if it stops making "
                "progress.")
    lim, outer = r.get("limit_s"), r.get("outer_limit_s")
    if r.get("outside_recording") and lim is not None:  # B-4: a calibration run this app started
        return ("It has no time limit while it is recording and making progress; it is ended automatically if it "
                f"stops making progress, or if the steps before and after the recording take more than {_minutes(lim)} "
                "together.")
    if lim is None:
        return "OpenRobotaxi does not know when it will end."
    at = f"at about {_hhmm(r['start'] + lim)} " if r.get("start") is not None else ""
    return (f"It should stop by itself {at}(time limit {_minutes(lim)}"
            + (f"; at the latest after {_minutes(outer)}" if outer is not None else "") + ").")


def describe_plain(r: dict) -> str:
    """One run in plain words for the normal view (D6 / D7)."""
    return " ".join(x for x in (f"{_what_plain(r)} {_started_plain(r)} is still running on this computer (outside "
                                f"this window).", _end_plain(r)) if x)


def describe(r: dict, repo: Optional[str] = None) -> str:
    """One run in plain words, with the way out if it never ends."""
    started = f"started at {_hhmm(r['start'])}" if r.get("start") is not None else "started at an unknown time"
    pids = " ".join(str(p) for p in r["pids"])
    proc = f"process{'es' if len(r['pids']) > 1 else ''} {pids}"
    kill = (f"If it is still running after that, end it from a terminal with: kill {pids} "
            f"(if it is still there a minute later: kill -9 {pids}).")
    if r["kind"] == "queue":
        co = r.get("checkout")
        if co:
            where = f", run checkout {co}"
            end = f"To end the queue, run in a terminal: cd {shlex.quote(co)} && {QUEUE_STOP} stop. "
            kill_q = f"run in the same folder: {QUEUE_STOP} stop --kill (it stops the user service {QUEUE_UNIT}), or "
        else:
            where = ""
            end = (f"To end the queue, run {QUEUE_STOP} stop in a terminal in the queue's own run checkout (OpenRobotaxi "
                   f"could not read which folder that is). ")
            kill_q = f"run there: {QUEUE_STOP} stop --kill (it stops the user service {QUEUE_UNIT}), or "
        if not r.get("service"):
            kill_q = ""
        return (f"The judged C4a queue {started} is still running ({proc}{where}). {end}"
                f"The queue then makes no further launch, and a launch that is running stops by itself at its time "
                f"limit. If the queue itself hangs, {kill_q}end it from a terminal with: kill {pids} (if it is still "
                f"there a minute later: kill -9 {pids}).")
    what = {"calibration": "A judged calibration run" if r.get("judged") else "A calibration run",
            "drive": "A drive"}.get(r["kind"], "A program")
    head = f"{what} {started} is still running (folder {_folder(r.get('run_dir'), repo)}, {proc})."
    # the graceful stop (runner: checked every physics step; drive: the runtime ends with summary and manifest). Not
    # offered for a judged run: the queue decides about its own launches.
    early = "" if r.get("judged") else "To stop it early, create a file named stop in its folder. "
    lim, outer = r.get("limit_s"), r.get("outer_limit_s")
    if r.get("watchdog_only") and r.get("startup_limit_s"):     # B-1: and its start-up limit (--startup-limit)
        way = ("Once started, it has no time limit while it makes progress; a drive that stops making progress, or "
               f"has not finished starting within {_minutes(r['startup_limit_s'])}, is ended by its watchdog. If it "
               f"never ends, end it from a terminal with: kill {pids} (if it is still there a minute later: kill -9 "
               f"{pids}).")
    elif r.get("outside_recording") and lim is not None:     # B-4: a calibration run the app started
        way = ("While it records, it has no time limit as long as it makes progress; a calibration run that stops "
               "making progress is ended by its watchdog, and the steps before and after the recording are ended "
               f"after {_minutes(lim)} together (its time limit). If it never ends, end it from a terminal with: kill "
               f"{pids} (if it is still there a minute later: kill -9 {pids}).")
    elif r.get("watchdog_only"):                        # Q18: a drive the app started (--timeout 0)
        way = ("It has no time limit while it makes progress; a drive that stops making progress is ended by its "
               f"watchdog. If it never ends, end it from a terminal with: kill {pids} (if it is still there a minute "
               f"later: kill -9 {pids}).")
    elif lim is None:
        way = (f"OpenRobotaxi does not know a time limit for it{' (its Drive wrapper is not running)' if r['kind'] == 'drive' else ''}. "
               f"If it never ends, end it from a terminal with: kill {pids} (if it is still there a minute later: "
               f"kill -9 {pids}).")
    else:
        at = f"at about {_hhmm(r['start'] + lim)} " if r.get("start") is not None else ""
        way = f"If it never ends: it stops by itself {at}(its time limit of {_minutes(lim)}"
        if outer is not None:
            way += f"; its outer limit of {_minutes(outer)} ends it at the latest"
        elif r["kind"] == "drive":
            way += "; a drive that stops making progress is ended sooner by its watchdog"
        way += "). " + kill
    return f"{head} {early}{way}"


def check_failed_text(reason: str, what: str = "Start") -> str:
    return Refusal(f"OpenRobotaxi could not check for a running calibration or drive ({reason}). {what} is blocked until "
                   f"the check works.",
                   f"OpenRobotaxi could not check whether another run is active on this computer. {what} stays off until "
                   f"the check works; press Check again.")


def start_refusal(snap: dict, exclude: Optional[set] = None, repo: Optional[str] = None) -> Optional[str]:
    """The Start refusal text, or None when no run is alive. A failed check is a refusal, never 'nothing runs'."""
    if snap.get("error"):
        return check_failed_text(snap["error"])
    runs = active_runs(snap, exclude)
    if not runs:
        return None
    tail = ("OpenRobotaxi will not start a second run until it ends." if len(runs) == 1 else
            "OpenRobotaxi will not start a second run until they end.")
    plain = " ".join(describe_plain(r) for r in runs) + " " + tail
    if any(r["kind"] != "queue" and not r.get("judged") for r in runs):
        plain += " To stop it early, see Developer mode."
    return Refusal(" ".join(describe(r, repo) for r in runs) + " " + tail, plain)


# ---------------------------------------------------------------------------------------------- the delete guard
def _pids_in_files(folder: Path) -> List[int]:
    import json
    out = []
    for name in ("heartbeat.json", "progress.json", "manifest.json"):
        try:
            v = json.loads((folder / name).read_text()).get("pid")
        except (OSError, ValueError, AttributeError):
            continue
        if isinstance(v, int) and v > 0:
            out.append(v)
    return out


def writers_of(folder, snap: dict) -> List[dict]:
    """The runs alive in the snapshot that write this folder: a run whose --run-dir is the folder (or, for a folder in
    the trash, the place it was moved from: .trashed_from), or a process named in its heartbeat.json / progress.json /
    manifest.json that is alive AND whose command line names the folder or its run id (a reused process number does
    not count)."""
    folder = Path(folder)
    # real paths on both sides: the Studio may pass --run-dir through a symlinked checkout (run_studio.sh takes
    # MYBOTS_STUDIO_REPO from `pwd`), while the folder here may be resolved, or the other way round
    names = {os.path.realpath(str(folder))}
    moved = folder / ".trashed_from"
    if moved.is_file():
        try:
            names.add(os.path.realpath(moved.read_text().strip()))
        except OSError:
            pass
    run_ids = {Path(n).name for n in names}
    out = [r for r in active_runs(snap) if r.get("run_dir") and os.path.realpath(r["run_dir"]) in names]
    seen = {p for r in out for p in r["pids"]}
    by_pid = {p["pid"]: p for p in snap.get("procs", [])}
    for pid in _pids_in_files(folder):
        p = by_pid.get(pid)
        if p is None or pid in seen:
            continue
        args = [os.path.realpath(_abs(a, p.get("cwd"))) if "/" in a else a for a in p["argv"]]
        if any(a in names or any(a.startswith(n + "/") for n in names) or
               any(part in run_ids for part in Path(a).parts) for a in args):
            out.append(dict(kind=kind_of(p["argv"]) or "process", judged=False, run_dir=sorted(names)[0],
                            pids=[pid], start=p.get("start"), limit_s=None, outer_limit_s=None))
            seen.add(pid)
    return out


# action -> (what Studio will not do, what is blocked)
ACTIONS = dict(trash=("move it to the Trash", "Moving it to the Trash"), delete=("delete it", "Deleting it"),
               rerun=("re-run it", "Re-running it"))


def delete_refusal(folder, snap: dict, repo: Optional[str] = None, action: str = "delete") -> Optional[str]:
    """Why Recordings must not move this recording to the trash, delete it or re-run it now (action: trash | delete |
    rerun), else None. A recording whose writer is gone (crash: no summary.json, no live process) may be deleted as
    before. A summary.json does not end the check: a live writer still refuses (the runtime writes it last,
    run_route.py:214, but its wrapper may still be writing)."""
    will_not, blocked = ACTIONS[action]
    if snap.get("error"):
        return Refusal(f"OpenRobotaxi could not check whether this recording is still being written ({snap['error']}). "
                       f"{blocked} is blocked until the check works.",
                       f"OpenRobotaxi could not check whether this recording is still being written, so "
                       f"{blocked[0].lower() + blocked[1:]} is blocked for now. Press Check again.")
    ws = writers_of(folder, snap)
    if not ws:
        return None
    tail = f"OpenRobotaxi will not {will_not} until the run ends."
    plain = (f"This recording is still being written by " + "; ".join(f"{_what_plain(w)} that {_started_plain(w)}" for w in ws)
             + f". OpenRobotaxi will not {will_not} until that run ends. "
             + " ".join(x for x in (_end_plain(w) for w in ws) if x) + " If it never ends, see Developer mode.")
    return Refusal("This recording is still being written. " + " ".join(describe(w, repo) for w in ws) + " " + tail,
                   re.sub(r"\s+", " ", plain).strip())


# ---------------------------------------------------------------------------------------------- cached for the screens
_cache: Dict[str, tuple] = {}


def cached_snapshot(proc_root="/proc", max_age_s: float = CACHE_S, now: Optional[float] = None) -> dict:
    """snapshot() at most once per max_age_s (the screens call this on every rebuild). Never raises."""
    now = time.monotonic() if now is None else now
    key = str(proc_root)
    hit = _cache.get(key)
    if hit and now - hit[0] < max_age_s:
        return hit[1]
    try:
        snap = snapshot(proc_root)
    except Exception as e:                             # noqa: BLE001 - a failed check is shown, never "nothing runs"
        snap = dict(procs=[], error=f"{type(e).__name__}: {e}")
    _cache[key] = (now, snap)
    return snap


def fresh_snapshot(proc_root="/proc") -> dict:
    """snapshot() now, for a click that acts (Start, Move to trash, Delete permanently). Never raises."""
    try:
        snap = snapshot(proc_root)
    except Exception as e:                             # noqa: BLE001
        snap = dict(procs=[], error=f"{type(e).__name__}: {e}")
    _cache[str(proc_root)] = (time.monotonic(), snap)
    return snap


def start_check(repo: Optional[str] = None, fresh: bool = False, proc_root="/proc") -> Optional[str]:
    """The Start refusal for runs outside this Studio (an earlier Studio's run, a judged run, a CLI run), or None.
    fresh: read the process list now (the Start click); else at most once a second (the screens)."""
    snap = fresh_snapshot(proc_root) if fresh else cached_snapshot(proc_root)
    return start_refusal(snap, exclude={os.getpid()}, repo=repo)


def recording_check(folder, action: str, repo: Optional[str] = None, proc_root="/proc") -> Optional[str]:
    """delete_refusal on a fresh process list (the Delete / Move to trash / Re-run click)."""
    return delete_refusal(folder, fresh_snapshot(proc_root), repo=repo, action=action)
