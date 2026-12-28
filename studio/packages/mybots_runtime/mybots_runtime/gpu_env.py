"""GPU environment of a run (owner requirement 2026-11-23): RTX lidar anomaly rates depend on GPU load, so every run
records whether another Isaac/Kit or GPU-heavy process was running, and a GPU utilisation summary, in its manifest,
and warns at start if so. Pure parsing + a light sampler thread (nvidia-smi every 2 s); no Kit imports.

Thresholds: a process counts as GPU-heavy at >= 500 MiB of GPU memory (desktop compositor / remote-display agents
are listed but not warned about), or when it is an Isaac / Kit process (any memory).
"""
from __future__ import annotations

import os
import re
import subprocess
import threading
import time
from typing import Dict, List, Optional

HEAVY_MIB = 500
DESKTOP = ("xorg", "gnome-shell", "dcvagent", "nautilus", "xwayland", "kwin", "mutter")
_ROW = re.compile(r"^\|\s+(\d+)\s+\S+\s+\S+\s+(\d+)\s+(\S+)\s+(.+?)\s+(\d+)MiB\s*\|$")


def parse_nvidia_smi_processes(text: str) -> List[dict]:
    """Rows of the plain `nvidia-smi` process table: gpu, pid, type (G/C/C+G), name, mem_mib."""
    out = []
    for line in text.splitlines():
        m = _ROW.match(line.strip())
        if m:
            out.append(dict(gpu=int(m.group(1)), pid=int(m.group(2)), type=m.group(3), name=m.group(4).strip(),
                            mem_mib=int(m.group(5))))
    return out


def _cmdline(pid: int) -> str:
    try:
        return open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\0", b" ").decode(errors="replace").strip()
    except OSError:
        return ""


def isaac_kit_processes(exclude: Optional[set] = None) -> List[dict]:
    """Other Isaac Sim / Kit processes (by command line), from /proc."""
    exclude = exclude or set()
    out = []
    for d in os.listdir("/proc"):
        if not d.isdigit() or int(d) in exclude:
            continue
        cmd = _cmdline(int(d))
        if ("/kit/kit" in cmd or "/kit/python/bin/python3" in cmd or "isaac-sim" in cmd.lower()) and "nvidia-smi" not in cmd:
            out.append(dict(pid=int(d), cmd=cmd[:200]))
    return out


def own_pids() -> set:
    """This process and the ancestors that are part of the runtime's own launch chain (Isaac's kit python, python.sh,
    the `mybots_runtime.cli_run` wrapper). The climb stops at the first other ancestor: a Studio that launched the
    run is another Kit process and is reported."""
    pids, p = {os.getpid()}, os.getpid()
    for _ in range(10):
        try:
            p = int(open(f"/proc/{p}/stat").read().split(")")[1].split()[1])
        except (OSError, ValueError, IndexError):
            break
        if p <= 1:
            break
        cmd = _cmdline(p)
        if "mybots_runtime" in cmd or "python.sh" in cmd or cmd.endswith("/bin/bash"):
            pids.add(p)
        else:
            break
    return pids


# ---- the Studio that launched this run (owner decision 2026-11-23, item 5)
STUDIO_ENV = "MYBOTS_STUDIO_CONTEXT"
MONITOR_HZ = 10


def studio_context(env=None) -> Optional[dict]:
    """The launch context the Studio hands over (JSON in MYBOTS_STUDIO_CONTEXT): studio_pid, variant, stage, viewport,
    loop_hz, fallbacks. None for a plain CLI run. Metadata only: it changes nothing in the run itself."""
    import json
    raw = (os.environ if env is None else env).get(STUDIO_ENV)
    if not raw:
        return None
    try:
        ctx = json.loads(raw)
        return ctx if isinstance(ctx, dict) else dict(invalid=raw[:200])
    except ValueError:
        return dict(invalid=raw[:200])


def is_ancestor(pid: int, of: Optional[int] = None) -> bool:
    p = os.getpid() if of is None else of
    for _ in range(20):
        try:
            p = int(open(f"/proc/{p}/stat").read().split(")")[1].split()[1])
        except (OSError, ValueError, IndexError):
            return False
        if p == pid:
            return True
        if p <= 1:
            return False
    return False


SUPERVISOR_MODULE = "mybots_runtime.supervise"


def is_studio_supervisor(cmd: str) -> bool:
    """The Studio's own watchdog (run_studio.sh: `python3 -m mybots_runtime.supervise ... -- <the Studio's Kit
    command>`): a plain python process that holds the Studio's Kit command line in its arguments, so the Kit text
    match of isaac_kit_processes finds it (real Studio 2026-12-23, shot 23)."""
    parts = cmd.split()
    return len(parts) >= 3 and os.path.basename(parts[0]).startswith("python") and parts[1:3] == ["-m", SUPERVISOR_MODULE]


def parent_pid(pid: int) -> Optional[int]:
    try:
        return int(open(f"/proc/{pid}/stat").read().split(")")[1].split()[1])
    except (OSError, ValueError, IndexError):
        return None


def classify(gpu: List[dict], kit: List[dict], studio: Optional[dict] = None, studio_is_parent: bool = False,
             studio_supervisor_pid: Optional[int] = None) -> dict:
    """Verdict over the other processes. The parent Studio (PID from the handed-over context, verified to be an
    ancestor of this run) is recorded as `studio_monitor` and does not warn while it runs as the 10 Hz run monitor;
    if its loop is not at 10 Hz (a fallback) it is reported as heavy like any other Kit process.
    `studio_supervisor_pid`: the parent process of that Studio when its command is the Studio's watchdog
    (is_studio_supervisor). It is recorded as `studio_monitor.supervisor` and not warned about, only while it holds no
    GPU memory; any other process with the same command line is reported as before."""
    spid = (studio or {}).get("studio_pid") if studio_is_parent else None
    monitor = None
    if spid is not None:
        sc = studio or {}
        preview_display = sc.get("variant") == "preview_30hz" and (sc.get("loop_hz") or 0) in range(20, 31)
        light = sc.get("loop_hz") == MONITOR_HZ or preview_display
        g = next((p for p in gpu if p["pid"] == spid), None)
        monitor = dict(pid=spid, label=(f"Studio preview display, {sc.get('loop_hz')} Hz (no sensor data)" if preview_display else
                                        f"Studio monitor, {MONITOR_HZ} Hz") if light else
                       f"Studio (loop {studio.get('loop_hz') or 'unthrottled'} - fallback)", mem_mib=(g or {}).get("mem_mib"),
                       warns=not light)
        if light:
            gpu = [p for p in gpu if p["pid"] != spid]
            kit = [k for k in kit if k["pid"] != spid]
        sup = studio_supervisor_pid
        if sup is not None and not any(p["pid"] == sup for p in gpu):
            if any(k["pid"] == sup for k in kit):
                monitor["supervisor"] = dict(pid=sup, label="the Studio's watchdog (mybots_runtime.supervise, no GPU memory)")
            kit = [k for k in kit if k["pid"] != sup]
    kit_pids = {k["pid"] for k in kit}
    heavy = [p for p in gpu if (p["mem_mib"] >= HEAVY_MIB and not any(x in p["name"].lower() for x in DESKTOP)) or p["pid"] in kit_pids]
    return dict(other_gpu_processes=gpu, other_isaac_kit_processes=kit, heavy=heavy, studio_monitor=monitor,
                warning=bool(heavy or kit), utc=time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()))


def snapshot(studio: Optional[dict] = None) -> dict:
    """Other GPU processes (nvidia-smi) and other Isaac/Kit processes at this moment, with a verdict (see classify)."""
    mine = own_pids()
    try:
        txt = subprocess.run(["nvidia-smi"], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        txt = ""
    gpu = [p for p in parse_nvidia_smi_processes(txt) if p["pid"] not in mine]
    kit = isaac_kit_processes(exclude=mine)
    for p in gpu:
        p["cmd"] = _cmdline(p["pid"])[:160]
    spid = (studio or {}).get("studio_pid")
    parent = bool(spid) and is_ancestor(int(spid))
    sup = parent_pid(int(spid)) if parent else None
    if sup is not None and not is_studio_supervisor(_cmdline(sup)):
        sup = None
    return classify(gpu, kit, studio, studio_is_parent=parent, studio_supervisor_pid=sup)


def query_gpu() -> Optional[Dict[str, float]]:
    try:
        txt = subprocess.run(["nvidia-smi", "--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=10).stdout.strip().splitlines()[0]
        u, m = (float(x) for x in txt.split(","))
        return dict(util_pct=u, mem_used_mib=m)
    except (OSError, subprocess.SubprocessError, ValueError, IndexError):
        return None


class GpuSampler:
    """GPU utilisation / memory every `period_s` while a run is open (daemon thread)."""

    def __init__(self, period_s: float = 2.0):
        self.period_s, self.samples = period_s, []
        self._stop = threading.Event()
        self._t = threading.Thread(target=self._run, name="mybots-gpu-sampler", daemon=True)

    def start(self):
        self._t.start()
        return self

    def _run(self):
        while not self._stop.wait(self.period_s):
            q = query_gpu()
            if q:
                self.samples.append(q)

    def stop(self) -> dict:
        self._stop.set()
        u = [s["util_pct"] for s in self.samples]
        m = [s["mem_used_mib"] for s in self.samples]
        if not u:
            return dict(samples=0)
        return dict(samples=len(u), util_pct_mean=round(sum(u) / len(u), 1), util_pct_max=max(u),
                    mem_used_mib_max=max(m), period_s=self.period_s)


def process_mem_mib(pid: int) -> Optional[int]:
    """GPU memory (MiB) nvidia-smi reports for one process (None if it is not listed)."""
    try:
        txt = subprocess.run(["nvidia-smi"], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    for p in parse_nvidia_smi_processes(txt):
        if p["pid"] == pid:
            return p["mem_mib"]
    return None


def hardware() -> dict:
    """The machine a run ran on (owner 2026-11-24: recorded in every manifest): GPU(s) with driver and memory, CPU model
    and logical cores, RAM, kernel. Best effort; missing fields are None."""
    import platform
    import subprocess
    out = dict(gpus=[], cpu=None, cpu_logical_cores=os.cpu_count(), ram_gib=None, kernel=platform.release(),
               os=platform.platform())
    try:
        q = subprocess.run(["nvidia-smi", "--query-gpu=name,driver_version,memory.total,pci.bus_id",
                            "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=10).stdout
        for line in q.strip().splitlines():
            name, drv, mem, bus = [x.strip() for x in line.split(",")]
            out["gpus"].append(dict(name=name, driver=drv, memory_mib=int(float(mem)), pci_bus_id=bus))
    except Exception:                                       # noqa: BLE001
        pass
    try:
        for line in open("/proc/cpuinfo"):
            if line.startswith("model name"):
                out["cpu"] = line.split(":", 1)[1].strip()
                break
        for line in open("/proc/meminfo"):
            if line.startswith("MemTotal"):
                out["ram_gib"] = round(int(line.split()[1]) / 1024 / 1024, 1)
                break
    except OSError:
        pass
    return out
