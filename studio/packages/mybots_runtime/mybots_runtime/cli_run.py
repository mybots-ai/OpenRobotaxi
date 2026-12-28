"""`mybots-run` (system python): resolve the route with Lanelet2 from the pinned campus, then run it in Isaac.

    python3 -m mybots_runtime.cli_run --rig rigs/examples/or68_first_drive.rig.json --route garage_hall_loop --run-dir runs/x
        [--estop-at-s 120] [--cruise 4] [--max-time 150] [--watchdog-s 60] [--timeout 1800 (0: none)]

The Isaac process is `python.sh -m mybots_runtime.sim.run_route`. Exit code (taken from the run directory, since
python.sh maps every failure to 1): 0 PASS, 1 FAIL, 75 watchdog abort, 4 error, 124 outer timeout. The route copy written to <run-dir>/route.json is what the run used.
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

from mybots_runtime.pins import DEFAULT_COMPAT, Pins
from mybots_runtime.route import Route

ROOT = Path(__file__).resolve().parents[3]


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--rig", required=True)
    ap.add_argument("--route", required=True, choices=["garage_hall_loop", "garage_j1_loop", "garage_exit_short"])
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--estop-at-s", type=float, default=None)
    ap.add_argument("--cruise", type=float, default=4.0)
    ap.add_argument("--max-time", type=float, default=150.0)
    ap.add_argument("--watchdog-s", type=float, default=60.0)
    ap.add_argument("--timeout", type=float, default=1800.0,
                    help="wall-clock limit in s (then exit 124); 0 = none: the run is ended only when it stops making "
                         "progress (the heartbeat watchdog, exit 75). The app passes 0 (owner's answer Q18)")
    ap.add_argument("--startup-limit", type=float, default=0.0,
                    help="wall-clock limit in s for the start-up only, until the simulation's first step (then exit 75, "
                         "watchdog.json names the limit; a SIGTERM during the start-up also ends the Isaac process); "
                         "0 = none (the default). The app passes 1800 with --timeout 0 (Q18, review B-1)")
    ap.add_argument("--camera-format", choices=["png", "jpeg"], default="png",
                    help="png = lossless (default); jpeg = opt-in lossy for long runs (recorded in the manifest)")
    ap.add_argument("--jpeg-quality", type=int, default=90)
    ap.add_argument("--mode", choices=["record", "preview"], default="record",
                    help="preview = Preview drive: NO sensor data, chase camera")
    ap.add_argument("--spawn", default="garage_exit_lane")
    ap.add_argument("--driver", choices=["route", "keyboard"], default="route")
    ap.add_argument("--time-of-day", choices=["day", "night"], default="day")
    ap.add_argument("--live-every", type=int, default=0)
    ap.add_argument("--live-stream", default=None, help="Preview drive: shared-memory frame stream path (the Studio)")
    ap.add_argument("--keys-script", default=None, help="keyboard driver: scripted keys by tick (equivalence gate)")
    ap.add_argument("--compat", default=None, help="another pin file (data/compatibility.*.json), e.g. an exact release candidate under test; recorded in the manifest")
    ap.add_argument("--wheel-log", default=None, help="test tooling: steering and suspension travel (.npz), not part of the recording")
    ap.add_argument("--isaac-python", default=os.environ.get("ISAAC_PYTHON", "/opt/IsaacSim/python.sh"))
    a = ap.parse_args(argv)
    from mybots_runtime.rig.model import Rig
    from mybots_runtime.rig.model import RigRefused
    from mybots_runtime.supported import UnsupportedProfile
    try:                                                     # V11-supported / design mounts: refused before Kit starts
        rig = Rig.load(a.rig)
    except UnsupportedProfile as e:
        print(f"REFUSED: {e}", file=sys.stderr)
        return 2
    except RigRefused as e:
        print(f"REFUSED: rig {a.rig} cannot be opened: {e}", file=sys.stderr)
        return 2
    tag = (rig.vehicle or {}).get("tag")
    if not Pins.installed(tag, Path(a.compat).resolve() if a.compat else DEFAULT_COMPAT):     # never run with another vehicle in its place
        print(f"REFUSED: rig {a.rig} " + (f"was made for vehicle {tag}, which is not installed" if tag else "does not say which vehicle it was made for"), file=sys.stderr)
        return 2
    run_dir = Path(a.run_dir); run_dir.mkdir(parents=True, exist_ok=True)
    env_pin = (Pins.load(Path(a.compat).resolve()) if a.compat else Pins.load()).environment
    route = Route.from_lanelet2(env_pin.checkout, a.route)
    route.to_json(run_dir / "route.json")
    cmd = [a.isaac_python, "-m", "mybots_runtime.sim.run_route", "--rig", str(Path(a.rig).resolve()),
           "--route-json", str(run_dir / "route.json"), "--run-dir", str(run_dir), "--cruise", str(a.cruise),
           "--max-time", str(a.max_time), "--watchdog-s", str(a.watchdog_s),
           "--camera-format", a.camera_format, "--jpeg-quality", str(a.jpeg_quality), "--mode", a.mode,
           "--spawn", a.spawn, "--driver", a.driver, "--time-of-day", a.time_of_day, "--live-every", str(a.live_every)] + \
        (["--live-stream", a.live_stream] if a.live_stream else []) + \
        (["--keys-script", str(Path(a.keys_script).resolve())] if a.keys_script else [])
    if a.compat:
        cmd += ["--compat", str(Path(a.compat).resolve())]
    if a.wheel_log:
        cmd += ["--wheel-log", str(Path(a.wheel_log).resolve())]
    if a.estop_at_s is not None:
        cmd += ["--estop-at-s", str(a.estop_at_s)]
    env = dict(os.environ, PYTHONPATH=str(ROOT / "packages" / "mybots_runtime"))
    with open(run_dir / "run.log", "w") as log:
        # external watchdog supervisor (2026-11-24): a GIL-holding hang -> watchdog.json + exit 75
        from mybots_runtime.supervise import supervise
        code = supervise(cmd, run_dir, run_dir / "heartbeat.json", kit_log=str(run_dir / "kit.log"),
                         timeout_s=a.timeout if a.timeout > 0 else None, env=env, cwd=ROOT, stdout=log,
                         startup_limit_s=a.startup_limit if a.startup_limit > 0 else None)
    # Isaac's python.sh maps every non-zero exit status to 1, so the outcome comes from the run directory
    if (run_dir / "watchdog.json").is_file():
        code = 75
    elif (run_dir / "summary.json").is_file():
        import json
        code = 0 if json.loads((run_dir / "summary.json").read_text()).get("status") == "PASS" else 1
    elif (run_dir / "error.txt").is_file():
        code = 4
    for line in (run_dir / "run.log").read_text(errors="replace").splitlines():
        if line.startswith(("[route]", "[watchdog]", "[session]")):
            print(line)
    return code


if __name__ == "__main__":
    sys.exit(main())
