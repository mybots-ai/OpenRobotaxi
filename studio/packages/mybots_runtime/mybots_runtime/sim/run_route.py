"""Isaac process: drive a campus route with the test driver through the control API and record the rig's sensors.

    /opt/IsaacSim/python.sh -m mybots_runtime.sim.run_route --rig R --route-json RUN/route.json --run-dir RUN
        [--cruise 4.0] [--estop-at-s S] [--max-time 150] [--watchdog-s 60]
(normally launched by `python3 -m mybots_runtime.cli_run`, which resolves the route with Lanelet2 first).

Pass criteria (summary.json "checks"):
  route_completed      base_link within 1 m of the route end, stopped (route mode)
  max_lateral_error    |base_link - centreline| <= 0.75 m over the route
  max_speed_error      |v - speed_ref| <= 0.5 m/s while driving (speed_ref: the controller's rate-limited reference)
  no_body_contact      no contact report on the vehicle body (chassis colliders) during the run
  estop_stop           (e-stop mode) stopped within v0^2 / (2 * emergency_decel) * 1.25 + v0 / control_hz
Exit 0 only if every check passes; 75 = watchdog abort; 4 = exception.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time
import traceback
from pathlib import Path

from mybots_runtime.drivers.path_follower import FollowerParams, PathFollower
from mybots_runtime.route import Route

LIMITS = dict(max_lateral_error_m=0.75, max_speed_error_mps=0.5, goal_tolerance_m=1.0, estop_margin=1.25)


def parse():
    ap = argparse.ArgumentParser()
    ap.add_argument("--rig", required=True)
    ap.add_argument("--route-json", required=True)
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--spawn", default="garage_exit_lane")
    ap.add_argument("--cruise", type=float, default=4.0)
    ap.add_argument("--estop-at-s", type=float, default=None)
    ap.add_argument("--max-time", type=float, default=150.0)
    ap.add_argument("--watchdog-s", type=float, default=60.0)
    ap.add_argument("--camera-format", choices=["png", "jpeg"], default="png")
    ap.add_argument("--mode", choices=["record", "preview"], default="record")
    ap.add_argument("--jpeg-quality", type=int, default=90)
    ap.add_argument("--live-stream", default=None, help="Preview drive: stream the chase camera every tick to this "
                    "shared-memory file (mybots_runtime.preview_stream; not sensor data, not recorded)")
    ap.add_argument("--keys-script", default=None, help="keyboard driver: scripted keys by tick (drivers.keyboard.KeySchedule) "
                    "instead of control.json - the Preview-drive equivalence gate")
    ap.add_argument("--driver", choices=["route", "keyboard"], default="route",
                    help="keyboard = the Studio's held keys from <run-dir>/control.json (Preview drive)")
    ap.add_argument("--time-of-day", choices=["day", "night"], default="day")
    ap.add_argument("--live-every", type=int, default=0, help="preview: write the chase image to <run-dir>/live every N ticks")
    ap.add_argument("--compat", default=None, help="another pin file than data/compatibility.json")
    ap.add_argument("--wheel-log", default=None, help="test tooling: write steering command, wheel angles and suspension "
                    "travel to this .npz (not part of the recording)")
    return ap.parse_args()


def _live_frame(s, live_dir, ticks, keep=4):
    """Preview drive: the chase image for the Studio (live/chase_<tick>.png; the newest few are kept)."""
    if s.mode != "preview":
        return
    s.snapshot_viewport(live_dir / f"chase_{ticks:06d}.png")
    old = sorted(live_dir.glob("chase_*.png"))[:-keep]
    for f in old:
        try:
            f.unlink()
        except OSError:
            pass


def main():
    a = parse()
    run_dir = Path(a.run_dir)
    route = Route.from_json(a.route_json)
    code, s = 4, None
    try:
        from mybots_runtime.sim.session import Session
        if a.mode == "preview" and a.live_stream and not a.live_every:
            os.environ["MYBOTS_PREVIEW_VIEWPORT"] = "0"     # the stream has its own render product
        s = Session.open(rig=a.rig, run_dir=run_dir, route_id=route.name, watchdog_s=a.watchdog_s, time_of_day=a.time_of_day,
                         camera_encoding=a.camera_format, jpeg_quality=a.jpeg_quality, mode=a.mode, **(dict(compat=a.compat) if a.compat else {}))
        dyn = s.dyn
        # a named spawn, or "x,y,yaw_deg" (e.g. the start of a reversed route; investigation tooling 2026-11-24)
        spawn = tuple(float(v) for v in a.spawn.split(",")) if "," in a.spawn else a.spawn
        drv = PathFollower(route, s.L, math.radians(float(dyn["max_steer_deg"])),
                           FollowerParams(cruise_mps=a.cruise, goal_tolerance_m=LIMITS["goal_tolerance_m"]))
        obs = s.reset(spawn)
        if a.mode == "preview":
            print("[route] PREVIEW DRIVE - NO SENSOR DATA (RTX sensors off, nothing recorded under sensors/)", flush=True)
            if a.live_stream:
                s.start_preview_stream(a.live_stream)
                print(f"[route] preview frames streamed to {a.live_stream}", flush=True)
            (run_dir / "preview_snapshots").mkdir(exist_ok=True)
        t0_ns = obs.t_ns
        commands = []
        if a.wheel_log:
            s.wheel_log = []
        max_lat, max_v_err, done, estop = 0.0, 0.0, False, None
        wall0, ticks = time.time(), 0
        stop_file, stopped = run_dir / "stop", False                 # the Studio's Stop: graceful, summary still written
        live_dir = run_dir / "live"
        if a.live_every:
            live_dir.mkdir(exist_ok=True)
        kbd = None
        if a.driver == "keyboard":
            from mybots_runtime.drivers.keyboard import KeyboardDriver, read_keys
            kbd = KeyboardDriver(float(dyn["max_speed_mps"]), math.radians(float(dyn["max_steer_deg"])), s.control_hz)
            sched = None
            if a.keys_script:
                from mybots_runtime.drivers.keyboard import KeySchedule
                sched = KeySchedule.load(a.keys_script)
            print("[route] keyboard driver: " + (f"scripted keys {a.keys_script}" if sched else "held keys from control.json"), flush=True)
        while (obs.t_ns - t0_ns) / 1e9 < a.max_time:
            if stop_file.exists():
                stopped = True
                print("[route] stopped by the user", flush=True)
                break
            if kbd is not None:                                       # Preview drive with the keyboard
                if sched is not None and ticks >= sched.end_tick:
                    break
                c = kbd.update(sched.keys_at(ticks) if sched is not None else read_keys(run_dir / "control.json")[0])
                if c.reset:
                    obs = s.reset(spawn)
                    continue
                if c.estop:
                    s.estop()
                else:
                    s.command(steer_rad=c.steer_rad, speed_mps=c.speed_mps)
                obs = s.step(); ticks += 1
                if a.live_stream:
                    s.write_preview_frame(obs.t_ns)
                if a.live_every and ticks % a.live_every == 0:
                    _live_frame(s, live_dir, ticks)
                continue
            st, v_target, done = drv.update(obs.pose_map[0], obs.pose_map[1], obs.yaw, obs.twist["v_long_mps"])
            commands.append(math.degrees(st))
            if estop is None:
                if done:
                    break
                max_lat = max(max_lat, abs(route.project(obs.pose_map[:2], hint=drv.seg)[1]))
                if a.estop_at_s is not None and drv.s >= a.estop_at_s:
                    estop = dict(s_m=round(drv.s, 2), t_ns=obs.t_ns, v0_mps=obs.twist["v_long_mps"], xy=list(obs.pose_map[:2]))
                    s.estop()
                else:
                    s.command(steer_rad=st, speed_mps=v_target)
            obs = s.step()
            ticks += 1
            if a.live_stream:                                     # Bug 21: the route follower's live picture too
                s.write_preview_frame(obs.t_ns)
            if a.mode == "preview" and ticks in (90, 600, 1200):
                s.snapshot_viewport(run_dir / "preview_snapshots" / f"chase_{ticks:05d}.png")
            if a.live_every and ticks % a.live_every == 0:
                _live_frame(s, live_dir, ticks)
            if estop is None:
                max_v_err = max(max_v_err, abs(obs.twist["v_long_mps"] - s._applied["speed_ref"]))
            elif abs(obs.twist["v_long_mps"]) < 0.02 and "stop_t_ns" not in estop:
                estop.update(stop_t_ns=obs.t_ns, stop_xy=list(obs.pose_map[:2]))
                for _ in range(s.control_hz):            # 1 s standstill hold, still recorded
                    obs = s.step(); ticks += 1
                    if a.live_stream:                    # Bug 21: a frame is due on every tick of a stream
                        s.write_preview_frame(obs.t_ns)
                break
        wall = time.time() - wall0
        end = route.points[-1]
        dist_end = math.hypot(obs.pose_map[0] - end[0], obs.pose_map[1] - end[1])
        body = [c for c in s.contacts]                       # contact reports exist only for the vehicle body
        checks = {}
        if kbd is not None or stopped:                                # free driving / stopped early: no route verdict
            pass
        elif a.estop_at_s is None:
            checks["route_completed"] = dict(passed=bool(done) and dist_end <= LIMITS["goal_tolerance_m"],
                                             measured=dict(distance_to_end_m=round(dist_end, 3), route_s_m=round(drv.s, 2),
                                                           route_length_m=round(route.length_m, 2)),
                                             bounds=dict(goal_tolerance_m=LIMITS["goal_tolerance_m"]))
        if kbd is None:
          checks["max_lateral_error"] = dict(passed=max_lat <= LIMITS["max_lateral_error_m"], measured=dict(max_m=round(max_lat, 3)),
                                           bounds=dict(max_m=LIMITS["max_lateral_error_m"]))
          checks["max_speed_error"] = dict(passed=max_v_err <= LIMITS["max_speed_error_mps"], measured=dict(max_mps=round(max_v_err, 3)),
                                         bounds=dict(max_mps=LIMITS["max_speed_error_mps"]))
        checks["no_body_contact"] = dict(passed=not body, measured=dict(contacts=[f"{x} <-> {y}" for x, y in body][:10]))
        if a.estop_at_s is not None:
            v0 = float(estop["v0_mps"]) if estop else 0.0
            d = math.hypot(estop["stop_xy"][0] - estop["xy"][0], estop["stop_xy"][1] - estop["xy"][1]) if estop and "stop_xy" in estop else None
            bound = v0 * v0 / (2 * float(dyn["emergency_decel_mps2"])) * LIMITS["estop_margin"] + v0 / s.control_hz
            checks["estop_stop"] = dict(passed=d is not None and d <= bound,
                                        measured=dict(v0_mps=round(v0, 3), stop_distance_m=None if d is None else round(d, 3),
                                                      stop_time_s=None if not estop or "stop_t_ns" not in estop else round((estop["stop_t_ns"] - estop["t_ns"]) / 1e9, 3),
                                                      at_route_s_m=estop["s_m"] if estop else None),
                                        bounds=dict(max_distance_m=round(bound, 3), emergency_decel_mps2=dyn["emergency_decel_mps2"]))
        status = "PASS" if all(c["passed"] for c in checks.values()) else "FAIL"
        summary = dict(route=route.name, mode="keyboard" if kbd is not None else ("estop" if a.estop_at_s is not None else "route"),
                       status=status, checks=checks, stopped_by_user=stopped, driver=a.driver, time_of_day=a.time_of_day,
                       sim_s=round((obs.t_ns - t0_ns) / 1e9, 3), ticks=ticks, wall_s=round(wall, 2),
                       ms_per_control_tick=round(1000 * wall / max(ticks, 1), 2),
                       ms_per_physics_step=round(1000 * wall / max(ticks * s.substeps, 1), 3),
                       realtime_factor=round((obs.t_ns - t0_ns) / 1e9 / wall, 3) if wall else None,
                       route_start_t_ns=t0_ns, estop=estop, limits=LIMITS, session_mode=a.mode,
                       produces_sensor_data=bool(s.sensors),
                       timing=dict(render_step_ms_per_tick=round(1000 * s.timing["step_render_s"] / max(s.timing["ticks"], 1), 2),
                                   record_ms_per_tick=round(1000 * s.timing["record_s"] / max(s.timing["ticks"], 1), 2)))
        if a.wheel_log:
            import numpy as np
            np.savez(a.wheel_log, **{route.name: np.array(s.wheel_log), "command_deg": np.array(commands),
                                     "limit_deg": float(dyn["max_steer_deg"]), "rate_hz": s.grid_hz})
        manifest = s.close(summary)
        s = None
        summary["rtx_anomalies"] = manifest.get("rtx_anomalies", {})   # every run reports thinned / collapsed / skipped
        ge = manifest.get("gpu_environment", {})
        summary["gpu_environment"] = dict(other_heavy_at_start=[f"{p.get('name')} ({p.get('mem_mib')} MiB)" for p in ge.get("at_start", {}).get("heavy", [])],
                                          other_isaac_kit_at_start=len(ge.get("at_start", {}).get("other_isaac_kit_processes", [])),
                                          warning=bool(ge.get("at_start", {}).get("warning")), during=ge.get("during"),
                                          studio_monitor=ge.get("at_start", {}).get("studio_monitor"))
        sc = manifest.get("studio_context")
        summary["studio_context"] = sc                    # the mode actually used (None: plain CLI run)
        summary["kit_cache_at_start"] = manifest.get("kit_cache_at_start")   # warm / cold caches (RTF tables)
        summary["studio_fallbacks"] = (sc or {}).get("fallbacks", [])
        (run_dir / "summary.json").write_text(json.dumps(summary, indent=1) + "\n")
        print(f"[route] {route.name} {summary['mode']}: {status} sim {summary['sim_s']} s, {summary['ms_per_physics_step']} ms/physics step "
              f"({summary['ms_per_control_tick']} ms/tick, RTF {summary['realtime_factor']})", flush=True)
        for k, c in checks.items():
            print(f"[route]   {k}: {'PASS' if c['passed'] else 'FAIL'} {json.dumps(c['measured'])}", flush=True)
        print(f"[route]   streams {json.dumps({k: v['frames'] for k, v in manifest['streams'].items()})}", flush=True)
        print(f"[route]   rtx anomalies {json.dumps(summary['rtx_anomalies'])}", flush=True)
        code = 0 if status == "PASS" else 1
    except Exception:
        traceback.print_exc()
        (run_dir / "error.txt").write_text(traceback.format_exc())
        code = 4
    finally:
        sys.stdout.flush()
        os._exit(code)


if __name__ == "__main__":
    main()
