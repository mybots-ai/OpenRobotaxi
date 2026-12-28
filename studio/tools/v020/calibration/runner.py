"""Calibration room runner. One process per run; the Studio talks to it only through files. NOT RUN YET (C8 first).

    python3 tools/gates/limit.py 2700 /opt/IsaacSim/python.sh tools/v020/calibration/runner.py \
        --run-dir DIR --rig RIG.json --campus-tag v0.6.6 [--compat data/compatibility.json] --damping 1e5 \
        [--limits tools/v020/calibration/frozen_limits_rev8.json] [--set-dps 6] [--rehearsal] \
        [--ultrasonic raycast,acoustic] [--max-wall-s 2400] [--expected-disk-gb 4.2]

Phases, STOP handling and files: docs/v020_sensors/CALIBRATION_ROOM_PLAN.md sections 2-3 and 13; contract.py.
- Inputs (room_inputs.py), checked in preflight before Kit: the campus release is an input (--campus-tag must be the
  tag the pins file --compat pins, and v0.6.6 or later; the Studio pins v0.6.6 since 2026-12-16); the pinned targets
  file must carry the two ultrasonic poles; the rig goes through S's loader
  and validator (radar refused). After the stage opens: the v0.6.6 turntable content (dynamic deck, Turntable_Joint
  with its angular drive, damping = --damping, D14) is checked and never re-authored. A refusal = status "error".
- Recording: the runtime Session (S's recorder; room_session.RoomSession): cameras and lidar as format-3 streams, every
  frame stamped with its physics step (t_ns = step x 1/600 s). --ultrasonic adds Agent U's NVIDIA heads on all 8 OR68
  ultrasonic mounts; their readings go to room-run files (room_record.py): S's format-4 ultrasonic writer exists
  (mybots_runtime/sensors/us_record.py) but S's ultrasonic rig types are REFUSED, so the Session creates no such
  streams (room-only; lead order F3: kept for now, field names aligned where us_record has them). The turntable track,
  the manifest "calibration" block and the copy of result.json use S's mybots_runtime.calibration_record.
- load(): the runtime vehicle setup (Session, session.py:334-353), D21 (sticky tyre off in our root layer, read back
  before play and at the end), the FixedJoint (disabled), deck / chassis mass read back (D17).
- STOP (<run_dir>/stop) is checked EVERY physics step (in the physics-step callback). During the turn: drive target 0,
  record until the deck rests, finalise, result status "stopped", verdict null. During load/settle: no motion.
- Limits are never typed in this file: --limits is the frozen revision 8 table as JSON (frozen_limits_rev8.json,
  checked against the rules file by test_frozen_limits.py). Without it every check is NOT JUDGED "rules not approved".
- --rehearsal (plan section 13 (d)): result.json "judged": false, "purpose": "C8 rehearsal"; never a verdict of record.
- --crash-rule (C4c, C4a, C5; user decisions 2026-12-19, plan section 9b): a session whose Kit log (<run_dir>/kit.log) holds an
  NVIDIA crash line ([Fatal], or CUDA error 700; contract.nvidia_crash_lines) is never judged: result.json "judged":
  false, "crashed": true, "crash_lines", verdict null, also when it finished, timed out or errored. Exit codes
  unchanged. Off by default: the user's rule is for C4c, extended to C4a and C5 (second decision 2026-12-19); not C4b
  (user: "Not to C4b (already running; no mid-run changes)").
  [2026-12-22, rules section 20.5, C4a: with --finished-is-session a session that FINISHED recording is judged as
  recorded ("A run that finished recording is a session, not a crash"), result.json keeps "crash_lines" and
  "crash_line_in_finished_recording": true; timed-out, errored and stopped sessions with a crash line stay crashed]
- Hard wall-time limit (--max-wall-s): result status "timeout", exit 3. Disk: guards.require_disk refuses below
  expected + 10 GB floor (exit 4) and prints free disk at start and end. The launch goes through tools/gates/limit.py
  (outer time limit; LIMIT_MIN_FREE_GB ends the step on a low disk; limit.py counts GiB).
- Preflight also refuses an OWN leftover Kit process (own_leftover_kit; lead decision 2026-12-16); other Isaac / Kit
  processes only warn and are recorded (as sim/session.py:169-172).
- CAL-T1 is judged from the settle samples when the limits are given; a FAIL stops the run before the turn.
- Deck read-back (APPROVED, user answers round 2, item 2): the judged deck angle and the 360 deg cut come from PhysX's
  own rigid-body quaternion (kit_stage.physx_orientation), read every physics step; backends that do not declare
  estimators.turntable.DECK_YAW_SOURCE_PHYSX get CAL-T2 / CAL-T3 NOT JUDGED. <run_dir>/poses.npz keeps the per-step
  read-back (step, t_s, deck_yaw_deg = PhysX, deck_quat_xyzw, deck_yaw_usd_deg, chassis_yaw_deg, chassis_pos,
  chassis_quat_xyzw, deck_angvel_z_dps = PhysX's deck angular velocity z, deg/s, as C2 read it (C8 F5, not judged;
  its steady mean in result.json turntable.physx_deck_speed), t_start, t_brake, t_stop_seen, step_start, step_cut).
  settle.npz keeps the per-step CAL-T1 settle series (C8 F2). CAL-T1 linear speed = displacement over the T1_hold_s
  window (t1_linear_speed; computation fix after C8, D1), the per-step value kept as lin_step_mps.
- Estimate (phase 6, offline, no Kit): estimate.py on the recording (CAL-F1 coverage, Raycast read-step check, CAL-U1,
  CAL-U2, camera, lidar where built), then thinning of the camera frames (C38) after their output and checksums.
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))                                   # repo convention: tools are not a package

import guards                                                      # noqa: E402
from contract import (CRASH_STATE, RunFiles, combine_verdicts, missing_planes_note, nvidia_crash_lines,  # noqa: E402
                      scrub_states)
from estimators import turntable as tt                             # noqa: E402


_scrub_states = scrub_states                                       # moved to contract.py (shared with estimate.py)
CRASH_NOTE = ("NVIDIA crash in this session (Kit log): not judged; re-run it, at most 2 re-runs; if all 3 crash, stop and "
              "report (user decision 2026-12-19)")


SETTLE_SERIES = ("t_s", "lin_mps", "lin_step_mps", "ang_dps", "chassis_pos", "chassis_quat_xyzw")


def t1_linear_speed(st: dict, hold_s) -> dict:
    """CAL-T1 linear speed from the settle positions (computation fix after C8, D1, 2026-12-17; rules change log,
    CAL-T1, limit unchanged; window fix, lead decision 2026-12-17): lin_mps = tt.windowed_linear_speed, the largest
    distance between two positions within one hold window / hold (hold_s = T1_hold_s from the approved rules file),
    NaN until a full window exists. The per-step value
    |p1 - p0| x physics Hz is kept as lin_step_mps (information: its float32 floor is 1.14 mm/s at y = -30 m).
    Without chassis_pos (a backend that gives lin_mps itself) or without T1_hold_s (no rules file: CAL-T1 is NOT
    JUDGED anyway) st is returned unchanged; lin_mps_source says which."""
    if not st.get("t_s") or not st.get("chassis_pos") or len(st["chassis_pos"]) != len(st["t_s"]):
        return dict(st, lin_mps_source=st.get("lin_mps_source", "backend"))
    if hold_s is None:
        return dict(st, lin_mps=list(st.get("lin_step_mps", st.get("lin_mps", []))),
                    lin_mps_source="per physics step (no T1_hold_s: rules file not given)")
    lin = tt.windowed_linear_speed(st["t_s"], st["chassis_pos"], float(hold_s))
    out = dict(st, lin_mps=[float(v) for v in lin],
               lin_mps_source=f"max |p(s) - p(s')| over s, s' in [t - T1_hold_s, t] / T1_hold_s, "
                              f"T1_hold_s = {float(hold_s)} s (D1, window fix)")
    if "lin_step_mps" not in st and "lin_mps" in st:
        out["lin_step_mps"] = list(st["lin_mps"])
    return out


def _nanmax(xs):
    v = [x for x in xs if x == x]
    return max(v) if v else None


def _settle_summary(st: dict) -> dict:
    """result.json keeps the settle outcome, the sample count and the largest speeds of the last second (CAL-T1
    hold length T1_hold_s is 1 s; listed only), not the per-step series (those go to settle.npz)."""
    out = {k: v for k, v in st.items() if k not in SETTLE_SERIES}
    if "t_s" in st:
        out["n_samples"] = len(st["t_s"])
        if st["t_s"] and "lin_mps" in st and "ang_dps" in st:
            t_end = st["t_s"][-1]
            last = [i for i, t in enumerate(st["t_s"]) if t > t_end - 1.0]
            out["last_1s_max_lin_mps"] = _nanmax([st["lin_mps"][i] for i in last])
            out["last_1s_max_ang_dps"] = _nanmax([st["ang_dps"][i] for i in last])
            if "lin_step_mps" in st and len(st["lin_step_mps"]) == len(st["t_s"]):
                out["last_1s_max_lin_step_mps"] = _nanmax([st["lin_step_mps"][i] for i in last])
    return out


def write_settle(run_dir, st: dict) -> str | None:
    """The per-physics-step settle series (CAL-T1 inputs) -> <run_dir>/settle.npz (C8 F2: kept so the CAL-T1
    computation can be checked on the data). None when the backend gave no series."""
    import numpy as np
    if not st.get("t_s"):
        return None
    out = {k: np.asarray(st[k], dtype=float) for k in SETTLE_SERIES if k in st and len(st[k]) == len(st["t_s"])}
    out["t_enable_s"] = np.asarray(float(st.get("t_enable_s", np.nan)))
    p = Path(run_dir) / "settle.npz"
    np.savez_compressed(p, **out)
    return p.name


def _proc_probe(pid: int) -> dict:
    """cwd, command line and the Kit root variable of a process, from /proc (empty strings when not readable)."""
    import os
    out = dict(cwd="", cmd="", kit_root="")
    try:
        out["cwd"] = os.readlink(f"/proc/{pid}/cwd")
    except OSError:
        pass
    try:
        out["cmd"] = open(f"/proc/{pid}/cmdline", "rb").read().replace(b"\0", b" ").decode(errors="replace")
    except OSError:
        pass
    try:
        env = open(f"/proc/{pid}/environ", "rb").read().split(b"\0")
        out["kit_root"] = next((e.split(b"=", 1)[1].decode(errors="replace") for e in env
                                if e.startswith(b"MYBOTS_KIT_USER_ROOT=")), "")
    except OSError:
        pass
    return out


def own_leftover_kit(kit_procs: list, repo: Path | None = None, probe=_proc_probe, is_ancestor=None) -> list:
    """The Isaac/Kit processes (gpu_env snapshot list) that are OUR leftovers: started from this checkout (working
    directory inside it, its path on the command line, or MYBOTS_KIT_USER_ROOT inside it, kit_isolation.py:24) and not
    an ancestor of this run (a Studio that launched the runner is an ancestor and never a leftover, with or without
    MYBOTS_STUDIO_CONTEXT). Lead decision 2026-12-16: only these are refused; others warn."""
    if is_ancestor is None:
        from mybots_runtime.gpu_env import is_ancestor
    repo = Path(repo or HERE.parents[2]).resolve()
    root = str(repo)

    def inside(path: str) -> bool:
        return bool(path) and (path == root or path.startswith(root + "/"))
    out = []
    for p in kit_procs:
        pid = int(p["pid"])
        if is_ancestor(pid):
            continue
        pr = probe(pid)
        why = ("cwd in this checkout" if inside(pr.get("cwd", "")) else
               "kit root in this checkout" if inside(pr.get("kit_root", "")) else
               "this checkout on its command line" if (root + "/") in (pr.get("cmd") or p.get("cmd", "")) else None)
        if why:
            out.append(dict(pid=pid, cmd=(pr.get("cmd") or p.get("cmd", ""))[:160], own_because=why))
    return out


class Backend:
    """What the runner needs from a simulation. A fake backend drives the unit tests."""

    deck_yaw_source: str | None = None                        # tt.DECK_YAW_SOURCE_PHYSX for a judged run

    def preflight(self) -> dict:                             # dict(ok, problems, ...); before Kit
        return dict(ok=True, problems=[], note="this backend has no preflight checks")

    def load(self) -> dict: ...
    def settle(self, stop_requested) -> dict: ...            # dict(ok, stopped, t_enable_s, t_s, ang_dps, and
    #                                                          chassis_pos (runner computes lin_mps, D1) or lin_mps)
    def set_target_dps(self, dps: float) -> None: ...
    def step(self) -> dict: ...                              # dict(t_s, deck_yaw_deg, chassis_yaw_deg, frames)
    #                                                          optional: step, deck_quat_xyzw, deck_yaw_usd_deg,
    #                                                          chassis_pos, chassis_quat_xyzw

    def run_steps(self, on_step) -> None:
        """Call on_step(sample) for every physics step until it returns True. on_step may call set_target_dps() and
        that command must act from the next physics step on. Default: one step() per sample."""
        while not on_step(self.step()):
            pass
    def finalise(self, run_dir: Path) -> dict: ...
    def close(self) -> None: ...


class Runner:
    def __init__(self, files: RunFiles, backend: Backend, set_dps: float, limits: dict | None,
                 turn_deg: float = 360.0, rest_dps: float | None = None, max_brake_s: float = 30.0,
                 max_turn_sim_s: float | None = None, rehearsal: bool = False, crash_probe=None,
                 p2_exclusion: bool = False, finished_is_session: bool = False, purpose: str | None = None):
        # --rehearsal (plan section 13 (d)): never a verdict of record
        self.rehearsal = bool(rehearsal)
        # crash rule (user decision 2026-12-19, plan section 9b): crash_probe() -> the session's NVIDIA crash lines
        self.crash_probe = crash_probe
        # user clarifications 2026-12-22 (rules section 20): --p2-exclusion applies the CAL-P2 screening (C4a, C4b);
        # --finished-is-session: a session that finished recording is judged also with an NVIDIA crash line in its
        # Kit log (C4a; the crash lines are written to result.json, the job checks the recording's completeness)
        self.p2_exclusion = bool(p2_exclusion)
        self.finished_is_session = bool(finished_is_session)
        self.marker = rehearsal_marker(rehearsal, purpose)
        self.f, self.b, self.set_dps, self.limits = files, backend, float(set_dps), limits
        self.turn_deg = float(turn_deg)
        # rest threshold for ending the brake phase: the approved CAL-T4 value, else a measurement-only fallback
        self.rest_dps = float(rest_dps if rest_dps is not None else (limits or {}).get("T4_rest_dps", 0.1))
        self.max_brake_s = float(max_brake_s)
        self.max_turn_sim_s = float(max_turn_sim_s or 3.0 * self.turn_deg / self.set_dps)
        self.rec = dict(t_s=[], deck_yaw_deg=[], chassis_yaw_deg=[])
        self.rec_extra = dict(step=[], deck_quat_xyzw=[], deck_yaw_usd_deg=[], chassis_pos=[], chassis_quat_xyzw=[],
                              deck_angvel_z_dps=[])
        self.marks = dict(t_start=None, t_brake=None, t_stop_seen=None, step_start=None, step_cut=None,
                          step_stop_seen=None)
        # what is known so far (preflight, load, settle summary): every result carries it, also stopped / error /
        # timeout (C8 F6: the stopped run 2 result had no preflight and no settle)
        self.ctx = {}

    def _result(self, status, verdict, reason, **fields):
        """result.json. With --rehearsal (lead nit, 2026-12-16): no PASS / FAIL anywhere: verdict null, verdict_note
        "rehearsal, not judged", every check state PASS / FAIL replaced by "rehearsal, not judged"; all numbers kept.
        The phases reached so far (self.ctx: preflight, load, settle) are always included.
        Crash rule (user decision 2026-12-19, plan section 9b): when the session's Kit log holds an NVIDIA crash line
        (contract.nvidia_crash_lines), the result is never judged, whatever the status: "judged": false, "crashed":
        true, the crash lines, verdict null, every PASS / FAIL state replaced by "NVIDIA crash, not judged"; all
        numbers kept. The session is re-run (at most 2 re-runs; if all 3 crash, stop and report)."""
        fields = {**self.ctx, **fields}
        crash = self._crash_lines()
        if crash and status == "finished" and self.finished_is_session and not self.rehearsal:
            # user 2026-12-22 (rules section 20.5; fourth message point 4, relayed by the lead: "A run that finished
            # recording is a session, not a crash."; fifth message B1: "Yes, if the recording passes its normal
            # completeness checks ... Always report the crash line"): judged as recorded; the lines are kept here and
            # the job (c4a_session.py launch-kind) checks the completeness and reports them
            return self.f.result(status, verdict, reason, **self.marker, crash_lines=crash,
                                 crash_line_in_finished_recording=True,
                                 crash_line_rule="CALIBRATION_PASS_RULES_DRAFT.md section 20.5 (user 2026-12-22): a "
                                                 "finished recording is a session, not a crash, if it is complete",
                                 **fields)
        if crash:
            fields = scrub_states(fields, CRASH_STATE)
            marker = dict(self.marker, judged=False, crashed=True, crash_lines=crash,
                          crash_rule="CALIBRATION_ROOM_PLAN.md section 9b (user decision 2026-12-19)")
            return self.f.result(status, None, reason, verdict_note=CRASH_NOTE, **marker, **fields)
        if self.rehearsal:
            fields = _scrub_states(fields)
            return self.f.result(status, None, reason, verdict_note="rehearsal, not judged", **self.marker, **fields)
        return self.f.result(status, verdict, reason, **self.marker, **fields)

    def _crash_lines(self) -> list:
        if self.crash_probe is None:
            return []
        try:
            return list(self.crash_probe() or [])
        except Exception as e:                                         # noqa: BLE001 - a probe failure is reported
            return [f"crash probe failed: {type(e).__name__}: {e}"]

    def _stopped(self, phase, reason, **extra):
        self.f.progress(phase, force=True, message=reason)
        return self._result("stopped", None, reason, **extra)

    def run(self) -> dict:
        f, b = self.f, self.b
        f.progress("preflight", force=True)
        if f.stop_requested():
            return self._stopped("preflight", "stopped before load")
        pf = b.preflight()
        if not pf.get("ok"):
            reason = "preflight: " + "; ".join(pf.get("problems") or ["failed"])
            f.progress("preflight", force=True, message=reason)
            return self._result("error", None, reason, preflight=pf)
        self.ctx["preflight"] = pf
        if f.stop_requested():
            return self._stopped("preflight", "stopped before load")
        f.progress("load", force=True)
        load = b.load()
        self.ctx["load"] = load
        vel = (load or {}).get("velocities_to_usd") if isinstance(load, dict) else None
        if vel is not None:                     # T3 (user order 2026-12-17): the setting recorded in the preflight too
            self.ctx["preflight"] = dict(self.ctx["preflight"], velocities_to_usd=dict(
                vel, recorded="read back at load (Kit setting; the preflight runs before Kit)"))
        if f.stop_requested():
            return self._stopped("load", "stopped during load")
        f.progress("settle", force=True)
        st = b.settle(f.stop_requested)
        st = t1_linear_speed(st, (self.limits or {}).get("T1_hold_s"))
        try:
            st["series_file"] = write_settle(f.run_dir, st)
        except Exception as e:                                         # noqa: BLE001 - never ends the run
            st["series_file"] = f"not written: {type(e).__name__}: {e}"
        self.ctx["settle"] = _settle_summary(st)
        if st.get("stopped") or f.stop_requested():
            return self._stopped("settle", "stopped during settle")
        t1 = self._judge_settle(st)
        if not self.rehearsal and (not st.get("ok") or t1["state"] == "FAIL"):   # rehearsal: listed, turn goes on
            fin = b.finalise(f.run_dir)
            if not st.get("ok"):
                t1 = dict(state="FAIL" if self.limits else "NOT JUDGED", measured=_settle_summary(st),
                          reason="did not settle" if self.limits else "rules not approved")
            checks = {"CAL-T1": t1}
            return self._result("finished", combine_verdicts(checks), "did not settle", checks=checks, files=fin)

        # ---- turn: every physics step through _turn_step (in the physics-step callback for the Isaac backend)
        self._turn = dict(started=False, prev=None, cum=0.0, stop_seen_t=None, brake_t=None, phase="turn",
                          t_start=None, step_start=None, step_cut=None, step_stop_seen=None)
        b.set_target_dps(self.set_dps)
        b.run_steps(self._turn_step)
        tr = self._turn
        t_start, brake_t, stop_seen_t = tr["t_start"], tr["brake_t"], tr["stop_seen_t"]

        f.progress("finalise", force=True)
        self.marks.update(t_start=t_start, t_brake=brake_t, t_stop_seen=stop_seen_t, step_start=tr["step_start"],
                          step_cut=tr["step_cut"], step_stop_seen=tr["step_stop_seen"])
        poses = self._write_poses(f.run_dir)
        fin = b.finalise(f.run_dir)
        fin = dict(fin or {}, poses=poses)
        meas = self._turntable_measurements(t_start, brake_t, stop_seen_t)
        if stop_seen_t is not None:
            return self._result("stopped", None, "stopped by the user", turntable=meas, files=fin,
                                timing=self._timing())
        f.progress("estimate", force=True)
        checks = {"CAL-T1": t1}
        checks.update(self._judge_turntable(meas))
        sensors = self._judge_sensors(fin)
        checks.update(sensors.pop("checks", {}))
        f.progress("done", force=True)
        # user decision 2026-12-17: a judged run with any MISSING plane is reported, never passed (rehearsal: no text)
        note = None if self.rehearsal else missing_planes_note(checks)
        return self._result("finished", combine_verdicts(checks), note or "", checks=checks, turntable=meas, files=fin,
                            sensors=sensors, timing=self._timing())

    def _turn_step(self, s) -> bool:
        """One physics step of the turn (and brake): keep the read-back, unwrap the PhysX deck yaw, cut at turn_deg at
        the first step that reaches it, STOP at the step the stop file is seen. True = done."""
        f, b, tr = self.f, self.b, self._turn
        self._keep(s)
        if not tr["started"]:
            tr.update(started=True, prev=s, t_start=s["t_s"], step_start=s.get("step"))
            return False
        prev = tr["prev"]
        d = (s["deck_yaw_deg"] - prev["deck_yaw_deg"] + 180.0) % 360.0 - 180.0
        tr["cum"] += d
        angle = abs(tr["cum"])
        if tr["stop_seen_t"] is None and f.stop_requested():
            tr.update(stop_seen_t=s["t_s"], step_stop_seen=s.get("step"), stop_seen_wall=time.time())
            if tr["brake_t"] is None:
                b.set_target_dps(0.0)
                tr.update(brake_t=s["t_s"], phase="brake")
        if tr["brake_t"] is None and angle >= self.turn_deg:
            b.set_target_dps(0.0)
            tr.update(brake_t=s["t_s"], phase="brake", step_cut=s.get("step"), angle_at_cut=angle)
        step_dps = abs(d) / max(s["t_s"] - prev["t_s"], 1e-9)
        tr["prev"] = s
        f.progress(tr["phase"], t_sim_s=round(s["t_s"] - tr["t_start"], 3), physics_step=s.get("step"),
                   angle_deg=round(angle, 3), speed_dps=round(step_dps, 3), frames=s.get("frames", {}))
        if tr["brake_t"] is not None and step_dps < self.rest_dps:
            return True
        if tr["brake_t"] is not None and s["t_s"] - tr["brake_t"] > self.max_brake_s:
            return True
        if tr["brake_t"] is None and s["t_s"] - tr["t_start"] > self.max_turn_sim_s:
            b.set_target_dps(0.0)
            tr.update(brake_t=s["t_s"], phase="brake")
        return False

    def _timing(self) -> dict:
        tr = getattr(self, "_turn", None) or {}
        return dict(turn_start_sim_s=tr.get("t_start"), turn_start_step=tr.get("step_start"),
                    cut_sim_s=tr.get("brake_t") if tr.get("step_cut") is not None else None,
                    cut_step=tr.get("step_cut"), angle_at_cut_deg=tr.get("angle_at_cut"),
                    stop_seen_sim_s=tr.get("stop_seen_t"), stop_seen_step=tr.get("step_stop_seen"),
                    stop_seen_wall=tr.get("stop_seen_wall"), result_wall=time.time())

    def _keep(self, s):
        for k in self.rec:
            self.rec[k].append(float(s[k]))
        for k in self.rec_extra:
            if k in s:
                self.rec_extra[k].append(float("nan") if s[k] is None else s[k])

    def _write_poses(self, run_dir) -> str:
        """Per-physics-step read-back kept for judging (plan section 2, phase 5): <run_dir>/poses.npz."""
        import numpy as np
        out = {k: np.asarray(v, dtype=float) for k, v in self.rec.items()}
        for k, v in self.rec_extra.items():
            if v and len(v) == len(self.rec["t_s"]):
                out[k] = np.asarray(v, dtype=float)
        out["deck_yaw_source"] = np.asarray(str(self.b.deck_yaw_source))
        for k, v in self.marks.items():
            out[k] = np.asarray(np.nan if v is None else float(v))
        p = Path(run_dir) / "poses.npz"
        np.savez_compressed(p, **out)
        return p.name

    def _turntable_measurements(self, t_start, brake_t, stop_seen_t) -> dict:
        t, y, c = self.rec["t_s"], self.rec["deck_yaw_deg"], self.rec["chassis_yaw_deg"]
        m = dict(deck_yaw_source=self.b.deck_yaw_source,
                 turn_angle_deg=tt.turn_angle(t, y), chassis_drift_deg=tt.chassis_drift(y, c),
                 ramp_s=tt.ramp_time(t, y, t_start, self.set_dps), set_dps=self.set_dps,
                 speed=tt.speed_accuracy(t, y, t_start + 2.0, brake_t or t[-1], self.set_dps),
                 samples=len(t))
        w = self.rec_extra["deck_angvel_z_dps"]
        if w and len(w) == len(t):                         # C8 F5: PhysX's own deck speed (information, not judged)
            m["physx_deck_speed"] = tt.physx_speed_summary(t, w, t_start + 2.0, brake_t or t[-1])
        if stop_seen_t is not None:
            m["stop_s"] = tt.stop_time(t, y, stop_seen_t, self.rest_dps)
        elif brake_t is not None:
            m["brake_s"] = tt.stop_time(t, y, brake_t, self.rest_dps)
        return m

    def _judge_settle(self, st) -> dict:
        """CAL-T1: chassis linear speed < T1_lin_mps and angular speed < T1_ang_dps held T1_hold_s, the held interval
        starting within T1_within_s of the FixedJoint being enabled (limits from the approved rules only)."""
        L = self.limits or {}
        keys = ("T1_lin_mps", "T1_ang_dps", "T1_hold_s", "T1_within_s")
        if not self.limits:
            return dict(state="NOT JUDGED", reason="rules not approved")
        if any(k not in L for k in keys):
            return dict(state="NOT JUDGED", reason="CAL-T1 limits missing from the approved rules file")
        if not st.get("t_s") or "lin_mps" not in st or "ang_dps" not in st:
            return dict(state="NOT JUDGED", reason="no settle samples from the backend")
        t_set = tt.settled(st["t_s"], st["lin_mps"], st["ang_dps"], L["T1_lin_mps"], L["T1_ang_dps"], L["T1_hold_s"])
        ok = t_set is not None and t_set - st["t_enable_s"] <= L["T1_within_s"]
        return dict(state="PASS" if ok else "FAIL", measured=dict(settled_from_s=t_set, t_enable_s=st["t_enable_s"]),
                    reason="" if ok else "did not settle")

    def _judge_turntable(self, m) -> dict:
        L = self.limits
        if not L:
            return {k: dict(state="NOT JUDGED", reason="rules not approved") for k in ("CAL-T2", "CAL-T3")}
        try:
            tt.require_physx_deck_yaw(m.get("deck_yaw_source"))
        except ValueError as e:
            return {k: dict(state="NOT JUDGED", reason=str(e), measured=m) for k in ("CAL-T2", "CAL-T3")}

        def st(ok):
            return "PASS" if ok else "FAIL"
        sp = m["speed"]
        return {
            "CAL-T2": dict(state=st(L["T2_min_deg"] <= m["turn_angle_deg"] <= L["T2_max_deg"]
                                    and m["chassis_drift_deg"] <= L["T2_drift_deg"]), measured=m),
            "CAL-T3": dict(state=st(sp.get("windows", 0) > 0 and abs(sp["mean_err_pct"]) <= L["T3_mean_pct"]
                                    and sp["worst_err_pct"] <= L["T3_window_pct"]
                                    and m["ramp_s"] is not None and m["ramp_s"] <= L["T3_ramp_s"]), measured=sp),
        }

    def _judge_sensors(self, fin) -> dict:
        """Phase 6 (offline, no Kit): estimate.run_all on the recording with the per-step read-back; the camera frames
        are thinned (C38) only after the estimator output and all frame checksums are written and verified. A backend
        without a recording (unit tests) gives NOT JUDGED."""
        if not (fin or {}).get("recording"):
            return {"checks": {"sensors": dict(state="NOT JUDGED", reason="no recording (backend without sensors)")}}
        import estimate
        return estimate.run_all(self.f.run_dir, fin, self.limits, self.marks, thin=True, rehearsal=self.rehearsal,
                                p2_apply=self.p2_exclusion)


class IsaacBackend(Backend):
    """The room in Isaac 6.1 through the runtime Session (room_session.RoomSession): turntable driven by the campus'
    Turntable_Joint, OR68 physics entry settled on the deck, then vehicleEnabled = false and the FixedJoint; the rig's
    NVIDIA sensors recorded by the Session; --ultrasonic heads by Agent U's readers."""

    deck_yaw_source = tt.DECK_YAW_SOURCE_PHYSX               # approved read-back fix (round 2, item 2)

    def __init__(self, run_dir: Path, damping: float, rig=None, compat=None, campus_tag: str | None = None,
                 ultrasonic=(), physics_hz: int = 600, spawn_name: str = "hall_turntable", settle_enabled_s: float = 3.0,
                 settle_sample_s: float = 10.0, set_dps: float | None = None, acoustic_blanking: dict | None = None):
        self.run_dir, self.damping, self.hz, self.spawn_name = Path(run_dir), float(damping), physics_hz, spawn_name
        self.rig, self.compat, self.campus_tag = rig, compat, campus_tag
        self.ultrasonic = tuple(ultrasonic)
        self.acoustic_blanking = acoustic_blanking          # {slot: seconds} from Agent U's judged B4 run, or None
        self.settle_enabled_s, self.settle_sample_s, self.set_dps = settle_enabled_s, settle_sample_s, set_dps
        self.s = None
        self._closed = False
        self.inputs = {}

    # ---------------------------------------------------------------- before Kit
    def preflight(self) -> dict:
        """Pure python, before Kit: campus input (tag = pin, >= v0.6.6), pins exact and clean (Pins.check_all), targets
        with the poles, rig through S's validator (radar refused), own leftover Kit refused (others warn, as
        sim/session.py:169-172)."""
        import kit_stage as K
        import room_inputs as RI
        from mybots_runtime import gpu_env
        problems, warnings = [], []
        for key, fn in (("campus", lambda: RI.campus_input(self.compat, self.campus_tag)),
                        ("rig", lambda: RI.load_rig(self.rig, self.compat)),
                        ("targets", lambda: RI.room_targets(self.inputs["rig"]["pins"].environment.checkout))):
            if key == "targets" and "rig" not in self.inputs:
                continue
            try:                                           # every input checked: all problems listed at once
                self.inputs[key] = fn()
            except RI.RoomRefused as e:
                problems.append(str(e))
        try:
            K.pins(check="all", compat=self.compat)
        except K.PinsCheckFailed as e:
            problems.append(str(e))
        snap = gpu_env.snapshot(gpu_env.studio_context())
        own = own_leftover_kit(snap.get("other_isaac_kit_processes") or [])
        if own:
            problems.append("own leftover Kit process(es) from this checkout: "
                            + ", ".join(f"{p['pid']} ({p['own_because']})" for p in own))
        others = [p for p in snap.get("other_isaac_kit_processes") or [] if p["pid"] not in {o["pid"] for o in own}]
        if others or snap.get("warning"):
            w = ("WARNING: other GPU-heavy / Isaac / Kit processes are running (not refused; RTX sensor results depend "
                 "on GPU load): " + ", ".join(str(p["pid"]) for p in others or snap.get("heavy") or []))
            warnings.append(w)
            print(f"[preflight] {w}", flush=True)
        rig = self.inputs.get("rig")
        import room_session as RS
        vel = dict(setting=RS.VELOCITIES_TO_USD_KEY, value=RS.VELOCITIES_TO_USD_VALUE, before=None, after=None,
                   applied="at load, identically in every room run (rehearsal and judged); before / after filled in "
                           "after load", order="user order 2026-12-17")
        return dict(ok=not problems, problems=problems, warnings=warnings, own_leftover_kit=own, gpu=snap,
                    velocities_to_usd=vel,
                    campus=self.inputs.get("campus"),
                    targets=dict(path=self.inputs["targets"]["path"], sha256=self.inputs["targets"]["sha256"],
                                 poles=self.inputs["targets"]["poles"]) if "targets" in self.inputs else None,
                    rig=dict(path=rig["path"], sha256=rig["sha256"], issues=rig["issues"]) if rig else None,
                    ultrasonic=list(self.ultrasonic))

    # ---------------------------------------------------------------- Kit
    def load(self) -> dict:
        import room_session as RS
        from contract import RULES_REVISION, rules_ref
        try:
            self.s = RS.RoomSession.open_room(self.rig, self.run_dir, str(self.compat), self.damping, self.ultrasonic,
                                              physics_hz=self.hz)
        except BaseException as e:
            self.s = getattr(e, "partial_session", None)          # close() then exits Kit with the failure code
            raise
        R = self.s.room
        env, veh = self.s.P.environment, self.s.P.vehicle
        tg = self.inputs.get("targets") or {}
        R["p2_targets"] = p2_target_bindings(getattr(self.s, "stage", None), tg.get("data") or {})      # D5: CAL-P2 report input
        dd = R["content"]["drive"]
        self.calibration_manifest = dict(
            campus=dict(tag=env.tag, commit=env.commit),
            turntable_settings=turntable_settings(self.damping, dd, self.set_dps, self.hz, self.deck_yaw_source),
            vehicle=dict(tag=veh.tag, commit=veh.commit),
            calibration_targets_world=dict(path=tg.get("path"), sha256=tg.get("sha256")),
            rules=dict(revision=RULES_REVISION, **rules_ref()),
            raycast_reportHitPrimPaths={k: v["raycast"]["reportHitPrimPaths"]
                                        for k, v in (R.get("ultrasonic_heads") or {}).items() if "raycast" in v})
        return dict(campus=env.tag, vehicle=veh.tag, content=R["content"], vehicle_setup=R["vehicle_setup"],
                    d21_before_play=R["d21_before_play"], deck_mass=R["deck_mass"], deck_density=R.get("deck_density"),
                    chassis_mass=R["chassis_mass"],
                    # D4 (lead, 2026-12-17): the /physics/updateVelocitiesToUsd value before / after the room set it
                    # (room_session._velocities_to_usd); "no effect on the physics" is NOT CONFIRMED (plan section 13)
                    velocities_to_usd=R.get("velocities_to_usd"),
                    p2_targets=R.get("p2_targets"),
                    ultrasonic_heads=R.get("ultrasonic_heads"), layer_hashes="manifest.json layers")

    def settle(self, stop_requested) -> dict:
        """reset() at the spawn with the vehicle enabled and braked (settle_enabled_s, the suspension settles on the
        deck); then vehicleEnabled = false, FixedJoint frames from the current poses, joint enabled; then
        settle_sample_s of per-physics-step chassis linear (m/s) and angular (deg/s) speed from PhysX for CAL-T1."""
        import kit_stage as K
        import room_session as RS
        import usd_authoring as U
        if stop_requested():
            return dict(ok=False, stopped=True)
        self.s.reset(spawn=self.spawn_name, settle_s=self.settle_enabled_s)
        if stop_requested():
            return dict(ok=False, stopped=True)
        U.set_vehicle_enabled(self.s.stage, self.s.chassis, False)
        U.update_fixed_joint_frames(self.s.stage, RS.JOINT, U.TURNTABLE, self.s.chassis)
        U.enable_joint(self.s.stage, RS.JOINT, True)
        out = dict(ok=True, stopped=False, t_enable_s=self.s._room_n / self.hz, t_s=[], lin_step_mps=[], ang_dps=[],
                   chassis_pos=[], chassis_quat_xyzw=[])
        prev = {}

        def hook(smp):
            if prev:
                p0, q0 = prev["p"], prev["q"]
                out["t_s"].append(smp["t_s"])
                # per-step value kept for information only; the runner's t1_linear_speed computes the CAL-T1 lin_mps
                # over the T1_hold_s window (computation fix after C8, D1: float32 position floor 1.14 mm/s per step)
                out["lin_step_mps"].append(math.dist(p0, smp["chassis_pos"]) * self.hz)
                # computation fix after C8 (F2): relative-quaternion angle, normalised (tt.rotation_angle_deg); the
                # earlier 2 acos(|q0 . q1|) read float32 |q|^2 != 1 as 18-31 deg/s for a resting chassis
                out["ang_dps"].append(float(tt.rotation_angle_deg(q0, smp["chassis_quat_xyzw"])) * self.hz)
                out["chassis_pos"].append(list(smp["chassis_pos"]))
                out["chassis_quat_xyzw"].append(list(smp["chassis_quat_xyzw"]))
            prev.update(p=smp["chassis_pos"], q=smp["chassis_quat_xyzw"])
        self.s._room_hook = hook
        n_end = self.s._room_n + int(self.settle_sample_s * self.hz)
        while self.s._room_n < n_end:
            if stop_requested():
                self.s._room_hook = None
                out.update(ok=False, stopped=True)
                return out
            self.s.step()
            self.s.check_hook()
        self.s._room_hook = None
        return out

    def set_target_dps(self, dps: float) -> None:
        import usd_authoring as U
        U.set_target_velocity(self.s.stage, dps)

    def run_steps(self, on_step) -> None:
        """Control ticks of the Session until on_step (called in the physics-step callback, every step) says done.
        Frame counts per sensor go to on_step's progress through the sample's `frames`."""
        done = [False]

        def hook(smp):
            if not done[0]:
                smp["frames"] = {k: sn.writer.count for k, sn in self.s.sensors.items()}
                done[0] = bool(on_step(smp))
        self.s._room_hook = hook
        try:
            while not done[0]:
                self.s.step()
                self.s.check_hook()
        finally:
            self.s._room_hook = None

    def finalise(self, run_dir: Path) -> dict:
        man = self.s.room_close(self.calibration_manifest)
        R = self.s.room
        tg = self.inputs.get("targets") or {}
        return dict(recording=".", manifest="manifest.json", streams=man.get("streams"),
                    targets_path=tg.get("path"), poles=tg.get("poles"),
                    pole_colliders={k: v["colliders"] for k, v in R["content"].get("poles", {}).items()},
                    session_step_mismatch=(R.get("hook") or {}).get("session_step_mismatch_grid_steps"),
                    acoustic_blanking=self.acoustic_blanking,
                    d21_at_end=R.get("d21_at_end"), drive_damping_at_end=R.get("drive_damping_at_end"),
                    hook=R.get("hook"), ultrasonic=R.get("files"), observe_fallbacks=R.get("observe_fallbacks", 0),
                    room_errors=R.get("errors"), physics_hz=self.hz,
                    p2_targets=R.get("p2_targets"), lidar_objects=R.get("lidar_objects"))

    def close(self, exit_code: int = 0) -> None:
        """Idempotent; safe when load() failed before the session existed. LAST call of the process: Isaac's
        SimulationApp.close() with its default fast_shutdown exits the process inside app.shutdown()
        (/opt/IsaacSim/exts/isaacsim.simulation_app/isaacsim/simulation_app/simulation_app.py:886-1006, config
        default "fast_shutdown": True at :116), so result.json, the estimators and the disk print come before it;
        exit_code is passed on so a failed run does not exit 0."""
        if self._closed:
            return
        self._closed = True
        if self.s is not None and getattr(self.s, "app", None) is not None:
            wd = getattr(self.s, "watchdog", None)                     # Session.close's shutdown budget (600 s), so a
            if wd is not None:                                         # slow Kit close after a failure is not cut at
                try:                                                   # the 60 s step budget (review nit, 2026-12-17)
                    wd.stop()
                except Exception:                                      # noqa: BLE001 - never block the close
                    pass
            self.s.app.close(exit_code=int(exit_code))


def p2_target_bindings(stage, targets: dict) -> dict:
    """D5: {CAL-P2 target name: [non-visual material(s) bound below its prim]} on the run's composed stage
    (estimators/lidar.py p2_targets naming; usd_authoring.nonvisual_bindings_under). Never raises: an error is listed."""
    from estimators import lidar as LE
    import usd_authoring as U
    out = {}
    try:
        for t in LE.p2_targets(targets):
            out[t["name"]] = U.nonvisual_bindings_under(stage, t["prefix"]) if stage is not None else []
    except Exception as e:                                     # noqa: BLE001 - report input only
        out["_error"] = f"{type(e).__name__}: {e}"
    return out


def turntable_settings(damping, drive_read_back: dict, set_dps, physics_hz, deck_yaw_source) -> dict:
    """manifest.json calibration.turntable_settings for S's calibration_record.manifest_block: each {value, source}."""
    return dict(
        drive_damping=dict(value=float(damping), source="D14, user round 1 (1e5 N m s/deg, only with D21); must equal "
                                                        "the campus Turntable_Joint authored value"),
        drive_damping_read_back=dict(value=drive_read_back.get("damping"),
                                     source="composed stage, Turntable_Joint drive:angular:physics:damping"),
        drive_stiffness=dict(value=drive_read_back.get("stiffness"), source="composed stage (pure velocity drive)"),
        set_dps=dict(value=set_dps, source="C11 CAL-T3 set speed, rules revision 8"),
        physics_hz=dict(value=physics_hz, source="Studio default 600 Hz (runtime Session)"),
        deck_yaw_source=dict(value=deck_yaw_source, source="read-back fix APPROVED round 2 item 2"))


def load_limits(path) -> dict | None:
    """The frozen limits file (frozen_limits_rev8.json: {"values": {key: {value, row, text}}}) -> {key: value}; a flat
    {key: value} file is read as is."""
    if not path:
        return None
    d = json.loads(Path(path).read_text())
    if "values" in d:
        return {k: v["value"] for k, v in d["values"].items()}
    return d


def main(argv=None):
    import room_inputs as RI
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--rig", required=True, help="rig file (S's format), validated by S's validator")
    ap.add_argument("--campus-tag", required=True, help="the campus release the run must use (>= v0.6.6)")
    ap.add_argument("--compat", default=str(HERE.parents[2] / "data" / "compatibility.json"),
                    help="pins file that pins --campus-tag (default: the Studio's data/compatibility.json)")
    ap.add_argument("--limits", default=None, help="frozen rules values (frozen_limits_rev8.json); absent: NOT JUDGED")
    ap.add_argument("--set-dps", type=float, default=6.0, help="CAL-T3 set speed (C11, 6 deg/s)")
    ap.add_argument("--damping", type=float, required=True, help="drive damping; must equal the campus value (D14)")
    ap.add_argument("--ultrasonic", default="", help="REFUSED in v0.2.0 (cameras and the lidar only, user decision 2026-12-22). 'raycast': removed; "
                         "'acoustic': internal only (v0.3.0 work)")   # item 14 (writer F2): no file the package lacks
    ap.add_argument("--rehearsal", action="store_true", help="C8: result.json judged false, purpose 'C8 rehearsal'"); _purpose_arg(ap)
    ap.add_argument("--acoustic-blanking", default=None,
                    help="JSON {slot: seconds} from Agent U's judged B4 run (CAL-U2 blanking per head); absent: the "
                         "Acoustic heads are NOT JUDGED and listed with 2.5 ms")
    ap.add_argument("--crash-rule", action="store_true",
                    help="crash rule for C4c, C4a, C5 (user decisions 2026-12-19, plan section 9b): an NVIDIA crash line in "
                         "<run_dir>/kit.log makes the session not judged (result.json crashed true)")
    ap.add_argument("--p2-exclusion", action="store_true",
                    help="apply the CAL-P2 screening to the reference lidar (rules section 20, user 2026-12-22; C4a and "
                         "C4b): decided from matId and objId, written to disk before C24 - C26; an excluded session's "
                         "C24 - C26 are not computed")
    ap.add_argument("--finished-is-session", action="store_true",
                    help="with --crash-rule (C4a; rules section 20.5, user 2026-12-22): a session that finished "
                         "recording is judged also when its Kit log holds an NVIDIA crash line (the lines go to "
                         "result.json crash_lines; the job checks the recording's completeness)")
    ap.add_argument("--no-thin", action="store_true", help="keep every camera frame (C38 thinning not run)")
    ap.add_argument("--max-wall-s", type=float, default=1200.0); _outside_recording_arg(ap)
    ap.add_argument("--expected-disk-gb", type=float, default=0.1)
    a = _check_purpose(ap, ap.parse_args(argv))
    files = RunFiles(a.run_dir)
    marker = rehearsal_marker(a.rehearsal, a.rehearsal_purpose)
    try:
        guards.require_disk(a.expected_disk_gb)
    except SystemExit as e:                                          # exit 4: written as a result first (lead nit)
        files.result("error", None, f"disk refused: below {a.expected_disk_gb} GB expected + the 10 GB floor", **marker)
        raise e
    limits = load_limits(a.limits)
    ultrasonic = RI.ultrasonic_option(a.ultrasonic)

    blanking = json.loads(Path(a.acoustic_blanking).read_text()) if a.acoustic_blanking else None
    backend = IsaacBackend(Path(a.run_dir), a.damping, rig=a.rig, compat=a.compat, campus_tag=a.campus_tag,
                           ultrasonic=ultrasonic, set_dps=a.set_dps, acoustic_blanking=blanking)
    probe = (lambda: nvidia_crash_lines(Path(a.run_dir) / "kit.log")) if a.crash_rule else None
    if a.finished_is_session and not a.crash_rule:
        ap.error("--finished-is-session is a detail of --crash-rule")
    runner = Runner(files, backend, a.set_dps, limits, rehearsal=a.rehearsal, crash_probe=probe, purpose=a.rehearsal_purpose,
                    p2_exclusion=a.p2_exclusion, finished_is_session=a.finished_is_session)

    def on_timeout():                                  # timeout / error results keep the phases reached (C8 F6)
        if not files.result_path.exists():
            runner._result("timeout", None, f"hard wall-time limit {a.max_wall_s:.0f} s")
    with _outside_recording(a, backend, guards.HardTimeLimit(a.max_wall_s, "calibration runner", on_timeout)) as limit:
        try:
            res = runner.run()
        except Exception as e:                                         # noqa: BLE001
            import traceback
            traceback.print_exc()
            if not files.result_path.exists():
                runner._result("error", None, f"{type(e).__name__}: {e}")
            guards.disk_report("end")
            backend.close(exit_code=1)                                  # exits the process when Kit runs
            return 1
    if a.limit_outside_recording:                                     # Q18 / review B-4 (runs started in the app):
        limit.resume()                                                # the work after the result and the close too
    import estimate
    if files.result_path.exists():                                    # S's calibration_record.copy_result + manifest sha
        try:
            print(f"[calibration] result copied, sha256 {estimate.copy_result(a.run_dir)}", flush=True)
        except Exception as e:                                        # noqa: BLE001 - e.g. no manifest (refused early)
            print(f"[calibration] result not copied: {type(e).__name__}: {e}", flush=True)
    post_error = None
    try:                                                              # a failure after result.json exits non-zero
        if res["status"] == "finished" and not a.no_thin:            # (review nit 2026-12-17: it exited 0 via atexit)
            th = estimate.thin_after_result(a.run_dir)               # C38: after result.json, its hash in the log
            print(f"[calibration] thinning: {json.dumps({k: v.get('status') for k, v in th.items()})}", flush=True)
        guards.disk_report("end")
    except Exception as e:                                            # noqa: BLE001
        import traceback
        traceback.print_exc()
        post_error = f"{type(e).__name__}: {e}"
        print(f"[calibration] after the result: {post_error}", flush=True)
    rc = (0 if res["status"] in ("finished", "stopped") else 2) if post_error is None else 1
    print(f"[calibration] {res['status']} {res['verdict']} {res.get('reason', '')}", flush=True)
    backend.close(exit_code=rc)                                         # last: exits the process when Kit runs
    limit.pause()                                                       # reached without Kit only: nothing left armed
    return rc


# ------------------------------------------------------------------------------- rehearsal marker (rules section 20.17)
# Kept after main(): the line numbers of runner.py that rules sections 20.14 and the plan cite stay as written.
def rehearsal_marker(rehearsal: bool, purpose: str | None = None) -> dict:
    """result.json's marker: a rehearsal is never judged (plan section 13 (d)); its purpose is "C8 rehearsal" unless
    --rehearsal-purpose names another (the C4a display-free rehearsal: "display-free rehearsal, not judged")."""
    return dict(judged=False, purpose=purpose or "C8 rehearsal") if rehearsal else dict(judged=True)


def _outside_recording_arg(ap) -> None:
    ap.add_argument("--limit-outside-recording", action="store_true",
                    help="runs started in the app (Q18): the --max-wall-s clock stops during the recording, from the "
                         "end of the room start-up to the end of finalise, where the runtime's watchdog ends a run "
                         "that stops making progress; judged runs and gates do not pass it")


def _outside_recording(a, backend, limit):
    """--limit-outside-recording (Q18, review B-4): the wall limit counts only the steps where a slow run cannot be
    told from a frozen one, together: before the recording (preflight, Isaac start, room start-up, whose stage-load
    beat comes whether or not loading moves on) and after it (estimate, result, C38 thinning, Kit's close). During
    the recording (load() has returned: the Session's watchdog runs; until finalise() has returned: Session.close has
    stopped it) the watchdog ends a run that stops making progress (60 s a step) and one that makes progress is never
    ended because it takes long. Without the option the limit is as before (judged runs, gates, the command line).
    Isaac's close always runs under the limit (round 4, review F1): an error during the recording reached main's
    except branch with the clock still stopped, and IsaacBackend.close stops the watchdog first, so a close that hung
    was never ended; the clock starts again right before every close (no change where it already runs)."""
    if a.limit_outside_recording:
        load, finalise, close = backend.load, backend.finalise, backend.close

        def load_then_pause():
            out = load()
            limit.pause()
            return out

        def finalise_then_resume(run_dir):
            try:
                return finalise(run_dir)
            finally:
                limit.resume()

        def resume_then_close(*args, **kwargs):
            limit.resume()
            return close(*args, **kwargs)
        backend.load, backend.finalise, backend.close = load_then_pause, finalise_then_resume, resume_then_close
    return limit


def _purpose_arg(ap) -> None:
    ap.add_argument("--rehearsal-purpose", default=None,
                    help="with --rehearsal only: the purpose text instead of 'C8 rehearsal' (the C4a display-free "
                         "rehearsal, rules section 20.17: 'display-free rehearsal, not judged'); must say 'not judged'")


def _check_purpose(ap, a):
    if a.rehearsal_purpose is not None and (not a.rehearsal or "not judged" not in a.rehearsal_purpose):
        ap.error("--rehearsal-purpose needs --rehearsal and a text that says 'not judged'")
    return a


if __name__ == "__main__":
    sys.exit(main())
