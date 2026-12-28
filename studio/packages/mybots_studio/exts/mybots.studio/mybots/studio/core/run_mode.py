"""How the Studio behaves while the runtime runs (pure; owner decisions 2026-11-23).

Design: the Studio becomes a run monitor at 10 Hz. Its main loop is rate-limited to 10 Hz and its viewport stops
rendering; depending on the variant it keeps the garage stage loaded (fast return) or closes it.

No silent fallbacks: every step that does not happen as planned is listed in `fallbacks`, shown in the run monitor
and handed to the runtime (MYBOTS_STUDIO_CONTEXT), which records the context in the manifest and the run summary.
"""
from __future__ import annotations

import json
from typing import List, Optional

MONITOR_HZ = 10
PREVIEW_DISPLAY_HZ = 30
VARIANTS = {
    # viewport "on": never paused by toggling updates (re-allocation leak); it renders at the 10 Hz loop rate
    "garage_10hz": dict(stage="kept", viewport="on", loop_hz=MONITOR_HZ,
                        text="garage stays loaded, viewport at the 10 Hz loop rate"),
    # Preview drive (separate process, no sensor data): the Studio shows the streamed chase camera at 30 Hz
    # stage closed: the Studio viewport would otherwise render the garage at 30 Hz behind the stream (runtime RTF 0.60
    # instead of 0.81 standalone, 2026-11-23)
    "preview_30hz": dict(stage="closed", viewport="on", loop_hz=PREVIEW_DISPLAY_HZ,
                         text="Studio stage closed, Studio loop at 30 Hz to show the Preview stream"),
    "closed_10hz": dict(stage="closed", viewport="on", loop_hz=MONITOR_HZ,
                        text="Studio stage closed, Studio loop at 10 Hz"),
}
DEFAULT_VARIANT = "garage_10hz"   # owner rule 2026-11-23: as clean as closed_10hz in 3+3 runs, back to the garage in 0.01 s vs 1.5-1.8 s
FORCEABLE = ("stage_close", "loop_rate")     # MYBOTS_STUDIO_FORCE_FALLBACK (tests)
ENV = "MYBOTS_STUDIO_CONTEXT"


# Studio GPU memory (measured 2026-11-23): every (re)allocation of the viewport's RTX render target - re-enabling viewport
# updates, un-hiding the window, or resizing it while it renders - leaves ~150 MiB that is never freed (inside RTX; Kit
# 110 / Isaac Sim 6.1). Above this growth since start the Studio asks the user to restart it.
MEMORY_NOTICE_GROWTH_MIB = 2048


def memory_notice(start_mib, now_mib, growth_mib: int = MEMORY_NOTICE_GROWTH_MIB) -> Optional[str]:
    if start_mib is None or now_mib is None or now_mib - start_mib < growth_mib:
        return None
    # brand pass B2 (SH20, user 2026-12-24): the app's name, the unit after both numbers; the same numbers
    return (f"GPU memory used by OpenRobotaxi: {now_mib / 1024:.1f} GiB (+{(now_mib - start_mib) / 1024:.1f} GiB since "
            f"start). Restart OpenRobotaxi to free it.")


def variant_of(env: dict) -> str:
    v = env.get("MYBOTS_STUDIO_RUN_VARIANT") or DEFAULT_VARIANT
    if v not in VARIANTS:
        raise ValueError(f"unknown run variant {v!r} (one of {sorted(VARIANTS)})")
    return v


def forced(env: dict) -> set:
    f = {x.strip() for x in (env.get("MYBOTS_STUDIO_FORCE_FALLBACK") or "").split(",") if x.strip()}
    bad = f - set(FORCEABLE)
    if bad:
        raise ValueError(f"unknown forced fallback(s) {sorted(bad)} (one of {FORCEABLE})")
    return f


def fallback(step: str, reason: str, used: str) -> dict:
    return dict(step=step, reason=str(reason)[:300], used=used)


def context(variant: str, studio_pid: int, stage: str, viewport: str, loop_hz: Optional[int],
            fallbacks: List[dict]) -> dict:
    """The mode actually used. stage: kept | closed; viewport: off | on; loop_hz: the rate limit read back from the
    settings (None = unthrottled)."""
    plan = VARIANTS[variant]
    return dict(studio_pid=studio_pid, variant=variant, planned={k: plan[k] for k in ("stage", "viewport", "loop_hz")},
                stage=stage, viewport=viewport, loop_hz=loop_hz, fallbacks=list(fallbacks),
                as_planned=not fallbacks and (stage, viewport, loop_hz) == (plan["stage"], plan["viewport"], plan["loop_hz"]))


def to_env(ctx: dict) -> str:
    return json.dumps(ctx, sort_keys=True)


# brand pass B2 (D10, user 2026-12-24): what a failed preparation step means, in plain words (the step key and the raw
# reason are shown in Developer mode)
FALLBACK_TEXT = {
    "release": "OpenRobotaxi could not prepare its 3D view for the run (the garage stays loaded); the run may be slower",
    "loop_rate": "the app's frame rate could not be limited",
    "display_lighting_off": "the display light could not be switched off (state unknown)",
    "stage_close": "the garage scene could not be closed (it stays loaded)",
}


def _plan_text(ctx: dict) -> str:
    hz = ctx.get("loop_hz")
    if ctx.get("variant") == "preview_30hz" and ctx.get("as_planned"):
        return (f"OpenRobotaxi's own 3D view updates {hz} times a second to show the chase camera; the garage is closed "
                f"during the drive.")
    if ctx.get("as_planned"):
        tail = "; the garage is closed during the run." if ctx.get("stage") == "closed" else "."
        return f"OpenRobotaxi's own 3D view updates {hz} times a second during the run, to leave the GPU to the simulation" + tail
    if not hz:
        return "OpenRobotaxi could not limit its own frame rate; the run may be slower."
    return (f"OpenRobotaxi's own 3D view during the run (not as planned): {hz} updates a second, the garage "
            f"{'closed' if ctx.get('stage') == 'closed' else 'loaded'}, its view {ctx.get('viewport')}.")


def monitor_lines(ctx: Optional[dict], dev: bool = False) -> List[tuple]:
    """(text, colour) lines for the run monitor. Brand pass B2 (D9-D11, user 2026-12-24): plain words in the normal
    view, same colours; Developer mode adds the raw mode (stage / viewport / loop, the step key and its reason)."""
    if not ctx:
        out = [("OpenRobotaxi's run mode for this run is unknown.", "err")]
        return out + ([("(no launch context)", "dim")] if dev else [])
    # last fixes 2026-12-25 (B row 5, D9): the "as planned" line (the 3D view's update rate) in Developer mode only;
    # every line about a step that did not happen as planned (e.g. "could not limit its own frame rate") stays
    out = [(_plan_text(ctx), "ok" if ctx.get("as_planned") else "warn")] if (dev or not ctx.get("as_planned")) else []
    if dev:
        out.append((f"App during the run: stage {ctx['stage']}, viewport {ctx['viewport']}, loop "
                    f"{str(ctx['loop_hz']) + ' Hz' if ctx.get('loop_hz') else 'unthrottled'} ({ctx.get('variant')})", "dim"))
    for f in ctx.get("fallbacks", []):
        out.append((f"Not as planned: {FALLBACK_TEXT.get(f.get('step'), 'a preparation step failed')}", "err"))
        if dev:
            out.append((f"FALLBACK ({f['step']}): {f['used']} - {f['reason']}", "dim"))
    return out


# One run at a time, in both directions (review 2026-12-17: Drive's Start did not check a calibration run). The two
# controllers share one Studio (release / restore hooks, the loop-rate slot `_prev_rate`), so neither may start while
# the other is active or while the Studio is still returning to the garage after a run (extension `_run_busy`).
DRIVE_ACTIVE = ("releasing", "starting", "running")                  # drive_view.py states before finished / failed
CAL_ACTIVE = ("releasing", "starting", "running", "stopping")        # calibration_core.CalibrationMonitor + releasing


def busy_run(run: Optional[dict], cal_run: Optional[dict], restoring: bool = False) -> Optional[str]:
    """What blocks a new Drive or calibration start ("a Drive run", "a calibration run", the garage return), else None."""
    if (run or {}).get("state") in DRIVE_ACTIVE:
        return "a Drive run"
    if (cal_run or {}).get("state") in CAL_ACTIVE:
        return "a calibration run"
    if restoring:
        return "the garage return after a run"
    return None


# brand pass B2 (D3-D5, user 2026-12-24): the refusal in plain words (busy_run's keys are unchanged)
BUSY_TEXT = {
    "a Drive run": "a drive is already running. Only one run at a time: wait for it to end or press Stop.",
    "a calibration run": "a calibration run is already running. Only one run at a time.",
    "the garage return after a run": "OpenRobotaxi is still reloading the garage after the last run. Try again in a moment.",
}


def busy_refusal(busy: str) -> str:
    """The visible refusal text (same words on both screens)."""
    return BUSY_TEXT.get(busy, f"{busy} is active: one run at a time")


def start_block(run: Optional[dict], cal_run: Optional[dict], restoring: bool = False,
                outside: Optional[str] = None) -> Optional[str]:
    """The visible refusal of a new Drive or calibration start, else None: this Studio's own run or garage return first
    (busy_run), then a run outside this Studio (core/active_runs.start_check: an earlier Studio's run that is still
    alive, a judged run, or a failed process check), user-approved guard 2026-12-22."""
    busy = busy_run(run, cal_run, restoring)
    return busy_refusal(busy) if busy else outside
