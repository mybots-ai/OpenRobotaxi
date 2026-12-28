"""Recordings (M5_SCREENS.md screen 8): run list (PASS / FAIL / PREVIEW ...), the selected run's checks and inputs,
camera and lidar streams scrubbed together on recorded timestamps with anomaly markers (collapsed / skipped / thinned
scans; an ultrasonic stream of an old or internal recording is not played: it is left out with a visible note, user
decision 2026-12-22),
Re-run with same inputs, the manifest, and Delete: first to the workspace trash (restorable), then - a separate step
with its own confirmation - permanently."""
from __future__ import annotations

from pathlib import Path

import numpy as np
import omni.ui as ui

from .core import active_runs as AR
from .core import recordings_core as R
from .core import run_words as RW
from .core.paths import repo_root


def fmt_t(ns) -> str:
    """Scrub / stamp time, e.g. '4.1 s'."""
    return f"{ns / 1e9:.1f} s"


def workspace():
    return repo_root() / "workspace"


def vehicle_label(st, tag):
    """'OpenRobotaxi OR68 (v0.2.0)' for a pinned vehicle, else the recorded tag as it is."""
    name = dict((st.pins_info or {}).get("vehicles", [])).get(tag)
    if not name:                                             # an old vehicle (private copy installed): its own name, never another vehicle's
        from mybots_runtime.pins import Pins
        from .extension import COMPAT
        if Pins.installed(tag, COMPAT):
            from mybots_runtime import pins as P
            name = next((v.get("display_name") for v in P.legacy_vehicles() if v.get("tag") == tag), None)
    return f"{name} ({tag})" if name else str(tag)


def vehicle_missing(m) -> bool:
    """The recording names a vehicle that is not on this computer: everything recorded is shown, but no car."""
    from mybots_runtime.pins import Pins
    from .extension import COMPAT
    return bool(m.get("pins")) and not Pins.installed((m["pins"].get("vehicle") or {}).get("tag"), COMPAT)


class RecordingsView:
    def __init__(self, state, run_controller):
        self.state, self.run = state, run_controller
        self._providers = {}                                 # one image provider per stream (proposal section 8)
        self.strip_provider = ui.ByteImageProvider()
        self._tl_cache = {}
        self._list_cache = None
        self._shown = {}

    # ------------------------------------------------------------------ data
    def runs(self, refresh=False):
        if refresh or self._list_cache is None:
            self._list_cache = R.list_runs(workspace() / "runs")
        return self._list_cache

    def timeline(self, path):
        """The run's timeline, read again when its status changes (B2, user 2026-12-23: a timeline read while the run
        was still being written was kept after it finished, and the player said "no sensor data was produced")."""
        key = (path, R.run_status(Path(path)))
        if key not in self._tl_cache:
            for k in [k for k in self._tl_cache if k[0] == path]:
                self._tl_cache.pop(k)
            self._tl_cache[key] = R.timeline(path)
        return self._tl_cache[key]

    def selected(self):
        sel = self.state.rec.get("selected")
        runs = self.runs()
        if sel is None and runs:
            self.state.rec["selected"] = sel = runs[0]["path"]
        return next((r for r in runs if r["path"] == sel), None)

    # ------------------------------------------------------------------ left: run list
    def build_list(self):
        from .ui import recordings_screen
        return recordings_screen.run_list(self, workspace)

    # ------------------------------------------------------------------ center: player (over the viewport)
    def build_player(self):
        from .ui import recordings_screen
        return recordings_screen.player(self, fmt_t)

    def _provider(self, sid):
        if sid not in self._providers:
            self._providers[sid] = ui.ByteImageProvider()
        return self._providers[sid]

    @staticmethod
    def _set_image(prov, rgb):
        prov.set_bytes_data(np.concatenate([rgb, np.full(rgb.shape[:2] + (1,), 255, np.uint8)], -1).flatten().tolist(),
                            [rgb.shape[1], rgb.shape[0]])

    # ------------------------------------------------------------------ right: details
    def build_details(self):
        from .ui import recordings_screen
        return recordings_screen.details(self, vehicle_label, vehicle_missing)

    # ------------------------------------------------------------------ actions
    def copy(self, what, text):
        """Copy the folder path or the CLI command to the system clipboard."""
        try:
            import omni.kit.clipboard as cb
            cb.copy(text)
        except Exception:                                   # noqa: BLE001
            import omni.appwindow
            omni.appwindow.get_default_app_window().set_clipboard(text)
        self.state.set_rec(copied=what)
    # Guard (user-approved 2026-12-22): a recording that is still being written is never moved, deleted or re-run.
    # Checked when the confirmation opens and again at the final click (core/active_runs.recording_check).
    ACTIONS = dict(trash="trash", permanent="delete", rerun="rerun")       # confirm kind -> active_runs.ACTIONS

    def _refused(self, kind, path):
        return AR.recording_check(path, self.ACTIONS[kind], repo=str(repo_root()))

    def _ask(self, c):
        self.state.set_rec(confirm=dict(c, refused=self._refused(c["kind"], c["path"])))

    def _trash(self, path):
        refused = self._refused("trash", path)
        if refused:
            self.state.set_rec(confirm=dict(self.state.rec.get("confirm") or dict(kind="trash", path=path), refused=refused))
            return
        R.move_to_trash(path, workspace())
        for k in [k for k in self._tl_cache if k[0] == path]:
            self._tl_cache.pop(k)
        self.state.rec["selected"] = None
        self.state.set_rec(confirm=None)

    def _permanent(self, path):
        refused = self._refused("permanent", path)
        if refused:
            self.state.set_rec(confirm=dict(self.state.rec.get("confirm") or dict(kind="permanent", path=path), refused=refused))
            return
        R.delete_permanently(path, workspace())
        self.state.set_rec(confirm=None)

    def _restore(self, path):
        try:
            dst = R.restore_from_trash(path, workspace())
        except (OSError, ValueError) as e:                  # P5: e.g. a recording with that name exists again
            import carb
            why = f"a recording named {Path(str(e)).name} exists again in workspace/runs" if isinstance(e, FileExistsError) else str(e)
            # review nit: FileExistsError / ValueError are raised before anything moves (recordings_core.restore_from_trash);
            # any other error can come from the move itself, so it is not said that nothing moved
            moved = ("Nothing was moved." if isinstance(e, (FileExistsError, ValueError)) else
                     "It may have been moved in part: check the Trash and the recordings list.")
            msg = f"Not restored: {Path(path).name}: {why}. {moved}"   # review nit: "Nothing was moved" only when true
            carb.log_error(f"[mybots.studio] {msg}")
            self.state.set_rec(restore_error=msg)
            return
        self.state.set_rec(show_trash=False, restore_error=None)
        self.state.select_recording(str(dst))

    def _rerun(self, ra, path):
        st = self.state
        self.run.forget_result()                            # the earlier run's summary is never shown under this click
        if ra.get("missing"):
            st.set_rec(confirm=None)
            st.set_run(dict(state="failed", rerun_of=path,
                            error=RW.rerun_missing_text(ra["missing"]), restored=dict(reloaded=False)))
            return
        refused = self._refused("rerun", path)              # its writer is still alive (or the check failed)
        if refused:
            st.set_rec(confirm=None)
            st.set_run(dict(state="failed", rerun_of=path, refused=refused, error="not re-run: " + refused,
                            restored=dict(reloaded=False)))
            return
        st.set_step("Drive")
        self.run.start(dict(rig=ra["rig"], route=ra["route"], time_of_day=ra["time_of_day"], mode=ra["mode"],
                            driver=ra["driver"] if ra["mode"] == "preview" else "route", rerun_of=path))
