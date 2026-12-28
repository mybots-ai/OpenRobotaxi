"""Coverage step (M5_SCREENS.md screen 3, owner review 2026-11-22): 3D coverage in the viewport (overlay.py), a side
view with the near-field ground blind zones (side-view window), zone x sector numbers, coverage warnings, and the
live view of one sensor at the car's position, started only on request."""
from __future__ import annotations

import omni.ui as ui

from mybots_runtime import coverage as cov

from .core import fov
from .views import defer


class CoverageModel:
    """Coverage map of the sensors in scope, recomputed only when the rig or the scope changes (cached by key)."""

    def __init__(self, state):
        self.state = state
        self._key = None
        self.cm = self.fovs = None
        self.planes = {}                                    # camera id -> core/fov.plane_windows (the side view)

    def get(self):
        st = self.state
        sensors = [s for s in st.coverage_sensors() if s.type in ("camera", "lidar")]            # v0.2.0: no coverage zones for radar or ultrasonic (user decision 2026-12-22)
        key = (st.rig.sha256(), st.coverage_scope, st.selected_mount if st.coverage_scope == "selected" else None)
        if key != self._key:
            # NVIDIA pinhole-path cameras: the vertical FOV the runtime renders, not the profile table's vfov_deg
            # (core/fov.coverage_fov_as_rendered; user 2026-12-17: draw what the camera actually renders)
            self.fovs = [fov.coverage_fov_as_rendered(cov.sensor_fov(s, st.vehicle.mounts[s.mount], st.profile_of(s)), s,
                                                      st.profile_of(s), st.profiles.isaac_version)
                         for s in sensors if st.profile_of(s)]
            # Part 2 view check 2026-12-25: each camera's cells limited to its rendered picture (core/fov.coverage_map;
            # the runtime's box map, opened for a lens camera, then masked; the runtime itself is not changed)
            self.cm = fov.coverage_map(st, sensors, self.fovs, half_size_m=15.0, res_m=0.1) if self.fovs else None
            self.planes = fov.camera_planes(st, sensors)
            self._key = key
        return self.fovs, self.cm


class SideView:
    """The coverage side view (ui/overlay_widgets.side_view_widgets): over the 3D view on the Coverage screen, and in
    the bottom panel's Side view tab."""

    def __init__(self, window, state, model):
        from .ui import theme
        self.win, self.state, self.model = window, state, model
        self.provider = ui.ByteImageProvider()
        self.blind = {}
        # the chart in the theme's sensor-type colours (set here since the classic UI was removed, audit item 17,
        # 2026-12-27: before, the extension set them after building the views)
        self.colors = {t: theme.color_tuple(theme.SENSOR_COLOR[t])[:3] for t in theme.SENSOR_TYPES}
        state.subscribe(lambda e: defer(self.build) if e.kind in ("rig", "display", "step", "selection") else None)
        self.build()

    def build(self):
        if self.win is None:                                # drawn by the viewport overlay or the bottom panel
            return
        self.win.frame.clear()
        if self.state.step != "Coverage":
            return
        with self.win.frame:
            self.widgets()

    def widgets(self):
        from .ui.overlay_widgets import side_view_widgets
        return side_view_widgets(self)


class CoveragePanel:
    """Built inside the Inspector window in the Coverage step (ui/coverage_screen.py)."""

    def __init__(self, state, model, side, live):
        self.state, self.model, self.side, self.live = state, model, side, live
        self.live_provider = ui.ByteImageProvider()

    def build(self):
        from .ui import coverage_screen
        return coverage_screen.panel(self, defer)

    def _live(self):
        from .ui import coverage_screen                     # the start call stays here: the one live-view start site
        return coverage_screen.live(self, defer, lambda: self.live.start(self.choice))
