"""Viewport helpers: mount markers (clickable), fields of view, RTX-output points, minimap, inset image.

Owner requirement 2026-11-22: every helper must be invisible to RTX sensors and to physics. They are therefore drawn
ONLY with omni.ui.scene (a SceneView attached to the viewport) and omni.ui widgets (a frame over the viewport): none
of them is a USD prim, so no RTX sensor, renderer pass or physics query can see them. Verified by
tests/studio/test_helpers_invisible.py (RTX lidar scan + camera frame with helpers shown vs hidden).
"""
from __future__ import annotations

import contextlib

import omni.ui as ui
from omni.ui import scene as sc

from .core import fov as F
from .core import view_clip as VC

# Developer mode: Kit's viewport tool bar lies over the top of the 3D view. The 3D view's own bar and the middle pages
# (Drive, Recordings, Rig: Bug 26) start below it; in normal mode nothing changes.
DEV_TOOLBAR_SPACE = 40
BOX_GAP = 6                                           # the space between the view bar and the guide label


def _num(v):
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) else None


def box_room(overlay):
    """Bug 49 (reopened; writer P2R item 2, 2026-12-27): since Bug 60 the 3D view's middle clips what it holds at its
    bottom (ui/layout.py), and in small windows at large UI scales and in Developer mode the box - the view bar
    (the views, Follow selection, Minimap, the hint, Car at, the guide lengths FOV camera / lidar, which nothing
    else sets) and the guide label under it - was taller than the middle: its lower part was cut and nothing
    scrolled. The height the box gets in a scrolling frame of its own, the middle's height less the space above the
    box, where the box as Kit laid it out last is taller than that; None where it fits, where it is not laid out
    yet or where there is no room at all: built as before. In its scrolling frame the box is planned for the view
    less the frame's scroll bar (view_controls.view_room); the height it needed at the full width is kept per view
    width (_box_need), so a box that fits there again is built as before."""
    rows = getattr(overlay, "_box_rows", None) or []
    hs = [_num(getattr(r, "computed_height", None)) for r in rows]
    fh, fw = (_num(getattr(overlay.frame, a, None)) for a in ("computed_height", "computed_width"))
    now = getattr(overlay, "_box_scroll", None)
    if not rows or None in hs or fh is None or fw is None or fw <= 0:
        return now                                          # not laid out (yet): as built
    need = sum(hs) + BOX_GAP * (len(hs) - 1)
    known = overlay.__dict__.setdefault("_box_need", {})
    if now is None:
        known[round(fw)] = need
    else:
        need = known.get(round(fw), need)
    room = fh - (DEV_TOOLBAR_SPACE if getattr(overlay.state, "developer", False) else 4)
    return float(int(room)) if room >= 1 and need > room + 0.5 else None


class ViewportOverlay:
    def __init__(self, state, veh_xyz, veh_yaw, viewport_window, view=None, follow=None):
        self.state, self.xyz, self.yaw = state, veh_xyz, veh_yaw
        self.win = viewport_window
        self.api = viewport_window.viewport_api
        self.visible = True                                # ui/view_controls.py: zones, top-view grid, points, view bar
        self.view = view or (lambda: "3d")                 # () -> "front" | "side" | "top" | "3d" (the last chosen view)
        self.follow = follow or (lambda: False)            # () -> bool: the camera follows the selection
        self.view_hooks = {}                               # set_view(v), frame_selected(), set_follow(on) (the extension)
        self.zones, self.zones_missing = [], []            # the zones drawn last, and the sensors without one
        self.zones_drawn = []                              # [(zone, "fill" | "outline" | "rings")] as core/zones.zone_plan drew them
        self.scale_bar = None
        self.rtx_points = None                             # world points of the RTX output (shown on request)
        self.rtx_dist = None                               # their distances from the sensor, m (same order)
        self.rtx_range = None                              # {"range_m", "source", "profile"} of the shown lidar, or None
        self.rtx_scan_m = None                             # top of the distance colours: the scan's 98th percentile, m
        self.inset_rgb = None
        self.scene_frame = viewport_window.get_frame("mybots.studio.scene")
        with self.scene_frame:
            self.scene_view = sc.SceneView()                 # must live in a viewport frame to be drawn
        self._view_sub = self.api.subscribe_to_view_change(self._sync_camera)   # not add_scene_view: that shares the picture's near plane
        self.frame = viewport_window.get_frame("mybots.studio.overlay")
        self.inset_elsewhere = None                         # () -> bool: the camera frame is shown elsewhere (bottom panel)
        self.inset_provider = ui.ByteImageProvider()
        self.last_build_s = None
        self.rebuild()

    def destroy(self):
        self._view_sub = None
        self.scene_view.destroy()
        self.scene_frame.clear()
        self.frame.clear()

    def _sync_camera(self, api):
        """The viewport's camera, but always with the normal near plane: the near cut (core/view_clip.py) must not remove the markers nearest to the camera."""
        m, flat = self.scene_view.model, lambda M: [M[i][j] for i in range(4) for j in range(4)]
        m.set_floats(m.get_item("view"), flat(api.view))
        m.set_floats(m.get_item("projection"), VC.overlay_projection(flat(api.projection)))
        m._item_changed(None)

    def set_frame(self, frame):
        """Draw the 2D widgets into another frame (the free middle of the Studio panel layout, ui/layout.py)."""
        if frame is self.frame:
            return
        self.frame.clear()
        self.frame = frame
        if hasattr(frame, "set_computed_content_size_changed_fn"):
            frame.set_computed_content_size_changed_fn(self._view_resized)   # UI pass (3.7)
        self._frame_widgets()

    def _view_resized(self):
        """UI pass (3.7): the middle's drawn width changed. The view bar's and the guide label's narrow-view choices are
        made at build time (ui/view_controls.narrow_key); build again, one frame later and once, only when one of them
        changes (never per frame)."""
        if getattr(self, "_narrow_key", None) is None or getattr(self, "_narrow_pending", False):
            return
        from .ui import view_controls as VC
        room, now = box_room(self), getattr(self, "_box_scroll", None)
        if VC.narrow_key(self, VC.view_room(self)) == self._narrow_key and (room is None) == (now is None):
            if room is not None and room != now and getattr(self, "_box_frame", None) is not None:
                self._box_frame.height = ui.Pixel(room)      # Bug 49: the box's room follows the view's height
                self._box_scroll = room
            return
        self._narrow_pending = True

        def run():
            self._narrow_pending = False
            self._frame_widgets()
        from .views import defer
        defer(run)

    def set_visible(self, on: bool):
        """All helpers on/off (used by the helper-invisibility test and by 'hide helpers')."""
        self.visible = bool(on)
        self.rebuild()

    # ------------------------------------------------------------------ 3D helpers (omni.ui.scene)
    def rebuild(self):
        import time
        t0 = time.perf_counter()
        self.scene_view.scene.clear()
        with self.scene_view.scene:
            if self.visible and self.state.step not in ("Drive", "Recordings", "Rig"):
                from .ui import view_controls as VC
                VC.draw_scene(self)                         # zones, top-view grid, points by distance
                self._markers()
        self._frame_widgets()
        self.last_build_s = time.perf_counter() - t0

    def _col(self, mount_id, category, alpha=1.0):
        """A mount's colour: the theme's fixed colour of the sensor type on it (the mount category when empty), the same
        colour as the mount table and the charts."""
        from .ui import view_controls as VC
        s = self.state.sensor_on(mount_id) if mount_id else None
        return VC.sensor_colour(s.type if s is not None else category, alpha)

    def _markers(self):
        from .views import defer
        st = self.state
        used = {s.mount for s in st.rig.sensors}
        from .ui import theme
        sel_col, warn_col = theme.SCENE["selected"], theme.SCENE["blind"]   # warn_col: the blind triangle (theme.BLIND_COLOR)
        for mid, m in st.vehicle.selectable.items():
            p = F.mount_world(m, self.xyz, self.yaw)
            with sc.Transform(transform=sc.Matrix44.get_translation_matrix(*p)):
                with sc.Transform(look_at=sc.Transform.LookAt.CAMERA):
                    with sc.Transform(scale_to=sc.Space.SCREEN):
                        if mid == st.selected_mount:
                            sc.Arc(13, color=sel_col, wireframe=True, thickness=3, tesselation=24)
                        sc.Arc(7 if mid in used else 6, color=self._col(mid, m.category, 1.0 if mid in used else 0.85), wireframe=mid not in used,
                               thickness=2, tesselation=16)
                        # the click area: a nearly invisible disc, because a ring reacts only on its line. The selection deletes this marker,
                        # which must not happen inside its own click (crash), so it is done one frame later.
                        sc.Arc(8, color=self._col(mid, m.category, 0.02), tesselation=16, gesture=sc.ClickGesture(lambda *_a, _m=mid: defer(lambda: st.select(_m))))
                        if st.is_blind(mid):
                            with sc.Transform(transform=sc.Matrix44.get_translation_matrix(9, 9, 0)):
                                sc.PolygonMesh([[-5, 0, 0], [5, 0, 0], [0, 8, 0]], [warn_col] * 3, [3], [0, 1, 2])

    # ------------------------------------------------------------------ 2D (omni.ui over the viewport)
    def _middle_page(self, build):
        """A middle page drawn over the 3D view (Drive overlay, Recordings player, Rig centre). Bug 26: in Developer
        mode Kit's viewport tool bar covered its title; there the page starts DEV_TOOLBAR_SPACE lower, as the 3D view's
        bar does. In normal mode it is built straight into the frame, as before."""
        with self.frame:
            if getattr(self.state, "developer", False):
                with ui.VStack():
                    ui.Spacer(height=DEV_TOOLBAR_SPACE)
                    build()
            else:
                build()

    def _frame_widgets(self):
        from .core.shortcuts import FOCUS
        FOCUS.clear("overlay:")                              # keyboard shortcuts: this view's fields are rebuilt
        st = self.state
        room = box_room(self)                                # Bug 49 (reopened): from the box built last
        self.frame.clear()
        self.controls = {}                                   # name -> widget, for tests/studio/test_click_all_mounts.py
        self._narrow_key = None                              # UI pass (3.7): set below when the view bar is built
        self._box_rows, self._box_scroll, self._box_frame = [], None, None
        if st.step == "Drive" and getattr(self, "drive_view", None) is not None:
            self._middle_page(self.drive_view.build_overlay)
            return
        if st.step == "Recordings" and getattr(self, "recordings_view", None) is not None:
            self._middle_page(self.recordings_view.build_player)
            return
        if st.step == "Rig" and getattr(self, "rig_view", None) is not None:
            self._middle_page(self.rig_view.build_center)
            return
        with self.frame:
            with ui.ZStack():
                ui.Spacer()
                with ui.VStack():
                    ui.Spacer(height=DEV_TOOLBAR_SPACE if st.developer else 4)  # below the Isaac viewport toolbar (developer mode)
                    from .ui import overlay_widgets as OW
                    from .ui import view_controls as VC
                    # Bug 49 (reopened; writer P2R item 2): the box scrolls in the room under its top space where it
                    # is taller than that (box_room); elsewhere it is built as before
                    self._box_scroll = room
                    with contextlib.ExitStack() as box:
                        if room is not None:
                            self._box_frame = ui.ScrollingFrame(
                                height=ui.Pixel(room),
                                horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF,
                                vertical_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED)
                            box.enter_context(self._box_frame)
                            box.enter_context(ui.VStack(height=0))
                        self._box_rows.append(ui.HStack(height=0))
                        with self._box_rows[-1]:
                            ui.Spacer(width=8)
                            VC.view_bar(self, self.controls)       # theme names; the same control names
                            ui.Spacer(width=8)
                        if self.visible:
                            ui.Spacer(height=BOX_GAP)
                            self._box_rows.append(ui.HStack(height=0))
                            with self._box_rows[-1]:
                                ui.Spacer(width=8)
                                VC.guide_label(self)               # A5: the guides' label, never behind a panel
                                ui.Spacer()
                    for row in self._box_rows:                 # Bug 49: a box laid out taller or shorter decides again
                        row.set_computed_content_size_changed_fn(self._view_resized)
                    # Bug 49 (reopened; writer P2R item 2, 2026-12-27): what is drawn under the box (the scale bar,
                    # the RTX inset, the side view, the minimap) is laid out in a frame that clips sideways, so a part
                    # of it wider than the 3D view (the side view's heading, about 410 px) no longer widens the stack
                    # and with it the box: its right end (the hint, the lidar's guide length) was cut at the view's
                    # edge (Coverage at 200 % in the 1600 and 1420 windows). Each part keeps the width it had.
                    with ui.Frame(horizontal_clipping=True), ui.VStack():
                        if self.rtx_points is not None and self.visible:
                            if self.scale_bar is None:
                                self.scale_bar = VC.ScaleBar()
                            ui.Spacer(height=6)
                            with ui.HStack(height=0):
                                ui.Spacer(width=8)
                                self.scale_bar.build(self.rtx_range, getattr(self, "rtx_scan_m", None),
                                                     bool(getattr(self.state, "developer", False)))
                                ui.Spacer()
                        if self.inset_rgb is not None and self.visible and not (self.inset_elsewhere and self.inset_elsewhere()):
                            OW.rtx_inset(self)                  # theme names
                        ui.Spacer()
                        if st.step == "Coverage" and st.side_view and getattr(self, "side_view", None) is not None:
                            OW.side_view_panel(self)            # theme names
                        if st.minimap and self.visible:
                            with ui.HStack(height=250):
                                ui.Spacer()
                                OW.minimap(self, 190, 240)      # theme names
                                ui.Spacer(width=8)
                            ui.Spacer(height=8)
        from .ui import view_controls as VC                 # UI pass (3.7): the narrow-view choices of this build
        self._narrow_key = VC.narrow_key(self, VC.view_room(self))

    def move_vehicle(self, xyz, yaw):
        self.xyz, self.yaw = xyz, yaw
        self.rtx_points = self.rtx_dist = self.rtx_range = self.rtx_scan_m = None
        self.rebuild()

    def set_inset(self, rgb):
        self.inset_rgb = rgb
        if rgb is not None:
            import numpy as np
            h, w = rgb.shape[:2]
            rgba = np.concatenate([rgb[..., :3], np.full((h, w, 1), 255, np.uint8)], axis=-1)
            self.inset_provider.set_bytes_data(rgba.flatten().tolist(), [w, h])
        self.rebuild()
