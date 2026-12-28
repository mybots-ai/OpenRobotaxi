"""The redesign's versions of the 3D-view widgets that S/overlay.py still drew with classic inline colours and 11-12 px
text (review finding, 2026-12-17): the RTX camera inset, the minimap and the
Coverage side-view panel, plus the side-view chart's labels (``coverage_view.SideView``, also the bottom panel's
Side view tab). Same content, same controls (``overlay.controls`` names kept for the Kit tests), same honesty texts;
only the look comes from the theme: widgets by style name, omni.ui.scene shapes by ``theme.SCENE`` /
``theme.sensor_color`` (scene shapes take colour arguments, not styles). Text is at least 13 px (theme ``TYPE``).

The classic UI (no user can open it since 2026-12-23; unused code until v0.3.0) keeps S/overlay.py's own drawing.
"""
from __future__ import annotations

import math

import omni.ui as ui
from omni.ui import scene as sc

from ..core import fov as F
from . import theme

SIDE_TEXT = "Side view - vertical coverage and near-field ground blind zone"
SIDE_NOTE = "ground blind = bumper to the first ground point any sensor in scope sees, on the centre line"


def _key(type_or_category: str) -> str:
    """A theme sensor key (the sensor type, else the mount category; unknown -> radar's neutral colour)."""
    return type_or_category if type_or_category in theme.SENSOR_COLOR else "radar"


def _mount_key(state, mount_id: str, category: str) -> str:
    s = state.sensor_on(mount_id) if mount_id else None
    return _key(s.type if s is not None else category)


# ------------------------------------------------------------------------------------------------ 2D (omni.ui)
def rtx_inset(overlay):
    """The RTX camera frame over the 3D view (when the bottom panel's Live view tab does not show it)."""
    st = overlay.state
    with ui.HStack(height=0):
        ui.Spacer(width=theme.SPACE["s2"])
        with ui.ZStack(width=0, height=0):
            ui.Rectangle(name="overlay")
            with ui.VStack(width=0, height=0):
                with ui.HStack(height=theme.SIZE["row"]):
                    ui.Spacer(width=theme.SPACE["s2"])
                    ui.Label(f"RTX output: {st.rtx_output.get('sensor_id')} (real RTX camera frame)" if st.rtx_output else "",
                             name="sensor_camera", width=0)
                    ui.Spacer(width=theme.SPACE["s2"])
                h, w = overlay.inset_rgb.shape[:2]
                ui.ImageWithProvider(overlay.inset_provider, width=min(480, w), height=int(min(480, w) * h / w))


def minimap(overlay, w, h):
    """Optional top-down minimap (omni.ui shapes; not USD): the car outline and its mounts in the sensor-type
    colours (dim when the mount is empty), the selected one ringed."""
    st = overlay.state
    k = min(w / 4.4, (h - 20) / 7.0)
    cx, cy = w / 2, (h + 14) / 2

    def P(x, y):                                       # vehicle frame -> minimap px (x forward = up)
        return cx - y * k, cy - x * k
    with ui.ZStack(width=w, height=h):
        ui.Rectangle(name="minimap")
        with ui.Placer(offset_x=theme.SPACE["s2"], offset_y=theme.SPACE["s1"]):
            # C5 (user 2026-12-23, shot 54): without a height the label filled the box and sat mid-left, cut by the car
            ui.Label("minimap (top-down)", name="muted", height=0, width=0)
        from mybots_runtime.coverage import footprint
        x0, x1, y0, y1 = footprint(st.vehicle.geometry)
        a, b = P(x1, y1), P(x0, y0)
        with ui.Placer(offset_x=a[0], offset_y=a[1]):
            ui.Rectangle(name="minimap_car", width=b[0] - a[0], height=b[1] - a[1])
        used = {s.mount for s in st.rig.sensors}
        for mid, m in st.vehicle.mounts.items():
            px, py = P(*m.translation_m[:2])
            r = 4 if mid in used else 3
            key = _mount_key(st, mid, m.category)
            suffix = "_selected" if mid == st.selected_mount else ("" if mid in used else "_dim")
            with ui.Placer(offset_x=px - r, offset_y=py - r):
                ui.Circle(name=f"sensor_{key}{suffix}", width=2 * r, height=2 * r)


def side_view_widgets(sv):
    """``coverage_view.SideView.widgets`` with theme names (the bottom panel's Side view tab and the Coverage side-view
    panel): the title, the ground-blind note and the chart (numpy image in the sensor-type colours)."""
    import numpy as np
    from ..core import sideview
    fovs, cm = sv.model.get()
    with ui.VStack(spacing=theme.SPACE["s1"]):
        ui.Label(SIDE_TEXT, name="label", height=0)
        ui.Label(SIDE_NOTE, name="muted", height=0, word_wrap=True)
        if cm is None:
            ui.Label("No sensors in scope.", name="muted", height=0)
            return
        rgb, sv.blind = sideview.render(fovs, cm, size=(900, 250), colors=sv.colors,
                                        planes=getattr(sv.model, "planes", None),
                                        label_px=sideview.LABEL_PX)       # fix round: the 9 px floor
        h, w = rgb.shape[:2]
        rgba = np.concatenate([rgb, np.full((h, w, 1), 255, np.uint8)], axis=-1)
        sv.provider.set_bytes_data(rgba.flatten().tolist(), [w, h])
        ui.ImageWithProvider(sv.provider, fill_policy=ui.IwpFillPolicy.IWP_PRESERVE_ASPECT_FIT)


def side_view_panel(overlay):
    """The Coverage side view over the bottom of the 3D view (S/overlay.py ``_side_view_panel``): collapsible (header
    only) and resizable (drag the grip, or smaller / larger). Only this frame changes size - never the viewport."""
    st = overlay.state
    C = theme.SIZE["control"]
    H = C if st.side_view_collapsed else st.side_view_h
    overlay._sv_frame = ui.Frame(height=ui.Pixel(H))
    with overlay._sv_frame:
        with ui.ZStack():
            ui.Rectangle(name="overlay")
            with ui.VStack():
                # UI pass step D (3.1 e): the height and its hint are the grip's tooltip, under its old tooltip (was a
                # label beside smaller / larger). Built with the panel, so it shows the height a drag or smaller /
                # larger set (each calls state.set_side_view; the overlay is then built again); never per frame
                grip = ui.Rectangle(style_type_name_override="Splitter", height=theme.SIZE["splitter"],
                                    tooltip="drag to resize the side view" + (
                                        "" if st.side_view_collapsed else "\n" + f"{st.side_view_h} px - drag the grip to resize"))
                if not st.side_view_collapsed:
                    drag = {}

                    def press(x, y, b, m):
                        drag.update(y0=y, h0=st.side_view_h, h=st.side_view_h)

                    def move(x, y, m, *_):
                        if "y0" in drag:
                            from ..core.state import SIDE_VIEW_H_MAX, SIDE_VIEW_H_MIN
                            drag["h"] = max(SIDE_VIEW_H_MIN, min(SIDE_VIEW_H_MAX, drag["h0"] - (y - drag["y0"])))
                            overlay._sv_frame.height = ui.Pixel(drag["h"])      # live, no rebuild while dragging

                    def release(x, y, b, m):
                        if "y0" in drag:
                            h = drag["h"]
                            drag.clear()
                            st.set_side_view(height=h)
                    grip.set_mouse_pressed_fn(press)
                    grip.set_mouse_moved_fn(move)
                    grip.set_mouse_released_fn(release)
                with ui.HStack(height=C, spacing=theme.SPACE["s2"]):
                    ui.Spacer(width=theme.SPACE["s2"])
                    # UI pass step D (3.1 b): a drawn triangle in place of the typed "- " (the button's own image, left
                    # of its words: down = open, as a frame header's); collapsed, the right triangle in place of the
                    # typed "+ " (not in 3.1 b's list: needs the user's OK, its own commit)
                    overlay.controls["side_view"] = ui.Button(
                        "Side view", name="ghost", width=0, height=C - 4,
                        image_url=theme.icon("tool_disclosure_right" if st.side_view_collapsed else "tool_disclosure_down"),
                        image_width=theme.SIZE["icon_small"], spacing=theme.SPACE["s1"],
                        clicked_fn=lambda: st.set_side_view(collapsed=not st.side_view_collapsed))
                    if not st.side_view_collapsed:
                        overlay.controls["smaller"] = ui.Button("smaller", name="secondary", width=0, height=C - 4,
                                                                clicked_fn=lambda: st.set_side_view(height=st.side_view_h - 60))
                        overlay.controls["larger"] = ui.Button("larger", name="secondary", width=0, height=C - 4,
                                                               clicked_fn=lambda: st.set_side_view(height=st.side_view_h + 60))
                if not st.side_view_collapsed:
                    with ui.HStack():
                        ui.Spacer(width=theme.SPACE["s2"])
                        overlay.side_view.widgets()
                        ui.Spacer(width=theme.SPACE["s2"])
