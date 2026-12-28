"""The redesigned 3D view (docs/ui/UI_REDESIGN_PROTOTYPE.md section 3.5): filled coverage zones, the top view's
distance grid in metres, lidar points coloured by distance with a scale bar, and the view bar (Front / Side / Top /
3D, frame selected, follow selection) with the overlay controls the classic bars had.

Everything here is omni.ui.scene shapes or omni.ui widgets, never USD: no RTX sensor, renderer pass or physics query
can see it (owner requirement 2026-11-22, S/overlay.py). Colours come from ``theme.SCENE`` (scene shapes take colour
arguments) and the widgets use style names only.

Filled translucent zones: ``sc.PolygonMesh`` with one RGBA per FACE VERTEX
(``/opt/IsaacSim/extscache/omni.ui.scene-2.0.4+00c488ae.lx64.r.cp312/omni/ui_scene/_scene.pyi:2229-2270``; the
per-face-vertex count as NVIDIA's own meshes pass it, ``core/zones.polygon_mesh_args``; fix round 2026-12-19). Whether the
zones are hidden behind the car (depth against the RTX picture) is NOT CONFIRMED; they are expected to draw on top,
so the fill alpha stays low (theme ``zone_fill`` 0.16, 0.28 when selected). Which zones are filled: ``core/zones.zone_plan``
(user decision 2026-12-19: the selected zone is filled in the Top view only; the 3D / Front / Side views draw outlines
only, the selected outline emphasised). A selected lidar in the Top view is an outline with range rings, not a fill
(user 2026-12-19; ``draw_range_rings``, ``core/zones.RING_FRACTIONS``).
"""
from __future__ import annotations

import contextlib
import weakref
from typing import Callable, Dict, List, NamedTuple, Optional

import numpy as np
import omni.ui as ui
from omni.ui import scene as sc

from ..core import view3d as V
from ..core import view_clip
from ..core import zones as Z
from ..core.shortcuts import track_field
from . import fit
from . import theme
from . import widgets as W

LABEL_PX = theme.TYPE["caption"][0]
SELECTED_EDGE_PX = 3.0       # the selected zone's outline (the 3D view draws it unfilled: user decision 2026-12-19)
RING_PX = 1.0                # a range ring of the selected lidar (Top view); thinner than its 3 px outline
SCALE_W, SCALE_H = 280, 10                       # UI pass step B: 280 (was 220) px, room for the 18 px tick labels


# ------------------------------------------------------------------------------------------------ 3D (omni.ui.scene)
def _at(p):
    return sc.Transform(transform=sc.Matrix44.get_translation_matrix(*p))


def _curve(points, closed: bool, plane, color: int, thick: float):
    """One edge: `plane` None, the call of before Q2; else its parts in front of the camera's near plane."""
    if plane is None:
        pts = [list(p) for p in points]
        sc.Curve(pts + [pts[0]] if closed else pts, colors=[color], thicknesses=[thick],
                 curve_type=sc.Curve.CurveType.LINEAR)
        return
    for part in view_clip.cut_polyline(points, closed, plane):
        sc.Curve(part, colors=[color], thicknesses=[thick], curve_type=sc.Curve.CurveType.LINEAR)


def _line(a, b, plane, color: int, thick: float):
    """One segment: `plane` None, the call of before Q2; else its part in front of the camera's near plane."""
    seg = (list(a), list(b)) if plane is None else view_clip.cut_segment(a, b, plane)
    if seg is not None:
        sc.Line(seg[0], seg[1], color=color, thickness=thick)


def _sides(points: np.ndarray, plane) -> np.ndarray:
    """view_clip.side for many points (n x 3): the same products, summed in the same order, so the same numbers."""
    return points[:, 0] * plane[0] + points[:, 1] * plane[1] + points[:, 2] * plane[2] + plane[3]


class FlatFaces(NamedTuple):
    """A flat guide's fill, made once per draw_scene (_flat_faces)."""
    args: tuple                  # Z.flat_mesh_args(f, fill)
    faces: list                  # each face's points
    points: np.ndarray           # the faces' points, face after face (n x 3)
    starts: np.ndarray           # where each face starts in points


_FACES: Dict[int, tuple] = {}         # id(flat guide) -> (the flat guide, fill, FlatFaces); emptied by draw_scene


def _flat_faces(f: "Z.Flat", fill: int) -> FlatFaces:
    """The flat guide's fill (Z.flat_mesh_args), made once per draw_scene. Round 3: GuideClip draws a cut flat guide
    again at each camera change, and making its faces again each time took about 2 ms (the lidar's disc)."""
    hit = _FACES.get(id(f))
    if hit is None or hit[0] is not f or hit[1] != fill:
        args = Z.flat_mesh_args(f, fill)
        faces, k = [], 0
        for n in args[2]:
            faces.append([list(args[0][i]) for i in args[3][k:k + n]])
            k += n
        hit = _FACES[id(f)] = (f, fill, FlatFaces(args, faces, np.array([p for face in faces for p in face], dtype=float),
                                                  np.cumsum([0] + [len(face) for face in faces[:-1]])))
    return hit[2]


def _cut_mesh(mesh: FlatFaces, plane):
    """A flat guide's faces cut at the camera's near plane (Q2): a face with points on both sides cut by
    view_clip.cut_polygon, one all in front as it is, one all behind left out (as cut_polygon gives them; round 3: only
    the first kind is computed again)."""
    if not mesh.faces:
        return
    g = _sides(mesh.points, plane)
    faces = []
    for face, lo, hi in zip(mesh.faces, np.minimum.reduceat(g, mesh.starts).tolist(),
                            np.maximum.reduceat(g, mesh.starts).tolist()):
        face = face if lo >= 0 else view_clip.cut_polygon(face, plane) if hi >= 0 else []
        if face:
            faces.append(face)
    pts = [p for face in faces for p in face]
    if pts:
        sc.PolygonMesh(pts, [mesh.args[1][0]] * len(pts), [len(face) for face in faces], list(range(len(pts))))


def draw_flat(z: "Z.Zone", how: str, plane=None):
    """A zone's flat guide (top view, user 2026-12-23 A1-A4): a light fill and its ONE edge; the selected zone with
    the normal fill (``Z.FILL``), any other much fainter (``Z.FAINT``). The fill starts where the rays leave the car's
    footprint (``core/zones.flat_guide``), so it never lies over the car. `plane`: Q2, GuideClip."""
    S = theme.SCENE
    f, t = z.flat, z.color_key
    if f is None:
        return
    fill = S[f"zone_fill_selected.{t}"] if how == Z.FILL else S[f"zone_fill_faint.{t}"]
    edge = S[f"zone_edge.{t}"] if how == Z.FILL else S[f"zone_edge_faint.{t}"]
    if plane is None and _flat_faces(f, fill).faces:        # no face (guide inside the car's outline): Kit crashes on it
        sc.PolygonMesh(*_flat_faces(f, fill).args)          # few convex n-gon faces: no seams (shot 15, core/zones.py)
    elif plane is not None:
        _cut_mesh(_flat_faces(f, fill), plane)
    _curve(f.outline, f.closed, plane, edge, SELECTED_EDGE_PX if how == Z.FILL else 1.0)


def draw_outline(z: "Z.Zone", selected: bool, plane=None):
    """A zone in the 3D / Front / Side views: ONE edge, no fill (user 2026-12-23 A1-A2). A camera: its frustum's far
    edge and the four corner edges. A lidar: its disc edge at mount height (no spokes, no elevation loops). `plane`:
    Q2, GuideClip."""
    S = theme.SCENE
    t = z.color_key
    edge = S[f"zone_edge.{t}"] if selected else S[f"zone_edge_faint.{t}"]
    thick = SELECTED_EDGE_PX if selected else 1.0
    if t == "lidar" and z.flat is not None:
        _curve(z.flat.outline, z.flat.closed, plane, edge, thick)
        return
    for loop in z.loops:
        _curve(loop, True, plane, edge, thick)
    for a, b in z.spokes:
        _line(a, b, plane, edge, thick)


def draw_guide(z: "Z.Zone", how: str, selected: bool, plane=None):
    """One guide of ``core/zones.zone_plan``: the flat guide in the top view, one outline elsewhere."""
    if how in (Z.FILL, Z.FAINT):
        draw_flat(z, how, plane)
    else:
        draw_outline(z, selected, plane)


def guide_points(z: "Z.Zone", how: str) -> list:
    """All points draw_guide joins for the zone (GuideClip: is any of them behind the camera?)."""
    if how in (Z.FILL, Z.FAINT):
        return [] if z.flat is None else list(z.flat.positions) + list(z.flat.outline)
    if z.color_key == "lidar" and z.flat is not None:
        return list(z.flat.outline)
    return [p for loop in z.loops for p in loop] + [p for ab in z.spokes for p in ab]


class GuideClip:
    """Q2 (owner 2026-12-26): the guides cut at the camera's near plane (core/view_clip.cut_plane): nothing behind the
    camera drawn, nothing mirrored. Each guide in its own container; at a camera change (the overlay's camera model)
    only a guide with a point behind the camera, now or at the change before, is drawn again. A guide with no point
    behind: the calls of before. The Top view's grid is cut in place (add_grid). One per draw_scene, kept on the
    overlay (``guide_clip``)."""

    def __init__(self, model=None, overlay=None):
        self.model, self.items, self.key, self.cb = model, [], None, None
        try:
            self.overlay = None if overlay is None else weakref.ref(overlay)
        except TypeError:                                  # a stand-in without weak references (unit tests)
            self.overlay = lambda: overlay
        self._pts, self._starts = [], []
        self.lines, self.marks = [], []                    # the grid's lines and labels (add_grid)

    def add(self, draw: Callable, points):
        """A guide drawn by draw(plane); `points`: all the points it joins."""
        pts = [list(p) for p in points]
        if not pts:
            draw(None)
            return
        box = sc.Transform()
        with box:
            draw(None)
        self._starts.append(len(self._pts))
        self._pts.extend(pts)
        self.items.append((box, draw))

    def add_grid(self, draw: Callable):
        """The Top view's grid, drawn by draw() into a container of its own as before; draw() returns its lines
        [(sc.Line, a, b)] and labels [(container, position)]. Round 3 (the lead's speed check, the Top view orbited low
        over the ground: the guide update took 4.5 ms per camera change; the grid's 122 lines and 24 labels were made
        again each time): at a camera change a line is cut or hidden in place and a label hidden or shown; nothing is
        made or removed."""
        box = sc.Transform()
        with box:
            self.lines, self.marks = draw()
        self.grid_at = [np.array(ps, dtype=float).reshape(-1, 3) for ps in
                        ([a for _l, a, _b in self.lines], [b for _l, _a, b in self.lines], [p for _b, p in self.marks])]
        self.line_ends = [[a, b] for _line, a, b in self.lines]            # the ends each line is drawn with now
        self.line_how = [0] * len(self.lines)                                # 0 whole, 1 hidden (all behind), 2 cut
        self.mark_shown = [True] * len(self.marks)

    def start(self):
        """Cut at the camera as it is now, then again at every camera change."""
        self.points = np.array(self._pts, dtype=float).reshape(-1, 3)
        self.starts = np.array(self._starts, dtype=np.intp)
        self.cut = np.zeros(len(self.items), dtype=bool)
        if self.model is None or not (self.items or self.lines):
            return
        ref = weakref.ref(self)
        self.cb = self.model.add_item_changed_fn(lambda _m, _i: ref() is not None and ref().camera_changed())
        self.update()

    def camera_changed(self):
        """Cut again (update), unless the overlay's guides are no longer this clip's (Bug 91: ViewportOverlay.rebuild
        cleared the scene without draw_scene, in Drive, Recordings, Rig or with the helpers hidden): then close."""
        ov = self.overlay() if self.overlay is not None else None
        if self.overlay is not None and (ov is None or getattr(ov, "guide_clip", None) is not self
                                         or not scene_drawn(ov)):
            self.close()
            return
        self.update()

    def update(self):
        m = self.model
        view, proj = m.get_as_floats(m.get_item("view")), m.get_as_floats(m.get_item("projection"))
        key = (tuple(view), tuple(proj))
        if key == self.key:
            return
        self.key = key
        plane = view_clip.cut_plane(view, proj)
        if self.items:
            if plane is None:
                behind = np.zeros(len(self.items), dtype=bool)
            else:
                behind = np.minimum.reduceat(self.points @ np.array(plane[:3]) + plane[3], self.starts) < 0
            for i in np.flatnonzero(behind | self.cut):
                box, draw = self.items[i]
                box.clear()
                with box:
                    draw(plane if behind[i] else None)
            self.cut = behind
        if self.lines:
            self._cut_grid(plane)

    def _cut_grid(self, plane):
        """The grid (add_grid) at this camera, as _line and draw_grid cut it before (view_clip.cut_segment; its sums
        in numpy, _sides): a line's part in front, hidden while all of it is behind; a label hidden while behind. Only
        an end or a visibility that changes is set."""
        A, B, M = self.grid_at
        ga, gb, gm = (np.zeros(len(P)) if plane is None else _sides(P, plane) for P in (A, B, M))
        fa, fb = ga >= 0, gb >= 0
        how = np.where(fa & fb, 0, np.where(fa | fb, 2, 1))
        mix = np.flatnonzero(how == 2)
        t = (ga[mix] / (ga[mix] - gb[mix]))[:, None]
        cuts = dict(zip(mix.tolist(), (A[mix] + t * (B[mix] - A[mix])).tolist()))      # view_clip._cut, the same sums
        how, fa = how.tolist(), fa.tolist()
        for k, new in enumerate(how):
            old = self.line_how[k]
            if new == old != 2:
                continue
            item, a, b = self.lines[k]
            if new == 1:
                item.visible = False
                continue
            seg = (a, b) if new == 0 else (a, cuts[k]) if fa[k] else (cuts[k], b)
            ends = self.line_ends[k]
            if seg[0] != ends[0]:
                item.start = ends[0] = seg[0]
            if seg[1] != ends[1]:
                item.end = ends[1] = seg[1]
            if old == 1:
                item.visible = True
        self.line_how = how
        for k, shown in enumerate((gm >= 0).tolist()):
            if shown != self.mark_shown[k]:
                self.marks[k][0].visible = self.mark_shown[k] = shown

    def close(self):
        if self.cb is not None:
            self.model.remove_item_changed_fn(self.cb)
            self.cb = None


def draw_zone(z: "Z.Zone", selected: bool, faint: bool = False, outline: bool = False):
    """One zone: translucent fill (unless outline only: no fill of its own, `faint`, or `outline` from
    ``core/zones.zone_plan``), outlines and spokes in the sensor's colour."""
    S = theme.SCENE
    t = z.color_key
    if z.filled and z.tris and not faint and not outline:
        fill = S[f"zone_fill_selected.{t}"] if selected else S[f"zone_fill.{t}"]
        sc.PolygonMesh(*Z.polygon_mesh_args(z, fill))         # one colour per face vertex (core/zones.py)
    edge = S[f"zone_edge.{t}"] if selected or not z.filled else theme.sensor_color(t, 0.55)
    thick = SELECTED_EDGE_PX if selected else 1.0
    for loop in z.loops:
        pts = [list(p) for p in loop]
        sc.Curve(pts + [pts[0]], colors=[edge], thicknesses=[thick], curve_type=sc.Curve.CurveType.LINEAR)
    for a, b in z.spokes:
        sc.Line(list(a), list(b), color=edge, thickness=thick)


def draw_zone_labels(z: "Z.Zone"):
    """The zone's value / honesty labels next to it. A "NOT CONFIRMED" or "UNKNOWN" label is drawn in the warning
    colour (as the chips), the others in the sensor's colour."""
    S = theme.SCENE
    with _at(z.anchor):
        with sc.Transform(look_at=sc.Transform.LookAt.CAMERA):
            with sc.Transform(scale_to=sc.Space.SCREEN):
                for i, text in enumerate(z.labels):
                    warn = "NOT CONFIRMED" in text or "UNKNOWN" in text
                    with sc.Transform(transform=sc.Matrix44.get_translation_matrix(0, -18 * i, 0)):
                        sc.Label(text, size=LABEL_PX, color=S["warning"] if warn else S[f"sensor.{z.color_key}"],
                                 alignment=ui.Alignment.LEFT_BOTTOM)


def draw_range_ring(z: "Z.Zone"):
    """The lidar's profile range_m as a dashed line (top view): a full ring for an all-round lidar, the arc of its
    sector for any other (``core/zones.range_ring_points``; a 190 degree fan gets no ring behind it)."""
    if not z.range_ring:
        return
    col = theme.SCENE["range_ring.lidar"]
    ring = z.range_ring
    for a, b in range_ring_dashes(len(ring), z.range_ring_closed):     # dashed: every other segment
        sc.Line(list(ring[a]), list(ring[b]), color=col, thickness=1.5)
    with _at(ring[0]):
        sc.Label(f"range {z.values['range_m']:g} m (profile)", size=LABEL_PX, color=col, alignment=ui.Alignment.LEFT_BOTTOM)


def range_ring_dashes(n: int, closed: bool):
    """Index pairs of the drawn dashes of a range line of `n` points: every other segment. A closed ring wraps to its
    first point (as before); an open arc never joins its two ends."""
    if closed:
        return [(i, (i + 1) % n) for i in range(0, n, 2)]
    return [(i, i + 1) for i in range(0, n - 1, 2)]


def draw_range_rings(z: "Z.Zone"):
    """The selected lidar's range rings in the Top view (``core/zones.lidar_rings``): thin solid lines in the lidar's
    colour, each labelled with its distance from the sensor in m. No fill."""
    col = theme.SCENE["zone_ring.lidar"]
    for ring in z.range_rings:
        pts = [list(p) for p in ring.points]
        sc.Curve(pts + [pts[0]] if ring.closed else pts, colors=[col], thicknesses=[RING_PX],
                 curve_type=sc.Curve.CurveType.LINEAR)
        with _at(ring.points[0]):
            sc.Label(ring.label, size=LABEL_PX, color=col, alignment=ui.Alignment.LEFT_BOTTOM)


def draw_grid(veh_xyz, veh_yaw):
    """The top view's distance grid on the ground (1 m / 5 m lines, labels in m from base_link). A measuring scale,
    not data. Returns its lines [(sc.Line, a, b)] and labels [(container, position)]: GuideClip.add_grid cuts them in
    place (Q2)."""
    S = theme.SCENE
    lines, labels = V.grid(veh_xyz, veh_yaw)
    drawn, marks = [], []
    for a, b, major in lines:
        a, b = list(a), list(b)
        drawn.append((sc.Line(a, b, color=S["grid_major"] if major else S["grid_minor"], thickness=1.0), a, b))
    for p, text in labels:
        box = _at(p)
        with box:
            # section 3 (user 2026-12-25: "Put a dark backing behind the "5 m" and "10 m" labels in the 3D view, like
            # the one behind the "Field of view guide" line"): the overlay colour, a 4 px margin, facing the camera
            with sc.Transform(look_at=sc.Transform.LookAt.CAMERA), sc.Transform(scale_to=sc.Space.SCREEN):
                sc.Rectangle(fit.font_px(text, LABEL_PX, "Rg") + 2 * theme.SPACE["s1"], LABEL_PX + theme.SPACE["s1"],
                             color=S["grid_label_back"])
            sc.Label(text, size=LABEL_PX, color=S["grid_label"], alignment=ui.Alignment.CENTER)
        marks.append((box, p))
    return drawn, marks


def draw_points(points, dist_m, range_m: Optional[float]):
    """RTX lidar points, coloured by distance from the sensor over 0 .. `range_m` (the current scan's
    ``view3d.scan_scale_m``, its 98th percentile distance, user 2026-12-24; farther points keep the last colour);
    one flat lidar colour when there is no distance."""
    u = V.distance_u(dist_m, range_m) if dist_m is not None else None
    if u is not None and len(u) == len(points):
        cols = V.lut_colors(u, theme.distance_lut())
    else:
        cols = [theme.SCENE["points_flat"]] * len(points)
    sc.Points(points, colors=cols, sizes=[2.5] * len(points))


SCENE_OFF_STEPS = ("Drive", "Recordings", "Rig")         # ViewportOverlay.rebuild draws no 3D helper there


def scene_drawn(overlay) -> bool:
    """Whether ViewportOverlay.rebuild (S/overlay.py) draws the 3D helpers (draw_scene) in the overlay's state now:
    the helpers shown, a step other than Drive, Recordings and Rig."""
    return bool(getattr(overlay, "visible", True)) and overlay.state.step not in SCENE_OFF_STEPS


def draw_scene(overlay):
    """The redesigned 3D helpers (zones, grid, range rings, points); the markers stay with the overlay."""
    from mybots_runtime.sensors.lens import display_model
    old = getattr(overlay, "guide_clip", None)                     # Bug 91: the scene was cleared, its guides too
    if old is not None:
        old.close()
    _FACES.clear()                                                 # the flat guides' faces of the scene before
    st = overlay.state
    sensors = st.coverage_sensors() if st.step == "Coverage" else st.rig.sensors
    zones, missing = Z.zones_for(st, overlay.xyz, overlay.yaw, sensors,
                                 lens_model=lambda s: display_model(s, st.profiles.isaac_version))
    overlay.zones, overlay.zones_missing = zones, missing          # for the settings panel and the Kit tests
    view = overlay.view()
    guides = overlay.guide_clip = GuideClip(getattr(getattr(overlay, "scene_view", None), "model", None), overlay)  # Q2
    if view == "top":
        guides.add_grid(lambda: draw_grid(overlay.xyz, overlay.yaw))
    points_on = overlay.rtx_points is not None
    plan = Z.zone_plan(zones, st.selected_mount, st.step, view)   # user 2026-12-23 A1-A4 (core/zones.zone_plan)
    if points_on:                                                  # A6: the lidar whose real points are shown has no
        shown = (st.rtx_output or {}).get("sensor_id")             # guide (the points are the picture)
        plan = [(z, how) for z, how in plan if not (z.color_key == "lidar" and (z.sensor_id == shown or
                                                                                z.mount == st.selected_mount))]
    overlay.zones_drawn = plan                                     # [(zone, "fill" | "faint" | "outline")] (Kit tests)
    for z, how in plan:
        selected = st.selected_mount is None or z.mount == st.selected_mount
        guides.add(lambda plane, z=z, how=how, sel=selected: draw_guide(z, how, sel, plane), guide_points(z, how))
    guides.start()
    # the label of the guides is an omni.ui label over the 3D view (guide_label), never a scene label next to the
    # zone, which the right panel could cover (A5; shots 35-37, 51-53)
    if points_on:
        # the top of the colour scale: this scan's 98th percentile distance over ALL its points, set once per capture
        # by the extension (the same value goes to the top-down picture); computed here only when it was not set
        if getattr(overlay, "rtx_scan_m", None) is None and overlay.rtx_dist is not None:
            overlay.rtx_scan_m = V.scan_scale_m(overlay.rtx_dist)
        draw_points(overlay.rtx_points, overlay.rtx_dist, getattr(overlay, "rtx_scan_m", None))


def guide_label(overlay):
    """The label of the drawn field-of-view guides (user 2026-12-23, A5), in the 3D view's top-left corner under the
    view bar: always readable, never behind a panel. Nothing is drawn when no guide is."""
    text = Z.guide_text([z for z, _how in (getattr(overlay, "zones_drawn", None) or [])])
    if not text:
        return
    with ui.ZStack(width=0, height=0):
        ui.Rectangle(name="overlay")
        with ui.HStack(height=0):
            ui.Spacer(width=theme.SPACE["s3"])
            with ui.VStack(height=0):
                ui.Spacer(height=theme.SPACE["s1"])
                w = guide_width(text, view_room(overlay))
                if w is None:
                    ui.Label(text, name="label", width=0)
                else:                                    # UI pass (3.7): narrow, the one label wrapped inside the view
                    ui.Label(text, name="label", width=w, word_wrap=True, height=0)
                ui.Spacer(height=theme.SPACE["s1"])
            ui.Spacer(width=theme.SPACE["s3"])


# UI pass (3.7; the lead's 1440x776 pictures of f2d67b7, s1440_3_coverage.png): in a narrow 3D view the guide line ran
# out of the view, and being wider than the view it widened the overlay: the bar's second line was laid out wider (its
# lidar field cut) and the hint at the right of the first line was shortened at its end. Decided at build time from
# the drawn width of the middle (the frame the overlay draws into clips, so its width is the view's), with the fit
# estimates (upper bounds); while that width is not known: as before. ViewportOverlay builds again only when one of
# these choices changes (narrow_key). D33 (the lead's text check of D31): no text is shortened or split into new
# labels: the guide stays one label (wrapped by Kit), the hint goes whole on a line of its own; also for Developer
# mode at 1920, where Kit's narrowed Viewport leaves the 3D view about 400-430 px.
GUIDE_SIDES_PX = 8 + 2 * theme.SPACE["s3"]           # the overlay's 8 px before the guide's box, the box's own sides
GUIDE_STEP_PX = 8                                    # a wrapped guide's width in 8 px steps (fewer rebuilds)
BAR_SIDES_PX = 2 * 8                                 # the overlay's 8 px on both sides of the view bar
FOV_FIELD_PX = 52                                    # view_bar's FOV length fields


def view_room(overlay) -> Optional[float]:
    """The drawn width of the 3D view's middle; None while Kit has not drawn it (and for the unit tests' stubs). Bug 49
    (reopened; writer P2R item 2): where the box scrolls in its own frame (overlay.box_room), that
    width less the frame's scroll bar (Kit lays a scrolling frame's content out at its width less the bar)."""
    w = getattr(getattr(overlay, "frame", None), "computed_width", None)
    if not (isinstance(w, (int, float)) and not isinstance(w, bool) and w > 0):
        return None
    scrolls = isinstance(getattr(overlay, "_box_scroll", None), (int, float))
    return float(w) - (fit.SCROLLBAR_PX if scrolls else 0.0)


def guide_width(text: str, room: Optional[float]) -> Optional[int]:
    """None: the guide label's one line, as before (it fits the view, or the view's width is not known). Else the
    width of the one label, wrapped by Kit (word_wrap): the view's width less the box and 8 px from its right edge, in
    GUIDE_STEP_PX steps. The text stays one string."""
    if not text or room is None or fit.text_px(text, "label") + GUIDE_SIDES_PX <= room:
        return None
    avail = room - GUIDE_SIDES_PX - theme.SPACE["s2"]
    return max(GUIDE_STEP_PX, int(avail // GUIDE_STEP_PX) * GUIDE_STEP_PX)


def line_px(parts: List[float]) -> float:
    """One line of the view bar at its least: its parts and the line's spacing (SPACE s1) between them."""
    return sum(parts) + theme.SPACE["s1"] * max(0, len(parts) - 1)


def row1_parts(hint: str, view_text: str):
    """The first line's three groups as view_bar builds them, each with its spacers: the views (the four views, frame
    selected, the view's name), the check boxes (Follow selection, Minimap) and the hint."""
    S2, C = theme.SPACE["s2"], theme.SIZE["control"]
    views = [S2] + [C] * 5 + [fit.text_px(view_text, "caption")]
    boxes = [S2, W.CHECK_PX, fit.text_px("Follow selection", "caption"), S2, W.CHECK_PX,
             fit.text_px("Minimap", "caption")]
    return views, boxes, [S2, fit.text_px(hint, "caption"), S2]


# Fix round 2026-12-26, A1 (the owner: "Everything must fit in the real window, 1420x686") and Bug 49 (the lead's
# pictures of 1bc8349: views of about 310 px at 1920x1080 200 % and 131 px at 1420x686 175 %, where the joined row of
# the car places made the bar wider than the view and cut its right-hand parts): flow, below. A group wider than the
# bar is broken into its pieces; only a piece wider than the bar on a line of its own has its text shortened, full
# text in the tooltip, a number never. Nothing is shortened in a view 184 px or wider; below 100 px not even one FOV
# field (52 px) with its unit fits.
# D11 (the owner, 2026-12-26: "3D view bar at 1440 wide: at least 8 points of space between the words of neighbouring
# buttons"; message 19: "avoid the extra line. In these two places the gap between the car-place words may be smaller
# than 8 points, but at least 4"): two car places are their segments' own 6 px (fit.CHOICE_PAD_PX) and the gap apart,
# the gap D11_GAP_PX (8 points) or more wherever the lines stay those planned with no gap (A1), else none (6 points).
D11_GAP_PX = 2


class Piece(NamedTuple):
    """A piece of a bar line: its widths (line_px), what a line it starts gets first (`lead`: s2, or 0 for a flexible
    spacer) and a line it ends gets last (`tail`), its text (shortened when too wide alone), `alone` (a line of its
    own), `elided` (Kit shortens the text) and `split` (too wide alone: its first parts on a line above the rest)."""
    key: str
    parts: tuple
    lead: tuple = ()
    tail: tuple = ()
    text: str = ""
    token: str = "caption"
    alone: bool = False
    elided: bool = False
    split: int = 0


def flow(groups, bar: float):
    """(the keys of the pieces that start a line, {key: shortened text}) for `groups` of pieces in `bar` px. A group
    goes whole on the current line when it fits there, else on a new line, as before (row1_layout, row2_layout); one
    that fits no line is broken: its first piece starts a line, each next joins the line before when it fits there."""
    def need(p):
        return line_px(list(p.lead + p.parts + p.tail))
    starts, short, line = [], {}, None
    for group in groups:
        one = len(group) == 1
        whole = group[0] if one else Piece(group[0].key, sum((p.parts for p in group), ()), group[0].lead,
                                           group[-1].tail)
        if any(p.alone for p in group):
            pieces = group
        elif line is not None and line_px(line + list(whole.parts + whole.tail)) <= bar:
            line += list(whole.parts)
            continue
        else:
            pieces = [whole] if one or need(whole) <= bar else group
        for i, p in enumerate(pieces):
            if i and not p.alone and line_px(line + list(p.parts + p.tail)) <= bar:
                line += list(p.parts)
                continue
            halves = [p]
            if p.split and need(p) > bar:
                halves = [p._replace(parts=p.parts[:p.split], tail=(theme.SPACE["s2"],)),
                          Piece(p.key + "_field", p.parts[p.split:], p.lead, p.tail)]
            for q in halves:
                if line is not None:
                    starts.append(q.key)
                over = need(q) - bar
                if over > 0 and q.text and not q.elided:
                    short[q.key] = fit.shorten_text(q.text, fit.text_px(q.text, q.token) - over, q.token) or "..."
                line = list(q.lead + q.parts)
    return tuple(starts), short


def row1_groups(hint: str, view_text: str) -> list:
    """row1_parts in pieces: each view button, frame selected, the view's name; each check box; the hint."""
    S2, C = theme.SPACE["s2"], theme.SIZE["control"]
    views, boxes, tail = row1_parts(hint, view_text)
    return [[Piece("view_1", (S2, C))] + [Piece(k, (C,), (S2,)) for k in ("view_2", "view_3", "view_4", "frame")]
            + [Piece("name", (views[-1],), (S2,), text=view_text)],
            [Piece("follow", tuple(boxes[:3]), text="Follow selection"),
             Piece("minimap", tuple(boxes[3:]), text="Minimap")],
            [Piece("hint", tuple(tail), text=hint, elided=True)]]


ROW1_NAMES = {(): "one", ("hint",): "hint_below", ("follow",): "split", ("follow", "hint"): "split_hint_below"}
ROW2_NAMES = {(): "one", ("fov_camera",): "fov_below", ("places", "fov_camera"): "split"}


def _plan_name(names: dict, plan) -> str:
    starts, short = plan
    return names.get(starts) if starts in names and not short else " ".join(
        ["lines"] + list(starts) + [f"{k}={v!r}" for k, v in sorted(short.items())])


def row1_plan(hint: str, view_text: str, room: Optional[float]):
    """The first line's flow in a view `room` px wide; nothing broken while the width is not known."""
    return ((), {}) if room is None else flow(row1_groups(hint, view_text), room - BAR_SIDES_PX)


def row1_layout(hint: str, view_text: str, room: Optional[float]) -> str:
    """The first line: "one" (as before), "hint_below" (the hint whole on a line of its own under it), "split" (the
    check boxes and the hint on a line under the views) or "split_hint_below" (the views, the check boxes, the hint:
    three lines); narrower, "lines" with the pieces that start a line and the shortened texts (fix round A1)."""
    return _plan_name(ROW1_NAMES, row1_plan(hint, view_text, room))


def row2_parts(gap: float = 0.0):
    """The second line's groups as view_bar builds them: "Car at" (with the line's spacer), the joined row of the car
    places (with the flexible spacer after it) and the FOV words, fields and units (with the line's end spacer).
    `gap`: the gap between the car places (section 3; row2_gap)."""
    from ..core.state import CAR_PLACES
    S2 = theme.SPACE["s2"]
    cap = [fit.text_px(t, "caption") for t in [f"FOV {t}" if t == "camera" else "lidar" for t in ("camera", "lidar")]]
    unit = fit.text_px("m", "caption")
    return ([S2, fit.text_px("Car at", "caption")], [fit.choice_row_px((n for _k, n in CAR_PLACES), gap), 0.0],
            [cap[0], FOV_FIELD_PX, unit, cap[1], FOV_FIELD_PX, unit, S2])


def place_rows(room: Optional[float], gap: float) -> List[List[int]]:
    """The car places (indices into CAR_PLACES) in joined rows: one, as before, when it fits a line; else rows that
    each fit one (A1: at 310 px "Garage bay" and "Route start" on a line, "Calibration turntable" on the next)."""
    from ..core.state import CAR_PLACES
    names = [n for _k, n in CAR_PLACES]
    _car, places, _fov = row2_parts(gap)
    if room is None or line_px([theme.SPACE["s2"]] + places) <= room - BAR_SIDES_PX:
        return [list(range(len(names)))]
    avail = room - BAR_SIDES_PX - theme.SPACE["s2"] - 2 * theme.SPACE["s1"]
    return fit.pack_rows([fit.choice_px(n) for n in names], avail, gap)


def row2_groups(room: float, gap: float) -> list:
    """row2_parts in pieces: "Car at"; the joined rows of place_rows; each FOV length (its word above its field when
    they do not fit a line)."""
    from ..core.state import CAR_PLACES
    S2 = theme.SPACE["s2"]
    car, places, fov = row2_parts(gap)
    words = [f"FOV {t}" if t == "camera" else "lidar" for t in ("camera", "lidar")]      # as view_bar draws them
    rows = place_rows(room, gap)
    if len(rows) == 1:
        joined = [Piece("places", tuple(places), (S2,))]
    else:
        joined = [Piece(f"place_{r[0]}", (fit.choice_row_px([CAR_PLACES[i][1] for i in r], gap),)
                        + ((0.0,) if r is rows[-1] else ()), (S2,), (), CAR_PLACES[r[0]][1] if len(r) == 1 else "",
                        "label", alone=True) for r in rows]
    return [[Piece("car", tuple(car))], joined,
            [Piece("fov_camera", tuple(fov[:3]), (0.0,), (S2,), words[0], split=1),
             Piece("fov_lidar", tuple(fov[3:]), (0.0,), (), words[1], split=1)]]


def row2_plan(room: Optional[float], gap: float = 0.0):
    """The second line's flow with the car places `gap` apart; nothing broken while the width is not known."""
    return ((), {}) if room is None else flow(row2_groups(room, gap), room - BAR_SIDES_PX)


def row2_layout(room: Optional[float], gap: float = 0.0) -> str:
    """The second line: "one" (as before), "fov_below" (the FOV fields on a line of their own, at its right end) or
    "split" (also "Car at" on a line of its own, above the joined row of the car places); narrower, "lines" with the
    pieces that start a line and the shortened texts (fix round A1). Chosen without the gap between the car places
    (`gap` 0), as before section 3: the gap never adds a line (row2_gap)."""
    return _plan_name(ROW2_NAMES, row2_plan(room, gap))


def row2_gap(room: Optional[float]) -> float:
    """The gap between the car places of the second line (section 3, the user 2026-12-25: "More space between the
    words in button groups (Garage bay / Route start / Calibration turntable, ...). Everything must still fit at 1600
    and 1440"): fit.CHOICE_GAP_PX, else s1, else D11_GAP_PX (D11: 8 points between the words), else 0 - the largest
    that keeps the lines (and shortened texts) row2_plan chose without it (the bar gets no extra line over the 3D view
    for it; D11, owner message 19). 8 px at the first-start 1920 and 1600 views; 0 at the 1440 view (661 px: the line
    already needs 644.5 of 645 px) and at 399 px (Developer mode at 1920): 6 points between the words there."""
    if room is None:
        return fit.CHOICE_GAP_PX
    least = row2_plan(room)
    for gap in (fit.CHOICE_GAP_PX, theme.SPACE["s1"], D11_GAP_PX):
        if row2_plan(room, gap) == least:
            return gap
    return 0


def narrow_key(overlay, room: Optional[float]) -> tuple:
    """The narrow-view choices for a view `room` px wide, with the texts of the overlay's last build (the guide's
    zones, view_bar's hint and view name). Section 3: also the car places' gap (row2_gap), so a width that changes
    only the gap builds the bar again too."""
    text = Z.guide_text([z for z, _how in (getattr(overlay, "zones_drawn", None) or [])])
    hint, view_text = getattr(overlay, "bar_hint", None) or (None, "")
    return (guide_width(text, room), None if hint is None else row1_layout(hint, view_text, room), row2_layout(room),
            row2_gap(room))


def sensor_colour(type_or_category: str, alpha: float = 1.0) -> int:
    """The fixed colour of a sensor type (or a mount category) for scene shapes and minimap dots."""
    key = type_or_category if type_or_category in theme.SENSOR_COLOR else "radar"
    return theme.sensor_color(key, alpha)


# ------------------------------------------------------------------------------------------------ 2D (omni.ui)
TICK_LAST_W = 112.0                                  # the "<top> m or more" tick label ("1000 m or more" at 18 px)


def fitted_scale_text(scan_m: float, rng: Optional[dict]) -> str:
    """The legend line under the scan-fitted ramp (user 2026-12-24): the scale is fitted to this scan, and the
    profile range is named separately."""
    text = (f"Colours fitted to this scan: {V.SCALE_PERCENTILE:g} % of its points are within {scan_m:g} m; "
            f"the last colour means {scan_m:g} m or more.")
    prof = (rng or {}).get("range_m")
    if prof is not None:
        text += f" Profile range: {prof:g} m ({rng.get('profile', '?')})."
    return text


class ScaleBar:
    """The lidar distance scale: the ramp (numpy texture in a ByteImageProvider; gradients in omni.ui are NOT
    CONFIRMED, design doc section 11). With a scan-fitted top (view3d.scan_scale_m): ticks 0, the middle and
    "<top> m or more"; else ticks at 0 / 25 / 50 / 75 / 100 % of the profile range_m, in m. The ramp, the 3D points
    and the top-down picture all take their colours from theme.distance_rgb."""

    def __init__(self):
        self.provider = ui.ByteImageProvider()
        img = V.ramp_image(SCALE_W, SCALE_H, theme.distance_rgb)
        self.provider.set_bytes_data(img.flatten().tolist(), [SCALE_W, SCALE_H])

    def build(self, rng: Optional[dict], scan_m: Optional[float] = None, dev: bool = False):
        """`dev`: Developer mode (brand pass part B, S41: the profile file and key in the tooltips)."""
        with ui.ZStack(width=SCALE_W + 2 * theme.SPACE["s3"], height=0):
            ui.Rectangle(name="overlay")
            with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
                ui.Spacer(height=theme.SPACE["s2"])
                with ui.HStack(height=0):
                    ui.Spacer(width=theme.SPACE["s3"])
                    ui.Label("Real RTX output: lidar points by distance", name="label", width=0)
                if scan_m is not None:
                    with ui.HStack(height=SCALE_H):
                        ui.Spacer(width=theme.SPACE["s3"])
                        ui.ImageWithProvider(self.provider, width=SCALE_W, height=SCALE_H,
                                             tooltip=f"0 m .. {scan_m:g} m, this scan's {V.SCALE_PERCENTILE:g}th percentile "
                                                     "distance rounded up; farther points have the last colour")
                    with ui.HStack(height=theme.SIZE["icon"]):
                        ui.Spacer(width=theme.SPACE["s3"])
                        with ui.ZStack(width=SCALE_W):
                            for f, text in V.scale_ticks_fitted(scan_m):
                                last = f >= 1.0                 # "<top> m or more": wider, right-aligned at the end
                                w = TICK_LAST_W if last else 56.0
                                x = SCALE_W - w if last else max(0.0, min(SCALE_W - w, f * SCALE_W - w / 2))
                                with ui.Placer(offset_x=x, offset_y=0):
                                    ui.Label(text, name="number" if f > 0 else "caption", width=w,
                                             alignment=ui.Alignment.RIGHT if last else ui.Alignment.CENTER)
                    with ui.HStack(height=0):
                        ui.Spacer(width=theme.SPACE["s3"])
                        ui.Label(fitted_scale_text(scan_m, rng), name="muted", width=SCALE_W, word_wrap=True,
                                 tooltip=(rng or {}).get("source", "") if dev else "")
                elif not rng or rng.get("range_m") is None:
                    with ui.HStack(height=0):
                        ui.Spacer(width=theme.SPACE["s3"])
                        # S40 (brand pass part B): was "Range UNKNOWN (no range_m in the profile): points not ..."
                        with ui.HStack(width=SCALE_W, height=0):      # UI pass D (3.6): a signed line, not a yellow paragraph
                            W.signed("Range UNKNOWN (the profile gives no range): points are not coloured by distance",
                                     "warning", always=True)
                else:
                    with ui.HStack(height=SCALE_H):
                        ui.Spacer(width=theme.SPACE["s3"])
                        ui.ImageWithProvider(self.provider, width=SCALE_W, height=SCALE_H,
                                             tooltip=(f"0 m .. range_m from {rng.get('source', '?')}"
                                                      if dev
                                                      else "0 m to the profile's range"))                  # S41
                    with ui.HStack(height=theme.SIZE["icon"]):
                        ui.Spacer(width=theme.SPACE["s3"])
                        ticks = V.scale_ticks(rng["range_m"])
                        with ui.ZStack(width=SCALE_W):
                            for f, text in ticks:
                                with ui.Placer(offset_x=max(0.0, min(SCALE_W - 44.0, f * SCALE_W - 22.0)), offset_y=0):
                                    ui.Label(text, name="number" if f > 0 else "caption", width=44,
                                             alignment=ui.Alignment.CENTER)
                    with ui.HStack(height=0):
                        ui.Spacer(width=theme.SPACE["s3"])
                        ui.Label(f"0 .. {rng['range_m']:g} m = profile range_m ({rng.get('profile', '?')})" if dev else
                                 f"0 to {rng['range_m']:g} m = the profile's range ({rng.get('profile', '?')})",   # S41
                                 name="muted", width=SCALE_W, word_wrap=True,
                                 tooltip=rng.get("source", "") if dev else "")
                ui.Spacer(height=theme.SPACE["s2"])


def _new_line(line, starts, key, lead=None, tail=None):
    """view_bar: where the plan starts a line at piece `key`, the line ends (with `tail` px) and a new one begins
    with `lead` (a width; "flex": a flexible spacer; None: the piece's own)."""
    if key not in starts:
        return
    if tail:
        ui.Spacer(width=tail)
    line.close()
    line.enter_context(ui.HStack(height=theme.SIZE["control"], spacing=theme.SPACE["s1"]))
    if lead == "flex":
        ui.Spacer()
    elif lead is not None:
        ui.Spacer(width=lead)


def view_bar(overlay, controls: Dict[str, object]):
    """Row 1: the four views (selected state), frame selected, follow selection, Minimap, and the screen hint at the
    right. Row 2: the car places at the left and the FOV display lengths (exact entry, m) at the right (UI pass step
    D, 3.8). The classic control names are kept (``overlay.controls``: minimap, range_camera, range_lidar) for
    tests/studio/test_click_all_mounts.py. In a narrow view the lines break where row1_plan / row2_plan say (fix
    round A1); a shortened text has its full text in the tooltip."""
    st = overlay.state
    hooks = overlay.view_hooks or {}
    view = overlay.view()
    S2, C = theme.SPACE["s2"], theme.SIZE["control"]
    room = view_room(overlay)                         # UI pass (3.7): the narrow-view choices (None: as before)
    with ui.ZStack(height=0):
        ui.Rectangle(name="overlay")
        with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
            ui.Spacer(height=theme.SPACE["s1"])
            # UI pass step D (3.8): the hint at the right end of the first line
            hint = {"Sensors": "Click a mount", "Coverage": "3D coverage of the sensors in scope"}.get(
                st.step, f"{st.vehicle.name} in the garage - orbit / zoom")
            overlay.bar_hint = (hint, V.VIEW_TEXT.get(view, view))
            starts, short = row1_plan(hint, V.VIEW_TEXT.get(view, view), room)
            with contextlib.ExitStack() as line:     # UI pass (3.7, D33; fix round A1): narrow, broken into lines
                line.enter_context(ui.HStack(height=C, spacing=theme.SPACE["s1"]))
                ui.Spacer(width=S2)
                for i, v in enumerate(V.VIEWS, 1):
                    _new_line(line, starts, f"view_{i}", S2)
                    b = controls[f"view_{v}"] = ui.Button(
                        "", name=f"icon_{V.VIEW_ICON[v]}", width=C, height=C,
                        tooltip=f"{V.VIEW_TEXT[v]} view (Alt+{i}). Any key or mouse button stops a camera move.",
                        clicked_fn=lambda _v=v: hooks.get("set_view", lambda *_: None)(_v))
                    b.selected = v == view
                _new_line(line, starts, "frame", S2)
                controls["frame_selected"] = ui.Button(
                    "", name="icon_view_frame_selected", width=C, height=C,
                    tooltip="Frame the selected mount (F); with no mount selected, the car",
                    clicked_fn=lambda: hooks.get("frame_selected", lambda: None)())
                _new_line(line, starts, "name", S2)
                if "name" in short:                          # A1: a shortened text, its full text on hover
                    ui.Label(short["name"], name="caption", width=0, tooltip=V.VIEW_TEXT.get(view, view))
                else:
                    ui.Label(V.VIEW_TEXT.get(view, view), name="caption", width=0)
                _new_line(line, starts, "follow")            # the check boxes on a line under the views
                ui.Spacer(width=S2)
                cb = controls["follow"] = W.checkbox(tooltip="Move the camera to a mount when it is selected")
                cb.model.set_value(bool(overlay.follow()))
                cb.model.add_value_changed_fn(lambda m: hooks.get("set_follow", lambda *_: None)(m.get_value_as_bool()))
                if "follow" in short:
                    ui.Label(short["follow"], name="caption", width=0, tooltip="Follow selection")
                else:
                    ui.Label("Follow selection", name="caption", width=0)
                _new_line(line, starts, "minimap")
                ui.Spacer(width=S2)
                cb = controls["minimap"] = W.checkbox()
                cb.model.set_value(st.minimap)
                cb.model.add_value_changed_fn(lambda m: st.set_minimap(m.get_value_as_bool()))
                if "minimap" in short:
                    ui.Label(short["minimap"], name="caption", width=0, tooltip="Minimap")
                else:
                    ui.Label("Minimap", name="caption", width=0)
                _new_line(line, starts, "hint")              # the hint at the right end of its own line
                ui.Spacer(width=S2)
                # A1: Kit shortens the hint when even its own line is too short; the full text on hover
                ui.Label(hint, alignment=ui.Alignment.RIGHT_CENTER, tooltip=hint, name="muted", elided_text=True)
                ui.Spacer(width=S2)
            gap = row2_gap(room)
            starts, short = row2_plan(room, gap)
            with contextlib.ExitStack() as line:     # UI pass (3.7, D33; fix round A1): narrow, broken into lines
                line.enter_context(ui.HStack(height=C, spacing=theme.SPACE["s1"]))
                from ..core.state import CAR_PLACES
                ui.Spacer(width=S2)
                ui.Label("Car at", name="caption", width=0)        # UI pass step D (3.8): at the line's left
                rows = place_rows(room, gap)
                for r in rows:                               # one joined row, or rows each on a line of their own
                    _new_line(line, starts, "places" if len(rows) == 1 else f"place_{r[0]}", S2)
                    with W.choice_row(height=C - 4, gap=row2_gap(room)):   # UI pass C (3.6): one joined row
                        for key, name in (CAR_PLACES[i] for i in r):
                            text = short.get(f"place_{r[0]}", name)          # A1: shortened, whole on hover
                            with ui.VStack(width=0):
                                b = ui.Button(text, name="choice", width=0,
                                              **({} if text == name else {"tooltip": name}),
                                              clicked_fn=lambda k=key: st.set_car_place(k))
                                b.checked = st.car_place == key
                                W.choice_line(b)
                ui.Spacer()                                  # UI pass step D (3.8): the FOV fields at the right
                _new_line(line, starts, "fov_camera", "flex")    # the FOV fields on a line of their own
                tip = "How far the field of view is drawn, in metres. Display only: the sensor's real range does not change"
                for t in ("camera", "lidar"):
                    if t == "lidar":
                        _new_line(line, starts, "fov_lidar", "flex", S2)
                    if f"fov_{t}" in short:
                        word = f"FOV {t}" if t == "camera" else "lidar"
                        ui.Label(short[f"fov_{t}"], name="caption", width=0, tooltip=f"{word}: {tip}")
                    else:
                        ui.Label(f"FOV {t}" if t == "camera" else "lidar", name="caption", width=0, tooltip=tip)
                    _new_line(line, starts, f"fov_{t}_field", "flex", S2)     # the word above its field
                    f = controls[f"range_{t}"] = ui.FloatField(name="number", width=52, height=C - 4, tooltip=tip)
                    track_field(f, f"overlay:range_{t}")
                    f.model.set_value(st.fov_range[t])
                    f.model.add_end_edit_fn(lambda m, _t=t: st.set_fov_range(_t, m.get_value_as_float()))
                    ui.Label("m", name="unit", width=0)
                ui.Spacer(width=S2)
            ui.Spacer(height=theme.SPACE["s1"])
