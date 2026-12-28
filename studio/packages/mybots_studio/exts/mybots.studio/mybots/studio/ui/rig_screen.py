"""The Rig screen in the theme (user request 2026-12-21: restyle the remaining screens; UI only).

Same content and the same actions as the classic ``S/rig_view.py`` builders, word for word; only the look changes
(style names from ``ui/theme.py``). ``v`` is the ``rig_view.RigView``: its state, ``save_as_name``, ``message`` and
its methods ``_save`` / ``_save_as`` / ``_rebuild`` are used as they are.

| classic builder | here |
|---|---|
| ``RigView.build`` (right panel) | ``panel`` |
| ``RigView._validation`` / ``_simulation`` / ``_buttons`` | ``validation`` / ``simulation`` / ``buttons`` |
| ``RigView.build_center`` + ``_table`` (over the 3D view) | ``center`` + ``table`` |
"""
from __future__ import annotations

from pathlib import Path

import omni.ui as ui

from mybots_runtime.rig import sensor_types
from mybots_runtime.sensors.lens import SUBSTITUTE, lens_of

from ..core.catalogue import sensor_label
from ..core.paths import repo_root
from ..core import ui_shell as SH
from ..core import rig_words as RGW                     # brand pass part B (R1-R10): plain words; Developer mode as before
from ..core.plain_words import issue_text, lidar_params_text, shown_level
from . import fit
from . import theme
from . import widgets as W

FOCUS_KEY = "rig_view:"


def _sensor_key(sensor_type: str) -> str:
    """The theme's sensor key of a rig sensor type or mount category (the table's dot is in the colour of the sensor's
    mount category, as the classic table; anything unknown: the neutral information colour)."""
    return sensor_type if sensor_type in theme.SENSOR_COLOR else "radar"


# ------------------------------------------------------------------------------------------------ right panel
def panel(v):
    W.FOCUS.clear(FOCUS_KEY)                                 # keyboard shortcuts: this view's fields are rebuilt
    st = v.state
    path = Path(st.rig_path) if st.rig_path else None
    with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF):
        with ui.HStack(height=0):
            with ui.VStack(spacing=theme.SPACE["s2"], height=0):
                ui.Spacer(height=theme.SPACE["s1"])
                validation(v)
                simulation(v)
                buttons(v, path)
            ui.Spacer(width=theme.SPACE["s3"])


def validation(v):
    st = v.state
    ui.Label("Validation", name="heading", height=0)
    if not st.issues:
        ui.Label("No errors, no warnings.", name="ok", height=0, word_wrap=True)   # Q19: wraps on a narrow page
    side = checks_side_by_side([f"{i.where.split(':')[-1]}: {issue_text(i, st)}" for i in st.issues], fit.page_now_px())
    for i in sorted(st.issues, key=lambda x: shown_level(x, st) != "error"):    # screen fix 4
        lv = shown_level(i, st)
        with ui.HStack(height=0, spacing=theme.SPACE["s2"]) if side else ui.VStack(height=0):   # Q19: else stacked
            ui.Label(lv.upper(), name="error" if lv == "error" else "warning", width=76 if side else 0)
            ui.Label(f"{i.where.split(':')[-1]}: {issue_text(i, st)}", name="body", word_wrap=True, height=0)
    for t in SH.uncounted_lines(st):                    # Developer mode: not counted (camera notes, 2026-12-25)
        ui.Label(t, name="muted", word_wrap=True, height=0)


LEVEL_W = 76                                             # a check's level word ("WARNING") beside its text
SAVE_ROW_PX = 80 + theme.SPACE["s2"] + 100               # Save (80) and Save as... (100) side by side


def checks_side_by_side(texts, page_px: float) -> bool:
    """Q19 (the owner: "Everything must fit in the real window, 1420x686", at every offered scale): each check's level
    word in its 76 px column with the check's text beside it, as before, where every text's widest piece
    (fit.widest_px: a word, a mount's name, a number with its unit) fits beside the column; else every level word above
    its text, which then has the page's width (beside the column a 125 to 181 px page at 175-200 % left the text 41 to
    97 px, and Kit split a mount's name inside)."""
    room = page_px - LEVEL_W - theme.SPACE["s2"]
    return all(fit.widest_px(t) <= room for t in texts)


def drive_text(page_px: float):
    """Q19: "Drive with this rig" with its arrow (about 154 px) where it fits the page, as before; else "Drive" with the
    full words in its tooltip (the 125 / 130 px page at 1420x686 / 1440x776 @200 %). -> (shown text, tooltip)."""
    full = "Drive with this rig"
    if fit.button_px(full) + theme.SIZE["icon_small"] + theme.SPACE["s1"] <= page_px:
        return full, ""
    return "Drive", full


def simulation(v):
    """"Simulation: allowed" / "Simulation: REFUSED" with every reason (blind mounts, errors)."""
    ok, lines = SH.simulation_lines(v.state)            # P6 counts, P16 the Studio's wording (as Validation)
    with ui.ZStack(height=0):
        ui.Rectangle(name="warn_box_ok" if ok else "warn_box_error")
        with ui.VStack(height=0, spacing=theme.SPACE["s0"]):
            ui.Spacer(height=theme.SPACE["s2"])
            for t, kind in lines:
                with ui.HStack(height=0):
                    ui.Spacer(width=theme.SPACE["s3"])
                    if kind == "head":
                        ui.Label(t, name="ok" if ok else "error", word_wrap=True)
                    else:
                        ui.Label(t, name="body", word_wrap=True)
                    ui.Spacer(width=theme.SPACE["s3"])
            ui.Spacer(height=theme.SPACE["s2"])


def buttons(v, path):
    st = v.state
    C = theme.SIZE["control"]
    # UI pass step D (3.8 Rig; the lead's 1600x900 pictures: Save, Save as and Drive in one row needed 338 px, the page
    # there 324): under the check result "Drive with this rig" in orange over the page's width, then Save and Save as
    # side by side. The same buttons, words, clicks and enabled conditions.
    with ui.HStack(height=C):
        # UI pass C (3.1 b): the drawn arrow (its own image) right of the words, not a typed ">" (the primary look,
        # right to left: theme.PRIMARY_NEXT)
        drive = theme.dim_if_unavailable(ui.Button("Drive with this rig", name="primary_next",
                                                   image_url=theme.icon("tool_chevron_right"),
                                                   image_width=theme.SIZE["icon_small"], spacing=theme.SPACE["s1"],
                                                   enabled=not st.errors,
                                                   clicked_fn=lambda: st.set_step("Drive")))
        shown, tip = drive_text(fit.page_now_px())           # Q19: "Drive" where the words do not fit
        if tip:
            drive.text = shown
            drive.set_tooltip(tip)
    row = ui.HStack(height=C, spacing=theme.SPACE["s2"])
    with row:
        # UI pass step C (3.6): one orange button per panel, "Drive with this rig" (3.8); Save is a normal button
        b = ui.Button("Save", name="primary", width=80, enabled=not st.errors, clicked_fn=v._save)
        theme.as_kind(b, "secondary")
        theme.dim_if_unavailable(b)
    if SAVE_ROW_PX > fit.page_now_px():                    # Q19: Save as... on its own row under Save
        with row:
            ui.Spacer()
        row = ui.HStack(height=C, spacing=theme.SPACE["s2"])
    with row:
        ui.Button("Save as...", name="secondary", width=100,      # D5 (fix round 2026-12-25): the name shown
                  clicked_fn=lambda: (setattr(v, "save_as_name", v.save_as_default), v._rebuild()))
        ui.Spacer()
    save_as_shown(v)                                         # D5/D6: the Save as window (below)
    if v.message:
        tone = {"ok": "ok", "err": "error", "warn": "warning"}.get(v.message[1], "body")
        _drawn(v, "panel", ui.Label(v.message[0], name=tone, word_wrap=True, height=0))
    dev = RGW.developer(st)
    rel = str(path.relative_to(repo_root())) if path and repo_root() in path.parents else str(path)
    cli = RGW.cli_line(rel, st.drive['route'], dev)                 # R1: Developer mode only
    if cli:
        ui.Label(cli, name="muted", word_wrap=True, height=0)


def save_as_shown(v):
    """The Save as window (ui/question.py, in front of the app) is shown while RigView.save_as_name is set, and hidden
    when it is not: drawn by the Rig screen's panel and, on any screen, by RigView._rebuild (review R-A5, 2026-12-26:
    an example rig's Save in a question opens it over the Vehicle, Drive or Calibration screen too)."""
    from .question import QUESTION
    if v.save_as_name is not None:
        QUESTION.show("save_as", lambda: save_as_window(v), v._close_save_as, pending=lambda: v.save_as_name is not None)
    else:
        QUESTION.hide("save_as")
        W.FOCUS.clear(FOCUS_KEY + "save_as")                 # its field is gone: nobody types in it any more


def save_as_window(v):
    """D5/D6 (fix round 2026-12-25): the Save as field and its Replace question in the question window (ui/question.py),
    in front of the app: Esc closes it as its Cancel, Enter chooses nothing, the field takes typing. Two rows
    (2026-12-22, step 2): label + a 220 px field + Save + Cancel in one row were 120 px wider than the page and pushed
    "Drive with this rig" past the panel's edge (shot 20); the field takes the free width. Out of ``buttons`` since
    review R-A5 (2026-12-26), so that it is drawn on any screen (save_as_shown)."""
    st, C = v.state, theme.SIZE["control"]
    with ui.HStack(height=C, spacing=theme.SPACE["s2"]):
        ui.Label(RGW.save_as_label(RGW.developer(st)), name="muted", width=0)
        f = ui.StringField(name="text")
        W.track(f, FOCUS_KEY + "save_as")
        f.model.set_value(v.save_as_name)
        f.model.add_value_changed_fn(lambda m: v.keep_typed(m.get_value_as_string()))   # R-A4: a redraw keeps it
    with ui.HStack(height=C, spacing=theme.SPACE["s2"]):
        ui.Button("Save", name="secondary", width=80, clicked_fn=lambda: v._save_as(f.model.get_value_as_string()))   # UI pass D (3.8): every Save 80 px, every Cancel by its text
        ui.Button("Cancel", name="secondary", width=0,
                  clicked_fn=lambda: (setattr(v, "save_as_name", None), v._rebuild()))   # M2: ends the question too
        ui.Spacer()
    if getattr(v, "replace_ask", None) is not None:      # C2 (2026-12-25): Save as would replace an existing file
        name, target = v.replace_ask
        W.warn_box(RGW.replace_lines(name, RGW.developer(st), target), "warning")
        with ui.HStack(height=C, spacing=theme.SPACE["s2"]):
            ui.Button("Replace", name="danger", width=80, clicked_fn=lambda: v._save_as(name, replace=True))
            ui.Button("Cancel", name="secondary", width=0, clicked_fn=v._replace_cancel)   # UI pass D (3.8): every Save 80 px, every Cancel by its text
            ui.Spacer()
    if v.message and v.message[1] == "err":              # why the name was not taken or not saved (also below)
        _drawn(v, "window", ui.Label(v.message[0], name="error", word_wrap=True, height=0))


def _drawn(v, place, label):
    """Bug 38: RigView keeps the message's labels as drawn, to hide a refusal in place once the typed name is valid."""
    lines = getattr(v, "message_lines", None)
    if isinstance(lines, dict):
        lines[place] = label


# ------------------------------------------------------------------------------------------------ over the 3D view
def center(v):
    """The rig header and the sensor table, drawn over the free middle of the 3D view."""
    st = v.state
    rig = st.rig
    path = Path(st.rig_path) if st.rig_path else None
    with ui.ZStack():
        ui.Rectangle(name="window")
        with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_AS_NEEDED):
            with ui.HStack(height=0):
                ui.Spacer(width=theme.SPACE["s3"])
                with ui.VStack(spacing=theme.SPACE["s2"], height=0):
                    ui.Spacer(height=theme.SPACE["s2"])
                    ui.Label(f"Rig  {RGW.rig_display_name(st)}", name="title", height=0)
                    inner = RGW.inner_name_note(st)                  # screen fix 1: the name field, once, when it differs
                    if inner:
                        ui.Label(inner, name="muted", word_wrap=True, height=0)
                    rel = str(path.relative_to(repo_root())) if path and repo_root() in path.parents else str(path)
                    W.signed(RGW.header_line(rel, st.dirty, rig.vehicle.get('tag'), len(rig.sensors), RGW.developer(st)),
                             "warning" if st.dirty else "muted", always=st.dirty)      # UI pass D (3.6): a signed line, not a yellow paragraph
                    table(v)
                ui.Spacer(width=theme.SPACE["s3"])


def table(v):
    """One row per sensor: id (with its sensor-type swatch), type, mount, profile, parameters, state chips.
    Fix round 2026-12-25 (the review of e382959, point 3; the user: "At 1600 wide the Rig table hides the whole State
    column, not only the BLIND tag. It must be visible without sideways scrolling at 1920 and 1600, and at 1440 if it
    fits"; "never shorten a number"): the type, parameters and state columns are as wide as their widest entry (the
    parameters whole, no longer elided); the sensor, mount and profile names share the rest (TABLE_SHARES), elided
    with the full name on hover. Before: 130, 150, 190, 230 and 230 px, then the state column (about 1250 px)."""
    st = v.state
    S1, S2 = theme.SPACE["s1"], theme.SPACE["s2"]
    rows = []
    for s in st.rig.sensors:
        m = st.vehicle.mounts.get(s.mount)
        p = st.profile_of(s)
        mount = m.human_name if m else s.mount
        prof = RGW.profile_text(sensor_label(p, s.profile.get('name')), p.vendor) if p else s.profile.get("name", "?")
        if s.type == "camera":
            # fix round 2026-12-25 (user, section 2): what the runtime renders, as the Sensor settings specs line
            # (lens.camera_as_simulated, remembered per camera by core/fov.as_simulated: about 160 ms each for the Hawk
            # and the Owl). camera_intrinsics_choice is only the pinhole path: it showed the five lens cameras at the
            # profile's pinhole HFOV and 1280x720 (Hawk 90 deg; rendered 120.31 deg at 1920x1200)
            from ..core.fov import as_simulated
            sim = as_simulated(s, p, st.profiles.isaac_version)
            params = RGW.camera_params(sim["hfov_deg"], sim["width"], sim["height"],
                                       s.params.get('rate_hz', (p.rate_hz if p else 10)) or 10)
        elif sensor_types.refusal(s.type):                  # never in a loaded rig (refused at load, 2026-12-22); defensive
            params = sensor_types.refusal(s.type)[1]
        else:
            params = lidar_params_text(p) if p else ""   # P15: an unknown FOV / range reads "unknown"
        rows.append((s, p, mount, prof, params, _state_chips(st, s, p)))
    # fix round 2026-12-25: the columns of numbers and chips as wide as their widest entry (fit estimates: upper bounds)
    type_w = max([fit.text_px("Type", "caption")] + [fit.text_px(r[0].type, "body") for r in rows]) + S2
    par_w = max([fit.text_px("Parameters", "caption")] + [fit.text_px(r[4], "body") for r in rows]) + S2
    state_w = max([fit.text_px("State", "caption")] +
                  [sum(fit.chip_px(c) for c in r[5]) + S1 * (len(r[5]) - 1) for r in rows])
    COLS = (("Sensor", ui.Fraction(TABLE_SHARES[0])), ("Type", type_w), ("Mount", ui.Fraction(TABLE_SHARES[1])),
            ("Profile", ui.Fraction(TABLE_SHARES[2])), ("Parameters", par_w))
    with ui.HStack(height=theme.SIZE["icon"]):
        ui.Spacer(width=S2)
        for n, w in COLS:
            ui.Label(n, name="column", width=w)
        ui.Label("State", name="column", width=state_w)
        ui.Spacer(width=S2)
    ui.Rectangle(name="divider", height=1)
    for s, p, mount, prof, params, _chips in rows:
        with ui.ZStack(height=theme.SIZE["row"]):
            ui.Rectangle(name="card")
            with ui.HStack():
                ui.Spacer(width=S2)
                with ui.HStack(width=COLS[0][1], spacing=S1):
                    with ui.VStack(width=theme.SIZE["icon_small"] - 4):
                        ui.Spacer()
                        ui.Rectangle(name=f"sensor_{_sensor_key(sensor_types.mount_category(s.type) or s.type)}", width=theme.SIZE["icon_small"] - 4,
                                     height=theme.SIZE["icon_small"] - 4)
                        ui.Spacer()
                    ui.Label(s.id, name="body", elided_text=True, tooltip=s.id)
                ui.Label(s.type, name="secondary", width=COLS[1][1], elided_text=True, tooltip=s.type)
                ui.Label(mount, name="body", width=COLS[2][1], elided_text=True, tooltip=mount)
                ui.Label(prof, name="body", width=COLS[3][1], elided_text=True, tooltip=prof)
                ui.Label(params, name="secondary", width=COLS[4][1], tooltip=params)     # whole: never shortened
                with ui.VStack(width=state_w):
                    ui.Spacer()
                    with ui.HStack(height=theme.SIZE["icon"] + 2, spacing=S1):
                        W.chip("enabled" if s.enabled else "disabled", "ok" if s.enabled else "info")
                        if p is not None and p.example:
                            W.chip("example", "warning")   # classic: a warning badge; as core/sensor_panel.py
                        if s.type == "camera" and lens_of(s.profile.get("source", ""), s.profile.get("name", ""), st.profiles.isaac_version)["simulated_as"] == SUBSTITUTE:
                            W.chip("lens: pinhole", "warning")
                        if st.is_blind(s.mount):
                            W.chip("BLIND", theme.BLIND_CHIP)   # the one BLIND colour (user 2026-12-22; classic: red here)
                        ui.Spacer()
                    ui.Spacer()
                ui.Spacer(width=S2)


# fix round 2026-12-25: the shares of the free width of the Rig table's name columns (sensor, mount, profile), in the
# ratio of their former widths (130 : 190 : 230 px)
TABLE_SHARES = (13, 19, 23)


def _state_chips(st, s, p):
    """The texts of a Rig table row's state chips (for the state column's width only; table draws the chips, with the
    same conditions)."""
    pinhole = s.type == "camera" and lens_of(s.profile.get("source", ""), s.profile.get("name", ""),
                                             st.profiles.isaac_version)["simulated_as"] == SUBSTITUTE
    flags = (("example", p is not None and p.example), ("lens: pinhole", pinhole), ("BLIND", st.is_blind(s.mount)))
    return ["enabled" if s.enabled else "disabled"] + [text for text, on in flags if on]
