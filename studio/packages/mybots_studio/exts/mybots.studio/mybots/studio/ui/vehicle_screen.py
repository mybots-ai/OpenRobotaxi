"""The Vehicle screen, the rig lists of Vehicle / Rig / Drive, the status strip and the floating Log window in the
theme (user request 2026-12-21: restyle the remaining screens; UI only).

Each function draws what the classic builder in ``S/views.py`` / ``S/chrome.py`` drew: the same texts, word for word,
the same buttons with the same callbacks, the same warnings. Only the look changes: style names from ``ui/theme.py``,
sizes from ``theme.SPACE`` / ``theme.SIZE``. ``v`` is the classic object (``views.LeftPanel``, ``views.StatusBar``,
``chrome.LogPanel``); its state and its methods are used as they are. tools/ui/label_inventory.py lists the texts and
actions of both versions, and tests/unit/test_ui_screens.py fails when one is missing here.

| classic builder | here |
|---|---|
| ``views.LeftPanel._rigs`` | ``rigs`` |
| ``views.LeftPanel._rig_summary`` | ``rig_summary`` |
| ``views.vehicle_facts`` | ``vehicle_facts`` |
| ``views.Inspector.build`` (no screen panel) | ``placeholder`` |
| ``views.StatusBar.build`` | ``status_strip`` |
| ``chrome.LogPanel.build`` | ``log_window`` |
"""
from __future__ import annotations

from pathlib import Path

import omni.ui as ui

from ..core.catalogue import sensor_label
from ..core import run_words as RW
from ..core import ui_shell as SH
from ..core import vehicle_words as VW                  # brand pass part B (V2-V17): plain words; Developer mode as before
from . import fit
from . import theme
from . import widgets as W
from ..core.rig_words import rig_display_name  # screen fix 1: the file name, as the top bar

TWO_LINES = 2 * theme.SIZE["icon"] + theme.SPACE["s2"]      # a list row with a name and a caption under it
LABEL_W = 140


def _two_lines(first: str, second: str):
    with ui.VStack():
        ui.Spacer(height=theme.SPACE["s1"])
        with ui.HStack(height=theme.SIZE["icon"]):
            ui.Spacer(width=theme.SPACE["s2"])
            ui.Label(first, name="body", elided_text=True)
        with ui.HStack(height=theme.SIZE["icon"]):
            ui.Spacer(width=theme.SPACE["s2"])
            ui.Label(second, name="muted", elided_text=True)


# ------------------------------------------------------------------------------------------------ left panel
def rigs(v):
    """Vehicle / Rig, left panel: the vehicle (Vehicle screen only) and the rig files."""
    st = v.state
    with ui.VStack(spacing=theme.SPACE["s2"], height=0):
        ui.Spacer(height=theme.SPACE["s1"])
        if st.step == "Vehicle":
            ui.Label("Vehicle", name="heading", height=0)
            shown = list((st.pins_info or {}).get("vehicles", []))
            if st.pinned_vehicle_tag not in dict(shown):     # an old rig is open with its private release
                shown.append((st.pinned_vehicle_tag, st.vehicle.name))
            for tag, name in shown:
                sel = tag == st.pinned_vehicle_tag
                W.click_row(TWO_LINES, sel, lambda _t=tag: v.on_vehicle(_t),
                            build=lambda _n=name, _t=tag, _s=sel: _two_lines(_n, _t + ("  - loaded" if _s else "")))
            if len(shown) > 1:
                W.signed("This old rig belongs to an earlier vehicle. Click the vehicle above to go back.", "warning",
                         always=True)      # UI pass D (3.6): a signed line, not a yellow paragraph
        if (st.pins_info or {}).get("vehicle_not_changed"):   # P14: under the vehicles, not under "Rig not opened"
            ui.Label(st.pins_info["vehicle_not_changed"], name="error", word_wrap=True, height=0)
        W.group_gap()
        ui.Label("Rigs", name="heading", height=0)
        dev = VW.developer(st)
        if (st.pins_info or {}).get("rig_load_error"):
            ui.Label(VW.rig_error_text(st.pins_info["rig_load_error"], dev), name="error", word_wrap=True, height=0)
        from ..core.rig_words import rig_list_names
        files = v._rig_files()
        names = rig_list_names(files, v._repo())              # D12 (fix round 2026-12-25): "(example)" by a rig of
        for p in files:                                       # the user's of the same name
            sel = bool(st.rig_path and Path(st.rig_path).resolve() == p.resolve())
            where = VW.rig_folder_text(str(p.parent.relative_to(v._repo())) if v._repo() in p.parents else str(p.parent), dev)
            W.click_row(TWO_LINES, sel, lambda _p=p: v.ask_open(_p),         # C1 (2026-12-25): asks first when unsaved
                        build=lambda _n=names[p.resolve()], _w=where: _two_lines(_n, _w))
        from .question import QUESTION
        if getattr(v, "pending_open", None) is not None:      # C1 (2026-12-25): Save / Don't save / Cancel first

            def open_question():                              # D6 (fix round 2026-12-25): drawn in the question
                from ..core.rig_words import UNSAVED_BUTTONS, unsaved_open_lines, _rig_name   # window, in front
                from ..core.rig_words import SAVE_BLOCKED_TEXT                                # R-A6
                target, here = Path(v.pending_open).resolve(), Path(st.rig_path).resolve() if st.rig_path else None
                W.warn_box(unsaved_open_lines(names.get(here, rig_display_name(st)),            # D12: by the file
                                              names.get(target, _rig_name(target.name)), dev, v.pending_open,
                                              again=target == here), "warning")
                with ui.HStack(height=theme.SIZE["control"], spacing=theme.SPACE["s2"]):
                    theme.dim_if_unavailable(ui.Button("Save", name="primary", width=80, enabled=not st.errors,   # UI pass D (3.8): every Save 80 px, every Cancel by its text
                                                       clicked_fn=v.open_save))
                    ui.Button(UNSAVED_BUTTONS[1], name="secondary", width=0, clicked_fn=v.open_discard)   # "Don't save": as wide as its text (84 px)
                    ui.Button("Cancel", name="secondary", width=0, clicked_fn=v.open_cancel)
                    ui.Spacer()
                if st.errors:                                 # R-A6: why Save is dimmed
                    ui.Label(SAVE_BLOCKED_TEXT, name="error", word_wrap=True, height=0)
                if v.open_message:
                    ui.Label(v.open_message, name="error", word_wrap=True, height=0)
            QUESTION.show("open", open_question, v.open_cancel, pending=lambda: v.pending_open is not None)
        else:
            QUESTION.hide("open")
        ui.Label(VW.help_line(dev), name="muted", word_wrap=True, height=0)


def rig_summary(v, timing_lines):
    """Drive, left panel: the rig that will be driven (edit it on the Rig screen). `timing_lines`: views.timing_lines
    (the any-rate timing texts, unchanged)."""
    st = v.state
    tone = {"warn": "warning", "err": "error", "ok": "ok", "dim": "muted", "text": "body"}
    with ui.VStack(spacing=theme.SPACE["s1"], height=0):
        ui.Spacer(height=theme.SPACE["s1"])
        ui.Label(f"Rig  {rig_display_name(st)}", name="heading", height=0)
        with ui.HStack(height=theme.SIZE["icon"] + 2):
            if st.dirty:
                W.chip("UNSAVED changes (saved when the run starts)", "unsaved")
            else:
                ui.Label("saved", name="muted", width=0)
            ui.Spacer()
        for s in st.rig.sensors:
            with ui.HStack(height=theme.SIZE["icon"]):
                ui.Label(s.id, name="body" if s.enabled else "muted", width=110, elided_text=True)
                p = st.profile_of(s)                  # "microScan3 - Profile06_..." (user 2026-12-24, picture 41)
                name = sensor_label(p, s.profile.get('name')) if p else s.profile.get('name', '?')
                ui.Label(f"{s.type} - {name}", name="muted", elided_text=True)
        if st.errors or st.simulation_blockers:          # B3: no count here (the top bar has it); the refusal stays red
            ui.Label(SH.SIM_REFUSED_LINE, name="error", height=0, word_wrap=True)
        for line, how in timing_lines(st):              # Bugs 19 / 20: "about 0.13x real time" kept whole when drawn
            fit.keep_whole(ui.Label(line, name=tone.get(how, "muted"), word_wrap=True, height=0), line,
                           W.wrap_token(tone.get(how, "muted")))
        with ui.HStack(height=theme.SIZE["control"]):
            ui.Button("Edit on the Rig screen", name="secondary", width=190, clicked_fn=lambda: st.set_step("Rig"))
            ui.Spacer()


# ------------------------------------------------------------------------------------------------ right panel
def facts_side_by_side(rows, page_px: float) -> bool:
    """Q19 (the owner: "Everything must fit in the real window, 1420x686", at every offered scale; my audit of round 1:
    the Vehicle panel needed 156 pt at 200 %, the page there 125 / 130 pt): each fact's name in its LABEL_W column and
    its value beside it, as before, where every value's widest piece (fit.widest_px: a word, or a number with its unit)
    fits beside the column (a warning's value also beside its sign); else every name above its value, which then has
    the page's whole width (the page asks for no more than its width, and Kit splits no word). One layout for the whole
    panel. `rows`: (name, value, how) as vehicle_facts."""
    room = page_px - LABEL_W - theme.SPACE["s2"]
    sign = theme.SIZE["icon_small"] + theme.SPACE["s1"]
    return all(fit.widest_px(val) + (sign if how in ("warn", "err") else 0) <= room for _k, val, how in rows)


def mounts_line(st) -> str:
    """The Vehicle panel's mount count, from the same set as the Sensors table (C2, user 2026-12-23: "Vehicle says 22
    mounts, Sensors says 30"): the rig mounts plus the ultrasonic heads (information only in v0.2.0)."""
    cats = {}
    for m in st.vehicle.selectable.values():
        cats[m.category] = cats.get(m.category, 0) + 1
    us = len(st.vehicle.selectable) - len(st.vehicle.mounts)
    return (f"{len(st.vehicle.selectable)}: {cats.get('camera', 0)} camera, {cats.get('lidar', 0)} lidar, {cats.get('radar', 0)} radar"
            + f", {us} ultrasonic (radar and ultrasonic: Coming in v0.3.0)")          # B4 (user 2026-12-24)


def vehicle_facts(st):
    """Vehicle, right panel: what is loaded, pins, blind mounts, estimates, notices (views.vehicle_facts)."""
    pi = st.pins_info
    cats = {}
    for m in st.vehicle.mounts.values():
        cats[m.category] = cats.get(m.category, 0) + 1
    tone = {"warn": "warning", "err": "error", "ok": "ok", "text": "body"}
    with ui.VStack(spacing=theme.SPACE["s2"], height=0):
        ui.Spacer(height=theme.SPACE["s1"])
        ui.Label(st.vehicle.name, name="title", height=0, word_wrap=True)
        dev = VW.developer(st)
        rows = [("Vehicle release", VW.release_text(pi, dev), "warn" if pi.get("vehicle_candidate") else "ok"),
                ("Physics", "PhysX Vehicle - Drive available", "ok"),
                ("Environment", f"Campus {pi['campus_tag']}: garage + calibration hall", "ok"),
                ("Isaac Sim", pi["isaac"], "text"),
                ("Mounts", mounts_line(st), "text"),
                *([("Blind mounts", VW.blind_mounts_text(len(st.vehicle.mount_exceptions)), VW.blind_mounts_kind(st))]
                  if st.vehicle.mount_exceptions else []),
                ("Estimated values", VW.estimates_text(len(st.vehicle.estimates_in_use()), dev), "warn")]
        side = facts_side_by_side(rows, fit.page_now_px())   # Q19: else each name above its value
        for k, val, how in rows:
            with ui.HStack(height=0, spacing=theme.SPACE["s2"]) if side else ui.VStack(height=0):
                if side:
                    ui.Label(k, name="label", width=LABEL_W)
                    vw = fit.page_now_px() - LABEL_W - theme.SPACE["s2"]     # fix round 2026-12-25: numbers kept whole
                else:
                    ui.Label(k, name="label", height=0, word_wrap=True)
                    vw = fit.page_now_px()
                if how in ("warn", "err"):   # UI pass D (3.6): a signed line (the sign; a warning's words in the normal colour)
                    W.signed(W.signed_text(val, tone[how], True, vw), tone[how], always=True)
                else:
                    fit.keep_whole(ui.Label(fit.lines(val, vw), name=tone[how], word_wrap=True, height=0), val,
                                   W.wrap_token(tone[how]))       # Bugs 19 / 20: and again for the drawn width
        if pi.get("rig_load_error"):
            W.warn_box([("! Rig not opened", "head"), (VW.rig_error_text(pi["rig_load_error"], dev), "text")], "error")
        if pi.get("vehicle_not_changed"):                 # P14: the rig was not refused; the vehicle change was
            W.warn_box([("! Vehicle not changed", "head"), (pi["vehicle_not_changed"], "text")], "error")
        if pi.get("watchdog_notice"):
            wn = pi["watchdog_notice"]
            head, text = VW.watchdog_lines(wn, dev)
            W.warn_box([(head, "head"), (text, "text")], "error")
        if pi.get("stage_fixes"):
            head, text = VW.stage_lines(pi["stage_fixes"], dev)
            W.warn_box([(head, "head"), (text, "text")], "error")


def placeholder(st):
    """The right panel of a screen without its own panel (classic: views.Inspector.build's last branch)."""
    ui.Label("Select a mount on the car or in the list." if st.step == "Sensors" else "", name="muted", word_wrap=True)


# ------------------------------------------------------------------------------------------------ status strip
def _version(text: str, ok: bool, tooltip: str = ""):
    """A version text of the status bar (UI pass 2026-12-25, 3.4): neutral with a small green dot when it is OK, in the
    warning colour (no dot) when it is not. UI pass step D (3.6: "Warning: yellow sign and normal text colour"): when it
    is not OK, the yellow warning sign and the text in the bar's normal colour. tooltip: the full text of a version
    shown short (Bug 48)."""
    with ui.HStack(width=0, spacing=theme.SPACE["s1"] + 2):
        if ok:
            d = theme.SIZE["status_dot"]
            with ui.VStack(width=d):
                ui.Spacer()
                ui.Rectangle(name="status_dot_ok", width=d, height=d)
                ui.Spacer()
        else:
            _strip_sign("warning")
        if tooltip:                                     # Bug 48: shown short, the full text in its tooltip
            ui.Label(text, name="secondary", width=0, tooltip=tooltip)
        else:
            ui.Label(text, name="secondary", width=0)


def _strip_sign(kind: str):
    """UI pass step D (3.6, 3.1 b): a status-bar sign centred on the bar's line: the warning sign (yellow) or the error
    sign (red; kind "error"), the theme icons status_warning / status_error (as widgets.sign)."""
    px = theme.SIZE["icon_small"]
    with ui.VStack(width=px):
        ui.Spacer()
        ui.Image(name="icon_status_error" if kind == "error" else "icon_status_warning", width=px, height=px)
        ui.Spacer()


def status_strip(v):
    """The status bar under the 3D view (views.StatusBar.build): the versions, the estimates, the GPU-memory notice,
    the runtime line and the Log button. UI pass 2026-12-25, step A: a 1 px line, then the 32 px bar with every item on
    its centre line; the rig's name and saved state are shown by the header only (the user's PART3 3.1 d). Bug 48: an
    item the bar has no room for is shown short (strip_plan), its full text in its tooltip; where even every item shown
    short does not fit, some go to a second line (strip_plan: second), each line fitted the same way."""
    st, pi = v.state, v.state.pins_info
    strip = ui.VStack()                                 # the line, then the bar (a stack takes more children later)
    with strip:
        ui.Rectangle(name="divider", height=theme.BORDER["hairline"])
    plan = strip_plan(v)
    v.strip_gap = plan["gap"]                           # fix round 2026-12-25: 24 px, or less when the bar is narrow
    v.strip_key = _strip_key(plan)
    short = plan["short"]
    texts = _short_texts(v)                             # Bug 48: key -> (short text, full text for the tooltip)
    rebuild = getattr(v, "_log_changed", None)          # the bar's one deferred rebuild (views.StatusBar)
    from .. import chrome
    if callable(rebuild):                               # a new width: rebuilt once, only when the plan changes

        def new_width():
            again = strip_plan(v)
            if _strip_key(again) != getattr(v, "strip_key", None):
                rebuild()
            elif again["second"]:                       # Bug 48: the same two lines at this width: kept here too
                chrome.set_status_rows(2, fit.header_px())
        fit.set_strip_listener(new_width)
    chrome.set_status_rows(2 if plan["second"] else 1, fit.header_px())   # Bug 48: the docked bar's height
    dev = RW.developer(st)                              # brand pass B2 (SH17-SH19): "pinned" / the commit in Developer mode
    vtext, vtone = RW.vehicle_status(pi, dev)           # P8: the same level as the Vehicle screen's release row
    from ..core.run_mode import memory_notice
    note = memory_notice(st.gpu_mem.get("start"), st.gpu_mem.get("now"))

    def vehicle():
        if "vehicle" in short:                          # Bug 48: the version number, the full text in its tooltip
            _version(texts["vehicle"][0], vtone == "ok", tooltip=texts["vehicle"][1])
        else:
            _version(vtext, vtone == "ok")              # a release candidate: the warning colour

    def campus():
        if "campus" in short:
            _version(texts["campus"][0], True, tooltip=texts["campus"][1])
        else:
            _version(RW.campus_status(pi, dev), True)   # the pins check passed at start-up (as before: always good)

    def isaac():
        if "isaac" in short:
            ui.Label(texts["isaac"][0], name="secondary", width=0, tooltip=texts["isaac"][1])
        else:
            ui.Label(f"Isaac Sim {pi['isaac']}", name="secondary", width=0)   # the pinned number, not checked here: no dot

    def physics():
        with ui.HStack(width=0, spacing=theme.SPACE["s1"]):          # UI pass step D (3.6): the yellow sign, the
            _strip_sign("warning")                                    # text in the bar's normal colour
            if "physics" in short:
                ui.Label(texts["physics"][0], name="secondary", width=0,
                         tooltip=f"{texts['physics'][1]}\n{RW.PHYSICS_TOOLTIP}")
            else:
                ui.Label(RW.physics_status(st.vehicle), name="secondary", width=0, tooltip=RW.PHYSICS_TOOLTIP)

    def gpu_notice():
        gpu = texts["gpu_short"] if "gpu_short" in short else (texts["gpu"] if "gpu" in short else None)
        if note and gpu:                                # Bug 48: fewer words, the same numbers, the notice in its tooltip
            with ui.HStack(width=0, spacing=theme.SPACE["s1"]):
                _strip_sign("error")
                ui.Label(gpu[0], name="error", width=0, tooltip=note)
        elif note:
            with ui.HStack(width=0, spacing=theme.SPACE["s1"]):      # UI pass D (3.1 b): a drawn sign, not a typed "!"
                _strip_sign("error")
                ui.Label(note, name="error", width=0)

    def runtime():
        blk = st.simulation_blockers
        rt = RW.runtime_status(st.run, st.cal_run, dev)  # B4: the real run state; B2 (SH21): plain words
        if blk and rt.startswith("Idle"):
            rt = "Drive unavailable: see the Problems tab"   # screen fix 5 (= SH.DRIVE_UNAVAILABLE); red while an error blocks
        if st.rtx_output and st.rtx_output.get("state") == "starting":
            rt = "RTX output: rendering ..."
        if st.live_view and st.live_view.get("state") == "running":
            rt = f"Live view: {st.live_view.get('sensor_id')}"
        tone = SH.runtime_tone(st, rt, bool(blk))     # screen fix 5: red while an error blocks the run
        name = "error" if tone == "error" else ("warning" if tone == "warning" else "muted")
        if "runtime" in short:
            ui.Label(_short_runtime(rt), name=name, width=0, tooltip=rt)
        else:
            ui.Label(rt, name=name, width=0)

    def log_button():
        if v.log_store is not None:                     # B3: Isaac Sim's messages apart; any ERROR / FATAL turns it red
            n, kind = SH.log_button(v.log_store)
            with ui.VStack(width=0):
                ui.Spacer()
                ui.Button(texts["log"][0] if "log" in short else f"Messages from Isaac Sim ({n})",   # Bug 48: "Messages (N)"
                          name={"error": "danger", "warning": "warning"}.get(kind, "ghost"), width=0,
                          height=theme.SIZE["icon"] + 2, tooltip=texts["log"][1] if "log" in short else "",
                          clicked_fn=v.on_log)
                ui.Spacer()
    left = (("vehicle", vehicle), ("campus", campus), ("isaac", isaac), ("physics", physics), ("gpu", gpu_notice))
    right = (("runtime", runtime), ("log", log_button))

    def line(keys, gap, height):                        # the items in their order: a line of the bar
        with ui.HStack(height=height, spacing=gap):
            ui.Spacer(width=theme.SPACE["s1"])
            for key, build in left:
                if key in keys:
                    build()
            ui.Spacer()
            for key, build in right:
                if key in keys:
                    build()
            ui.Spacer(width=theme.SPACE["s2"])
    keys = {k for k, _b in left + right}
    with strip:
        line(keys - plan["second"], v.strip_gap, theme.SIZE["status_strip"])
        if plan["second"]:                              # Bug 48: the second line, only where the first does not fit
            line(plan["second"], plan["gap2"], STRIP_SECOND_PX)


# Bug 48 (fix round 2026-12-26, writer C round 2; owner B5: "A shortened name is fine if the full name is in its tooltip
# ... A shortened number is always a bug"): at UI scale 175 - 200 % the bar was cut at the right even with its 8 px gap
# (the lead's pictures of 1bc8349: 1920x1080 @200 % "GPU memory used by OpenRobotaxi: 7.7 GiB (+...", 1420x686 @200 %
# "GPU men", 1420x686 @175 % "Messages from Isaac..."). Then the items are shown short, one at a time and the least
# important first, each with its full text in its tooltip; only words go, every number stays whole, and the dots,
# signs and colours stay: the Isaac Sim version ("6.1.0"), the campus version ("v0.6.6"), the vehicle version
# ("v0.2.0"; its warning sign stays for a release candidate), the physics note ("40 estimated"), the Log button
# ("Messages (N)", one click still opens the Log), the run state (without its explanation, route or runtime name:
# "Drive unavailable"), and last the GPU-memory notice ("GPU memory: 7.7 GiB (+2.1 GiB since start)", then
# "GPU: 7.7 GiB (+2.1 GiB)"). Where the width is not known (24 px) or every item fits whole, nothing changes.
STRIP_ORDER = ("isaac", "campus", "vehicle", "physics", "log", "runtime", "gpu", "gpu_short")
# Bug 48, the lead's decision 1 (2026-12-26 10:48 PM): "use a second line only where the line does not fit. No item is
# hidden." (Message 1 E allows resizing what is cut off; the way that changes least.) Where even every item shown short
# does not fit (the app's estimates: the GPU-memory notice during a drive at 200 % in the 1420 and 1440 px windows),
# items go to a second line, in this order of tries: the GPU-memory notice alone (the first line is then the bar
# without it, unchanged); the run state and the Log button; both; then (Developer mode under its narrowed Viewport at
# 200 % in the 1420 and 1440 px windows) the items left of the notice join it one at a time from the right: the physics
# note, the Isaac Sim version, the campus. The first try where both lines fit is taken; where none fits, the one least
# too wide. Each line has the gaps and the short forms of one line, so where one line fits nothing changes. The second
# line is a theme row high (28 points: the Log button's 22 with room), under the first; the docked bar is made that much
# taller (chrome.set_status_rows). Once there, the second line stays while the bar's width stays (chrome.
# status_rows_kept: each height change costs GPU memory), even where one line would fit again.
STRIP_SECOND = (("gpu",), ("runtime", "log"), ("gpu", "runtime", "log"), ("physics", "gpu"),
                ("isaac", "physics", "gpu"), ("campus", "isaac", "physics", "gpu"))
STRIP_SECOND_PX = theme.SIZE["row"]
# F1 (the review of part 1, 2026-12-27; the lead: an allowance for the estimate's excess before any item goes short, as
# the top bar has, each rate below the smallest excess measured for its text style at that scale, so that a line is
# never cut): Kit draws the bar's texts narrower than the fit estimates, by an amount that depends on the UI scale and
# on the text style (Kit draws each font and size from its own glyph atlas). Measured on the lead's 1bc8349 pictures of
# the bar (out_2026-12-26_panels/c_tip_1bc8349 start1-5 Sensors_*_top.png, normal mode, and start6
# Sensors_1920x1080_top.png, Developer mode at 100 %; out_2026-12-26_topbarq A_1600x900 @175 % and A_1920x1080 @200 %:
# the same) and on out_2026-12-26_clickdrive/code_merge_5478886/D2_drive_running.png (a drive at 100 %), drawn widths
# from where Kit put the items, the estimates' excess:
#   body (Regular 18 px: the vehicle, campus and Isaac Sim texts / the physics note; Developer mode's three texts):
#     100 %: 6.15 / 6.11 % (Developer 6.65 %)   125 %: 8.50 / 9.54 %   150 %: 4.02 / 4.65 %   175 %: 2.16 / 2.75 %
#     200 %: 1.78 / 2.72 %
#   label (Medium 18 px: the Log button's text): 100 %: 3.83 % (both pictures)   125 %: 9.03 %   150 %: 5.50 %
#     175 %: 3.54 %   200 %: 2.83 %
#   caption (Regular 16 px: the run state when it is not red or yellow): 100 %: 1.24 % ("Drive with rig: running
#     (Garage exit (short))"), 1.85 % (Developer mode's "Idle  (runtime: idle)"); else only on the word "Idle" (+-2 to
#     5 %): 125 %: 6.23 %   150 %: 10.50 %   175 %: 10.93 %   200 %: 8.98 % (at 100 %: 4.41 %, so it reads high).
# So, per UI scale and text style, an item goes short only where the line is wider than its window by more than
# STRIP_OVER of its texts' estimates: each rate under the smallest value measured for its style at that scale; the
# caption's also at most the body rate and at most 2.5 %, so that even the longest caption (Developer mode, about 590
# pt) drawn at its full estimate would stay inside the bar's empty end (its 8 pt end spacer and the gap before it, 16
# pt), which Kit clips first (a bar too wide for its window is drawn whole and cut at the window's edge: topbarq
# 1440x776 @175 %). At any other scale (or none known) each style's smallest rate. The gaps are chosen as before (by
# the estimates).
STRIP_OVER = {1.0: dict(body=0.055, label=0.035, caption=0.012), 1.25: dict(body=0.08, label=0.085, caption=0.025),
              1.5: dict(body=0.038, label=0.05, caption=0.025), 1.75: dict(body=0.021, label=0.03, caption=0.021),
              2.0: dict(body=0.017, label=0.025, caption=0.017)}


def _strip_over() -> dict:
    """F1: STRIP_OVER at the UI scale Kit draws with (ui.Workspace.get_dpi_scale, as the top bar's brand pictures):
    text style -> rate (a style not listed: none)."""
    try:
        scale = round(float(ui.Workspace.get_dpi_scale()), 2)
    except Exception:                                    # noqa: BLE001  (no workspace yet)
        scale = None
    if scale in STRIP_OVER:
        return dict(STRIP_OVER[scale])
    return {k: min(r[k] for r in STRIP_OVER.values()) for k in ("body", "label", "caption")}


def _short_runtime(rt: str) -> str:
    """The run state without its explanation: Developer mode's runtime name, a route in brackets, "see the Problems
    tab"; a part with a number in it is kept (never shortened)."""
    out = rt.split("  (runtime:")[0]
    if out == SH.DRIVE_UNAVAILABLE:
        return out.split(":")[0]
    head, sep, tail = out.partition(" (")
    return head if sep and tail.endswith(")") and not any(c.isdigit() for c in tail) else out


def _short_texts(v) -> dict:
    """Bug 48: key -> (the item's text shown short, its full text) for every item that can be shown short."""
    st, pi = v.state, v.state.pins_info
    dev = RW.developer(st)
    vtext, _vtone = RW.vehicle_status(pi, dev)
    ctext = RW.campus_status(pi, dev)
    out = {"vehicle": (str(pi.get("vehicle_tag")), vtext), "campus": (str(pi.get("campus_tag")), ctext),
           "isaac": (str(pi["isaac"]), f"Isaac Sim {pi['isaac']}"),
           "physics": (f"{len(st.vehicle.estimates_in_use())} estimated", RW.physics_status(st.vehicle))}
    from ..core.run_mode import memory_notice
    start, now = st.gpu_mem.get("start"), st.gpu_mem.get("now")
    note = memory_notice(start, now)
    if note:
        used, grown = f"{now / 1024:.1f} GiB", f"+{(now - start) / 1024:.1f} GiB"    # as memory_notice: the same numbers
        out["gpu"] = (f"GPU memory: {used} ({grown} since start)", note)
        out["gpu_short"] = (f"GPU: {used} ({grown})", note)
    if v.log_store is not None:
        n, _kind = SH.log_button(v.log_store)
        out["log"] = (f"Messages ({n})", f"Messages from Isaac Sim ({n})")
    return out


def _strip_key(plan: dict):
    return plan["gap"], plan["short"], plan["second"], plan["gap2"]


def strip_plan(v) -> dict:
    """How the status bar fits its drawn width (fit.header_px: the Viewport window). Fix round 2026-12-25 (the review
    of e382959, point 5: in Developer mode at 1920 Kit docks the bar into the 1293 px Viewport node and the ")" of
    "Messages from Isaac Sim (1)" was cut): the gap between the items is 24 px (SPACE s5, as before) when every item
    fits whole, else the largest of 16, 12 or 8 px that fits; 24 px while the width is not known. Bug 48: when even 8 px
    is not enough as Kit draws it (F1: the estimates less STRIP_OVER of the texts), the items in STRIP_ORDER are shown
    short, one at a time, until the bar fits so (or every one is short). The same texts as status_strip; the fit
    estimates are upper bounds. Bug 48 (the lead's decision 1): where even that is not enough, a second line
    (STRIP_SECOND). -> dict(gap, short: frozenset of keys, need, second: the keys on the second line (empty: one line),
    gap2, need2: the second line's gap and width, over, over2: each line's allowance, F1)."""
    st, pi = v.state, v.state.pins_info
    S1, S2 = theme.SPACE["s1"], theme.SPACE["s2"]
    body = lambda t: fit.text_px(t, "body")             # noqa: E731  (Label::secondary, error, warning: the body size)
    dev = RW.developer(st)
    vtext, vtone = RW.vehicle_status(pi, dev)
    dot, sign = theme.SIZE["status_dot"] + S1 + 2, theme.SIZE["icon_small"] + S1 + 2
    first = dot if vtone == "ok" else sign
    texts = _short_texts(v)
    parts = {"start": S1, "vehicle": first + body(vtext), "campus": dot + body(RW.campus_status(pi, dev)),
             "isaac": body(f"Isaac Sim {pi['isaac']}"),
             "physics": theme.SIZE["icon_small"] + S1 + body(RW.physics_status(st.vehicle))}
    shorter = {"vehicle": first + body(texts["vehicle"][0]), "campus": dot + body(texts["campus"][0]),
               "isaac": body(texts["isaac"][0]), "physics": theme.SIZE["icon_small"] + S1 + body(texts["physics"][0])}
    if "gpu" in texts:
        parts["gpu"] = theme.SIZE["icon_small"] + S1 + body(texts["gpu"][1])
        shorter["gpu"] = theme.SIZE["icon_small"] + S1 + body(texts["gpu"][0])
        shorter["gpu_short"] = theme.SIZE["icon_small"] + S1 + body(texts["gpu_short"][0])
    parts["spacer"] = 0.0
    blk = st.simulation_blockers
    rt = RW.runtime_status(st.run, st.cal_run, dev)
    if blk and rt.startswith("Idle"):
        rt = "Drive unavailable: see the Problems tab"
    if st.rtx_output and st.rtx_output.get("state") == "starting":
        rt = "RTX output: rendering ..."
    if st.live_view and st.live_view.get("state") == "running":
        rt = f"Live view: {st.live_view.get('sensor_id')}"
    tone = SH.runtime_tone(st, rt, bool(blk))
    tok = "body" if tone in ("error", "warning") else "caption"
    parts["runtime"] = fit.text_px(rt, tok)
    if _short_runtime(rt) != rt:
        shorter["runtime"] = fit.text_px(_short_runtime(rt), tok)
    if "log" in texts:
        parts["log"] = fit.button_px(texts["log"][1])
        shorter["log"] = fit.button_px(texts["log"][0])
    parts["end"] = S2
    avail = fit.header_px()
    sign_w = theme.SIZE["icon_small"] + S1              # F1: per item, the part of its width that is no text, its style
    kinds = {"vehicle": (first, "body"), "campus": (dot, "body"), "isaac": (0.0, "body"), "physics": (sign_w, "body"),
             "gpu": (sign_w, "body"), "runtime": (0.0, tok), "log": (fit.BUTTON_PAD_PX, "label")}
    rates = _strip_over()
    gap, short, need, over = _fit_line(parts, shorter, avail, kinds, rates)
    plan = dict(gap=gap, short=short, need=need, second=frozenset(), gap2=gap, need2=0.0, over=over, over2=0.0)
    from .. import chrome                               # Bug 48: two lines stay while the width stays (no height change
    if avail is None or (need <= avail + over and not chrome.status_rows_kept(avail)):    # by a change of what is shown)
        return plan
    tries = []
    for keys in STRIP_SECOND:                           # Bug 48: a second line, only where one does not fit
        moved = tuple(k for k in keys if k in parts)
        if not moved or frozenset(moved) in [t["second"] for t in tries]:
            continue
        one = {k: px for k, px in parts.items() if k not in moved}
        two = dict({k: parts[k] for k in moved}, start=parts["start"], spacer=0.0, end=parts["end"])
        gap, short, need, over = _fit_line(one, shorter, avail, kinds, rates)
        gap2, short2, need2, over2 = _fit_line(two, shorter, avail, kinds, rates)
        tries.append(dict(gap=gap, short=short | short2, need=need, second=frozenset(moved), gap2=gap2, need2=need2,
                          over=over, over2=over2))
        if need <= avail + over and need2 <= avail + over2:
            return tries[-1]
    if not tries:
        return plan
    return min(tries, key=lambda t: max(t["need"] - t["over"], t["need2"] - t["over2"]))    # none fits: least too wide


def _fit_line(parts: dict, shorter: dict, avail, kinds=None, rates=None):
    """One line of the status bar in `avail` px (strip_plan): the largest gap of 24, 16, 12 or 8 px that fits with every
    item whole; else 8 px and, where the line is wider than `avail` by more than its allowance (F1: each item's text
    times its style's rate, `rates`; `kinds`: item -> (the part of its width that is no text: its dot, sign or button
    padding; its text style); a part not listed, the start, spacer or end, is no text), the items shown short one at a
    time in STRIP_ORDER. -> (gap, short keys, need, over: the line's allowance)."""
    parts = dict(parts)
    S2 = theme.SPACE["s2"]
    kinds, rates = kinds or {}, rates or {}
    total = lambda gap: sum(parts.values()) + gap * (len(parts) - 1)      # noqa: E731
    over = lambda: sum(rates.get(kinds[k][1], 0.0) * (px - kinds[k][0])                  # noqa: E731
                       for k, px in parts.items() if k in kinds)
    for gap in (theme.SPACE["s5"], theme.SPACE["s4"], theme.SPACE["s3"], S2):
        if avail is None or total(gap) <= avail:
            return gap, frozenset(), total(gap), over()
    short = set()
    for key in STRIP_ORDER:
        if total(S2) <= avail + over():
            break
        part = "gpu" if key == "gpu_short" else key
        if key in shorter and part in parts:
            parts[part] = shorter[key]
            short.add(key)
    return S2, frozenset(short), total(S2), over()


def strip_gap(v) -> int:
    """The gap between the status bar's items (strip_plan)."""
    return strip_plan(v)["gap"]


# ------------------------------------------------------------------------------------------------ Log window
def log_window(v):
    """The floating Log window (chrome.LogPanel.build): the last 300 warnings and errors, newest first."""
    with ui.ScrollingFrame():
        with ui.VStack(height=0, spacing=1):
            if not v.store.items:
                ui.Label("No warnings or errors.", name="muted")
            for it in list(v.store.items)[-300:][::-1]:
                ui.Label(f"{it['t']}  {it['level']:<5}  [{it['channel']}]  {it['msg']}", word_wrap=True,
                         name="error" if it["level"] != "WARN" else "warning")
