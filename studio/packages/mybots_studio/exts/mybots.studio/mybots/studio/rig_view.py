"""Rig screen (M5_SCREENS.md screen 4): the saved file Drive uses, with everything that matters before a run in one
place: one row per sensor (mount, override, profile, parameters, state badges incl. lens and example), every
validation message in full, "Simulation: allowed / REFUSED" with the reasons, Save / Save as / Export, the CLI."""
from __future__ import annotations

from .core.paths import repo_root
from .core import rig_words as RGW                        # brand pass part B (R1-R10), as ui/rig_screen.py

# why Save as did not take a name (the field keeps it); _save_as sets the same words itself, where the screens' text
# inventory (tools/ui/label_inventory.py: RigView._save_as) reads them
NAME_REFUSED = "Name: lowercase letters, digits and '_'"


def name_ok(text) -> bool:
    """A name Save as takes: lowercase letters, digits and '_', 1 to 64 of them (blanks around it are dropped)."""
    import re
    return bool(re.match(r"^[a-z0-9_]{1,64}$", (text or "").strip()))


class RigView:
    def __init__(self, state):
        self.state = state
        self._then = None                                   # R-A5: what an example rig's Save was for (open_save_as)
        self.save_as_name = None
        self.message = None
        self.replace_ask = None                             # last fixes 2026-12-25 (C2): (name, path) to replace
        self.message_lines = {}                             # Bug 38: the message's labels as drawn ("panel", "window")
        state.subscribe(self._on_rig_event)                 # review fix M2: opening another rig ends the question

    def build(self):
        """Inspector part: validation, simulation verdict, save / Drive buttons (ui/rig_screen.py)."""
        from .ui import rig_screen
        return rig_screen.panel(self)

    def build_center(self):
        """Centre part, drawn over the 3D viewport: the rig header and the sensor table (ui/rig_screen.py)."""
        from .ui import rig_screen
        return rig_screen.center(self)

    def _replace_cancel(self):
        """C2: Cancel keeps the Save as field open with the name, nothing is written."""
        self.replace_ask = None
        self._rebuild()

    # Review fix M2 (2026-12-25): the Replace question belongs to the Save as field it was asked from. Whenever the
    # field is set (closed by its Cancel or after a save, or opened again by Save as...), the question ends.
    # Review R-A7 (2026-12-26): whenever the field opens or closes (Save as..., its Cancel, Esc, another screen or rig),
    # the message of an earlier try or of a refused Save is dropped, so it is never shown in or under a new field.
    @property
    def save_as_name(self):
        return self._save_as_name

    @save_as_name.setter
    def save_as_name(self, name):
        if (name is None) != (getattr(self, "_save_as_name", None) is None):
            self.message = None                             # R-A7: opened or closed: no message of an earlier try
            self._then = None                               # R-A5: what an example rig's Save was for ends with it
        self._save_as_name, self.replace_ask = name, None

    def keep_typed(self, text):
        """R-A4 (review 2026-12-26): what the user types in the open Save as field is kept here as it is typed, so a
        redraw of the field (a run ending in the background, a refused name, any rebuild) shows it again; it is lost
        only when the field closes. The Replace question stays: it names its own file."""
        if self._save_as_name is not None:
            self._save_as_name = str(text)
            if self.message == (NAME_REFUSED, "err") and name_ok(text):
                self._drop_refusal()

    def _drop_refusal(self):
        """Bug 38 (fix round 2026-12-26): the refusal line goes as soon as the name in the field is valid. Its labels
        drawn now (under Save as on the Rig screen and in the Save as window) are hidden in place: drawing the window
        again would take the keyboard from the field the user is typing in."""
        self.message = None
        for w in self.message_lines.values():
            try:
                w.visible = False
            except Exception:                                # noqa: BLE001  (a label of an older drawing, gone)
                pass
        self.message_lines = {}

    @property
    def save_as_default(self) -> str:
        """D5 (fix round 2026-12-25): the Save as field starts with the rig's name as the screen shows it (the file
        name: core/rig_words.rig_display_name); before, the name stored inside the file, which can differ from the
        file name. Owner, message 8 (2026-12-26): "The "Save as" field starts with the name shown on the screen,
        without "_copy"." (a name that exists is asked about first: Replace / Cancel, C2)."""
        return RGW.rig_display_name(self.state)

    def open_save_as(self, then=None):
        """The Save as field (window) opens, starting with the shown name: by Save as..., and in place of Save when an
        example rig is open (owner, message 8, 2026-12-26: "Example rigs: when the user chooses Save, also inside a
        question such as "Save and start", open "Save as" instead, so that Save never fails there. After saving under a
        new name, go on with what the user wanted. Cancel changes nothing."): the Rig screen's Save (_save), and the
        questions' Save and "Save and start" (ui/question.example_save_as). `then`: what that Save was for, done
        after the Save as saved (open the other rig, close the app, start the run); its Cancel, Esc, another screen
        or a rig change drop it (the save_as_name setter)."""
        self.save_as_name = self.save_as_default
        self._then = then
        self._rebuild()

    def _close_save_as(self):
        """The Save as field closes (another rig opened; its Cancel does the same inline; Esc, another screen or a rig
        change in the redesign's question window, D6): the Replace question closes with it (review fix M2,
        2026-12-25). Nothing is written."""
        self.save_as_name = None                            # clears the question too (the property above)
        self._rebuild()

    def _on_rig_event(self, e):
        """Review fix M2 (2026-12-25): another rig opened (or the open rig's saved file opened again from the Rigs
        list): the Save as field and its Replace question belong to the rig that was open; both close.
        Bug 37 (fix round 2026-12-26): so does the line of an earlier Save or Save as ("Saved rig mine", "Saved as rig
        my_rig", "Not saved: ..."): it was about the rig that was open, so the Rig screen of the rig opened now never
        shows it (also when the open question's Save -> Save as saved the old rig and then opened the asked one)."""
        if e.kind == "rig" and e.detail.get("action") == "open":
            self.message = None
            if self.save_as_name is not None or self.replace_ask is not None:
                self._close_save_as()

    def _rebuild(self):
        self.state._emit("display", rig_view=True)          # the Rig screen's panel is drawn again (views.Inspector):
        if self.state.step != "Rig":                        # its buttons show or hide the Save as window. Another
            from .ui import rig_screen                      # screen has no Rig panel: shown or hidden here (R-A5: an
            rig_screen.save_as_shown(self)                  # example rig's Save in a question, over any screen)

    def _save(self):
        from .core.state import is_example_rig
        if is_example_rig(self.state.rig_path):            # owner, message 8 (R-A5): an example rig is never saved
            self.open_save_as()                             # (D5): Save as opens instead, so this Save never fails
            return
        try:
            p = self.state.save()
            self.message = (RGW.saved_text(p.name, False, RGW.developer(self.state)), "ok")
        except Exception as e:                              # noqa: BLE001
            self.message = (RGW.not_saved_text(e, RGW.developer(self.state)), "err")
        self._rebuild()

    def _save_as(self, name, replace: bool = False):
        typed, name = name or "", (name or "").strip()
        if not name_ok(name):
            self.keep_typed(typed)                           # R-A4: the refused name stays in the field
            self.message = ("Name: lowercase letters, digits and '_'", "err"); self._rebuild(); return
        if self.message == (NAME_REFUSED, "err"):            # Bug 38: a valid name ends the refusal (also under the
            self._drop_refusal()                             # Replace question of a name that exists)
        target = repo_root() / "workspace" / "rigs" / f"{name}.rig.json"
        if target.exists() and not replace:                 # C2 (2026-12-25): Replace / Cancel first
            self.save_as_name, self.replace_ask = name, (name, target)   # this order: setting the name clears the question
            self._rebuild(); return
        self.replace_ask = None
        old, then = self.state.rig.name, None
        try:
            self.state.rig.name = name
            p = self.state.save(target)
            then = self._then                                     # R-A5: what an example rig's Save was for
            self.save_as_name = None                              # M2: the field closes, its question with it
            self.message = (RGW.saved_text(p.name, True, RGW.developer(self.state)), "ok")   # after: R-A7
        except Exception as e:                              # noqa: BLE001
            self.state.rig.name = old                       # P20: a failed Save as leaves the rig's name as it was
            self.message = (RGW.not_saved_text(e, RGW.developer(self.state)), "err")
        self._rebuild()
        if then is not None:                                # saved under the new name: go on (R-A5)
            then()
