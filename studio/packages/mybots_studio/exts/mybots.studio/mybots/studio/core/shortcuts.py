"""Keyboard shortcuts of the Studio (docs/ui/UI_REDESIGN_PROTOTYPE.md section 4): the one table the hotkey
registration (``ui/hotkeys.py``) and the help overlay (``ui/help_overlay.py``) are built from, and the commands they
run. Pure: no omni import, unit-tested offline (tests/unit/test_ui_shortcuts.py).

Kit's hotkey trigger reads carb's key presses
(``omni.kit.hotkeys.core-1.4.0+00c488ae/omni/kit/hotkeys/core/trigger.py:69, 95-106``: it subscribes to carb input and
never consumes the event; in the real app no key event reaches it while a text field is being edited: the lead's
probe 1 in Kit, 2026-12-27). The Studio tracks its own text fields (``EditFocus``) and, while one is being edited,
runs only the shortcuts marked ``while_typing``: Delete, arrows, Enter, Esc and Ctrl+Z stay with the field. Esc
still cancels a question or closes the help or the Layout window; in the Layout window it leaves that window's field
first (review B2 / B11, ``Commands._in_front``). The sensor list (fix round 2026-12-27, Bug 12, owner message 21)
opens with Up, Down, Enter and Esc working: no way of opening it puts the keyboard in its search box. A click in the
box starts a search; while the box is being edited, Kit's field keeps every key, so a result is chosen with the mouse;
the first Esc ends the typing, and the keys then work on the filtered list. A screen change forgets the fields of the
screen it leaves (``Commands._on_state``): Ctrl+1..7 and Ctrl+F also run while typing, and the field they leave is
destroyed without its end_edit.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence, Tuple

CONTEXT = "mybots.studio"                    # the hotkey context the Studio pushes (ui/hotkeys.py)


@dataclass(frozen=True)
class Shortcut:
    action: str                  # action id (registered as mybots.studio::<action>)
    keys: Tuple[str, ...]        # Kit key strings (omni.kit.hotkeys.core KeyCombination, key_combination.py:104-150)
    text: str                    # what it does (help overlay)
    while_typing: bool = False   # also runs while a Studio text field is being edited


SHORTCUTS: Tuple[Shortcut, ...] = (
    Shortcut("undo", ("CTRL+Z",), "Undo the last rig edit (sensor choice, rate, remove, rename)"),
    Shortcut("redo", ("CTRL+SHIFT+Z", "CTRL+Y"), "Redo"),
    Shortcut("focus_filter", ("CTRL+F",), "Focus the mount filter", while_typing=True),
    Shortcut("open_picker", ("CTRL+K",), "Open the sensor picker for the selected mount", while_typing=True),
    # writer C's 3A collapses the left panel by itself (small window, large UI scale); D1: keys act only on what is
    # shown, so the table moves only while it is shown (Commands._move asks panel_shown("left"))
    Shortcut("previous", ("UP",), "Previous mount in the table, when the table is shown (in the open picker: previous "
                                  "sensor)"),
    Shortcut("next", ("DOWN",), "Next mount in the table, when the table is shown (in the open picker: next sensor)"),
    Shortcut("enter", ("ENTER",), "Open the picker / choose the highlighted sensor"),
    # a collapsed right panel (by the user, or by writer C's 3A) hides an open sensor list; D1: a hidden list never
    # reacts, so Esc closes the picker only while it is shown (Commands._escape asks _list_shown)
    Shortcut("escape", ("ESCAPE",), "Close the picker when it is shown, this help or the Layout window; cancel a "
                                    "question"),
    Shortcut("delete", ("DEL",), "Remove the sensor from the selected mount (undo: Ctrl+Z)"),
    Shortcut("screen_1", ("CTRL+1",), "Screen 1: Vehicle", while_typing=True),
    Shortcut("screen_2", ("CTRL+2",), "Screen 2: Sensors", while_typing=True),
    Shortcut("screen_3", ("CTRL+3",), "Screen 3: Coverage", while_typing=True),
    Shortcut("screen_4", ("CTRL+4",), "Screen 4: Rig", while_typing=True),
    Shortcut("screen_5", ("CTRL+5",), "Screen 5: Drive", while_typing=True),
    Shortcut("screen_6", ("CTRL+6",), "Screen 6: Recordings", while_typing=True),
    Shortcut("screen_7", ("CTRL+7",), "Screen 7: Calibration", while_typing=True),
    Shortcut("toggle_bottom", ("CTRL+J",), "Show / collapse the bottom panel", while_typing=True),
    Shortcut("log_tab", ("CTRL+L",), "Bottom panel: Log tab", while_typing=True),
    Shortcut("problems_tab", ("CTRL+P",), "Bottom panel: Problems tab", while_typing=True),
    Shortcut("help", ("F1",), "Show / hide this list of shortcuts", while_typing=True),
    Shortcut("frame_selected", ("F",), "Frame the selected mount (the car when none); any key or mouse button stops the move"),
    Shortcut("view_front", ("ALT+1",), "Front view", while_typing=True),
    Shortcut("view_side", ("ALT+2",), "Side view (right)", while_typing=True),
    Shortcut("view_top", ("ALT+3",), "Top view, with the distance grid in metres", while_typing=True),
    Shortcut("view_3d", ("ALT+4",), "3D view", while_typing=True),
)

VIEW_STEPS = ("Vehicle", "Sensors", "Coverage")           # the screens that show the 3D helpers

BY_ACTION: Dict[str, Shortcut] = {s.action: s for s in SHORTCUTS}


def action_id(sc: Shortcut, i: int) -> str:
    """The Kit action id of key `i` of a shortcut: the action for its first key, `<action>_<key>` for each further key
    (ui/hotkeys.py: Kit refuses a second hotkey on the same action)."""
    return sc.action if i == 0 else f"{sc.action}_{sc.keys[i].lower().replace('+', '_')}"


def key_text(key: str) -> str:
    """'CTRL+SHIFT+Z' -> 'Ctrl+Shift+Z'; 'DEL' -> 'Delete'; 'UP' -> 'Up'."""
    names = {"CTRL": "Ctrl", "SHIFT": "Shift", "ALT": "Alt", "DEL": "Delete", "ESCAPE": "Esc", "ENTER": "Enter",
             "UP": "Up", "DOWN": "Down"}
    return "+".join(names.get(p, p) for p in key.split("+"))


def help_rows() -> List[Tuple[str, str]]:
    """(keys, what it does) for every registered shortcut, in table order."""
    return [(" / ".join(key_text(k) for k in s.keys), s.text) for s in SHORTCUTS]


def all_keys() -> List[str]:
    return [k for s in SHORTCUTS for k in s.keys]


# ------------------------------------------------------------------------------------------------ text-field focus
class EditFocus:
    """Which Studio text fields are being edited (begin_edit / end_edit of their models). A screen that rebuilds and so
    destroys its fields calls ``clear(prefix)``: a destroyed field never sends its end_edit.

    ``defer`` (the Studio sets ``views.defer``): end_edit drops the key ONE FRAME LATER. Kit runs hotkeys from an
    asyncio work queue (``omni.kit.hotkeys.core-1.4.0+00c488ae/omni/kit/hotkeys/core/trigger.py:95-106,136-139``), not
    inside the key event, so the order of the field's end_edit and the queued hotkey for the same key press is UNKNOWN;
    with the drop one frame later, Enter / Esc that end an edit do not also open the picker / close the help (review
    nit; NOT CONFIRMED until a Kit run). A new begin before the deferred drop keeps the key."""

    def __init__(self, defer: Optional[Callable[[Callable[[], None]], None]] = None):
        self._keys = set()
        self._gen: Dict[str, int] = {}
        self.defer = defer

    def begin(self, key: str):
        self._gen[key] = self._gen.get(key, 0) + 1
        self._keys.add(key)

    def end(self, key: str):
        if self.defer is None:
            self._keys.discard(key)
            return
        gen = self._gen.get(key, 0)

        def drop():
            if self._gen.get(key, 0) == gen:              # not begun again meanwhile
                self._keys.discard(key)
        self.defer(drop)

    def clear(self, prefix: str = ""):
        self._keys = {k for k in self._keys if not k.startswith(prefix)} if prefix else set()
        for k in list(self._gen):
            if not prefix or k.startswith(prefix):
                self._gen[k] = self._gen[k] + 1            # a deferred drop of a cleared key does nothing

    def clear_except(self, keep: Sequence[str] = ()):
        """Forget every field but those whose key starts with one of the prefixes `keep` (a screen change:
        ``Commands._on_state``)."""
        keep = tuple(keep)

        def stays(k: str) -> bool:
            return bool(keep) and k.startswith(keep)
        self._keys = {k for k in self._keys if stays(k)}
        for k in list(self._gen):
            if not stays(k):
                self._gen[k] = self._gen[k] + 1            # a deferred drop of a cleared key does nothing

    @property
    def active(self) -> bool:
        return bool(self._keys)

    def has(self, key: str) -> bool:
        """The field `key` is being edited."""
        return key in self._keys

    def editing(self, prefix: str) -> bool:
        """A field whose key starts with `prefix` is being edited."""
        return any(k.startswith(prefix) for k in self._keys)


FOCUS = EditFocus()


def track_field(field, key: str, focus: EditFocus = FOCUS):
    """Follow a text field's editing (its model's begin_edit / end_edit) under `key`. The screen that builds the field
    calls ``focus.clear(<its prefix>)`` when it rebuilds."""
    field.model.add_begin_edit_fn(lambda m, k=key: focus.begin(k))
    field.model.add_end_edit_fn(lambda m, k=key: focus.end(k))
    return field


# Review B1 / B10 (2026-12-26): the fields a screen change does not rebuild: the Layout window's size fields
# (ui/layout.LayoutSettings, track_field(f, f"layout:{side}")). Every other tracked field is built by a part a screen
# change rebuilds (the left, right and bottom panels and the 3D view's overlay, on every "step" event).
LAYOUT_FIELDS = "layout:"
WINDOW_FIELDS = (LAYOUT_FIELDS,)


# ------------------------------------------------------------------------------------------------ commands
class Commands:
    """What each shortcut does, on the AppState and through a few UI hooks (``ui``: any object; a missing hook is
    skipped). Every rig edit goes through an AppState command, so ``UndoRecorder`` records it like a click.

    UI hooks used: focus_filter(), table_order() -> [mount ids as shown], picker_move(delta), picker_choose([seen]),
    picker_seen(), toggle_bottom(), set_tab(tab), toggle_help(), help_open() -> bool, close_help(),
    set_view(view), frame_selected(), camera_moving() -> bool, cancel_camera(), question_open() -> bool,
    cancel_question()."""

    STEPS = ("Vehicle", "Sensors", "Coverage", "Rig", "Drive", "Recordings", "Calibration")
    TABLE_STEPS = ("Sensors", "Coverage")                 # the screens that show the mount table

    def __init__(self, state, undo, ui=None, focus: EditFocus = FOCUS, log: Callable[[str], None] = lambda m: None):
        self.state, self.undo, self.ui, self.focus, self.log = state, undo, ui, focus, log
        self._key_seen = None                             # the rows shown at the last Enter's key press (list_seen)
        subscribe = getattr(state, "subscribe", None)
        if subscribe is not None:
            subscribe(self._on_state)

    def _on_state(self, e):
        """Review B1 / B10 (2026-12-26): a screen change rebuilds the panels, and a field being edited there (Ctrl+1..7
        and Ctrl+F run while typing) is destroyed without its end_edit. Its key stayed: on the next screen the typing
        rule kept the arrows, Enter, Esc, Delete and Ctrl+Z off, and the Drive screen's keys did nothing
        (drive_view.RunController.keys_allowed). So every field but the Layout window's is forgotten here; the new
        screen's builders track their own fields again."""
        if getattr(e, "kind", None) == "step":
            self.focus.clear_except(WINDOW_FIELDS)

    def _hook(self, name):
        return getattr(self.ui, name, None) if self.ui is not None else None

    def _call(self, name, *a):
        fn = self._hook(name)
        return fn(*a) if fn is not None else None

    def run(self, action: str) -> Optional[str]:
        """Run a shortcut. Returns what was done (a short text, for the log and the tests) or None when the shortcut
        does nothing here (wrong screen, nothing selected, a text field is being edited)."""
        sc = BY_ACTION.get(action)
        if sc is None:
            raise KeyError(action)
        # Bugs 59, 76, 77: the rows an Enter's key event read are kept for that Enter only, whether it acts or not
        seen, self._key_seen = (self._key_seen, None) if action == "enter" else (None, self._key_seen)
        front = self._in_front(action)
        if front is not None:
            return front[0]
        if self.focus.active and not sc.while_typing:
            return None
        if action == "enter":
            return self._enter(seen)
        if action.startswith("view_"):
            return self._view(action[5:])
        fn = getattr(self, "_" + (action if not action.startswith("screen_") else "screen"))
        return fn(int(action[7:])) if action.startswith("screen_") else fn()

    def list_seen(self):
        """Bugs 59, 76, 77: the rows of the sensor list shown whole on the screen now (hook picker_seen; None while the
        list is not shown or nothing is known). ui/hotkeys reads it in carb's key event of every Enter, and it is kept
        for that Enter only: the Enter hotkey takes it (run), whether it acts or not. Kit runs the Enter's hotkey only
        after the next draw, which can show the rows otherwise (message 18: "Enter must never choose a row that the
        user could not see when the key was pressed")."""
        self._key_seen = self._call("picker_seen") if self._list_shown() else None
        return self._key_seen

    def question_escape(self) -> Optional[str]:
        """Esc while the app's hotkeys cannot run (Developer mode, or another extension's key context on top of ours;
        ui/hotkeys.StudioHotkeys then sees the key itself): an open question is cancelled, as Esc does in normal mode
        (D6 "In all these questions, Esc means "Cancel""; the lead, 2026-12-26: in Developer mode too). Without a
        question nothing happens: Developer mode keeps no shortcut."""
        if not self._call("question_open"):
            return None
        self._call("cancel_question")
        return "question cancelled"

    # ---- what is in front takes the keys
    def _in_front(self, action: str):
        """(result,) when a window in front took the key, None when the key goes on to the screen behind it.

        A question (ui/question.py, ``ext.question``; the hook says False while there is none): no shortcut acts,
        except Esc, which cancels it (D6, the owner 2026-12-25: "In all these questions, Esc means "Cancel". Enter
        alone never chooses "Don't save" or "Replace". No key reaches anything behind the question.").

        The keyboard help (F1) or the Layout window: the keys act only on that window (D1: "With the help or the
        Layout window open, keys act only on that window."): Esc closes it (the help first when both are open), F1
        shows / hides the help, every other shortcut does nothing. Review B2 (2026-12-26): Esc closes the help whatever
        field behind it is being edited, but while one of the Layout window's own fields is being edited Esc stays
        with that field (the help's typing rule), and the next Esc closes the window. A question: Esc cancels it also
        while its own field (Save as) is being edited (D6; B11)."""
        if self._call("question_open"):
            if action != "escape":
                return (None,)
            self._call("cancel_question")
            return ("question cancelled",)
        help_open, layout_open = bool(self._call("help_open")), bool(self._call("layout_open"))
        if not (help_open or layout_open):
            return None
        if action == "escape":
            if not help_open and self.focus.editing(LAYOUT_FIELDS):
                return (None,)                            # the Layout window's field being edited keeps its Esc
            self._call("close_help" if help_open else "close_layout")
            return ("help closed" if help_open else "layout closed",)
        if action == "help":
            return (self._help(),)
        return (None,)

    # ---- edits (undoable)
    def _undo(self):
        if self.undo is None or not self.undo.can_undo:
            return None
        return f"undo {self.undo.undo()}"

    def _redo(self):
        if self.undo is None or not self.undo.can_redo:
            return None
        return f"redo {self.undo.redo()}"

    def _delete(self):
        st = self.state
        m = st.selected_mount
        if st.step != "Sensors" or not m or st.sensor_on(m) is None:
            return None
        sid = st.sensor_on(m).id
        st.remove(m)
        return f"remove {sid}"

    # ---- mount table
    def _focus_filter(self):
        if self.state.step not in self.TABLE_STEPS:
            self.state.set_step("Sensors")
        # D1 ("Keys act only on what is in front and visible"; fix round 2026-12-26): the mount filter of a collapsed
        # left panel is shown first, as Enter shows a collapsed right panel's list; typing never goes to a hidden field
        if not self._shown("left"):
            self._call("show_panel", "left")
        self._call("focus_filter")
        return "focus filter"

    def _shown(self, side: str) -> bool:
        """The panel `side` is on screen (hook panel_shown; without the hook: shown)."""
        return self._call("panel_shown", side) is not False

    def _list_shown(self) -> bool:
        """The selected mount's sensor list is on screen: the Sensors screen, the list open, and the hook picker_shown
        (the right panel shown, the list built there for the selected mount). D1, the owner 2026-12-25: "Keys act only
        on what is in front and visible. A hidden list never reacts." """
        st = self.state
        return st.step == "Sensors" and bool(st.picker_open) and self._call("picker_shown") is not False

    def _move(self, delta: int):
        st = self.state
        if self._list_shown():
            self._call("picker_move", delta)
            return f"picker {delta:+d}"
        # D1: "When no sensor list is visible, Up and Down move in the mount table" - when the table is on screen
        if st.step not in self.TABLE_STEPS or not self._shown("left"):
            return None
        order = list(self._call("table_order") or [])
        nxt = neighbour(order, st.selected_mount, delta)
        if nxt is None or nxt == st.selected_mount:
            return None
        st.select(nxt)
        return f"select {nxt}"

    def _previous(self):
        return self._move(-1)

    def _next(self):
        return self._move(+1)

    # ---- picker
    def can_pick(self) -> bool:
        """The selected mount's sensor list can be opened: the Sensors screen, a camera or lidar mount selected. Since
        C3 (user 2026-12-23) a radar mount or an ultrasonic head draws no list (ui/sensor_settings._body shows its own
        greyed-out type as a label). Review B6 (2026-12-26): so there Ctrl+K changes nothing, the same rule as Enter
        (D1 "On a radar or ultrasonic mount, Enter changes nothing"); f400f11 marked the list open unseen (Esc then
        did nothing, and the next camera or lidar mount showed its list unasked)."""
        return self.state.step == "Sensors" and self._has_choices()

    def _open_picker(self):
        """Show the selected mount's sensor list. D1: "With the right panel collapsed and a camera or lidar mount
        selected, Enter opens the right panel and shows the sensor list, without changing the sensor." Bug 12 (owner
        message 21): the keyboard stays out of the list's search box, so Up, Down, Enter and Esc work at once; a
        click in the box starts a search."""
        if not self.can_pick():
            return None
        if not self._shown("right"):
            self._call("show_panel", "right")
        if not self.state.picker_open:
            self.state.set_picker(True)
        return "picker open"

    def _has_choices(self) -> bool:
        """The selected mount takes a sensor type of this version (a camera or lidar mount). A radar mount or an
        ultrasonic head has nothing to choose (mybots_runtime.rig.sensor_types.picker_types: no type there in v0.2.0;
        no sensor list is drawn there, C3, user 2026-12-23)."""
        from mybots_runtime.rig import sensor_types
        m = self.state.selected_mount
        return bool(m) and bool(sensor_types.picker_types(self.state.picker_type(m)))

    def _enter(self, seen=None):
        """Enter. On the shown list: choose the highlighted sensor by the rows shown whole at the key press (message
        18): `seen`, the reading the Enter's own key event kept (list_seen; Bugs 76, 77; run hands it over).
        Elsewhere: show the list (D1)."""
        if self._list_shown():
            return "choose" if self._call("picker_choose", *(() if seen is None else (seen,))) else None
        if not self._has_choices():                       # D1: "On a radar or ultrasonic mount, Enter changes nothing."
            return None                                   # (Ctrl+K the same: can_pick, review B6)
        return self._open_picker()                        # a hidden list is shown, never chosen from

    def _escape(self):
        if self._call("camera_moving"):
            self._call("cancel_camera")
            return "camera move stopped"
        if self._list_shown():                            # a hidden list never reacts (D1); help / Layout: _in_front
            self.state.set_picker(False)
            return "picker closed"
        return None

    # ---- screens, panels, help
    def _screen(self, i: int):
        if not 1 <= i <= len(self.STEPS):
            return None
        self.state.set_step(self.STEPS[i - 1])
        return f"screen {self.STEPS[i - 1]}"

    def _toggle_bottom(self):
        self._call("toggle_bottom")
        return "bottom panel"

    def _log_tab(self):
        self._call("set_tab", "log")
        return "log tab"

    def _problems_tab(self):
        self._call("set_tab", "problems")
        return "problems tab"

    def _help(self):
        self._call("toggle_help")
        return "help"

    # ---- 3D view
    def _view(self, view: str):
        if self.state.step not in VIEW_STEPS:
            return None
        done = self._call("set_view", view)
        return f"view {view}" if done else None

    def _frame_selected(self):
        if self.state.step not in VIEW_STEPS:
            return None
        done = self._call("frame_selected")
        return f"frame {done}" if done else None


def neighbour(order: Sequence[str], current: Optional[str], delta: int) -> Optional[str]:
    """The mount `delta` rows away from `current` in the table's shown order (clamped at the ends). With nothing
    selected (or the selection filtered out), Down starts at the first row and Up at the last."""
    if not order:
        return None
    if current not in order:
        return order[0] if delta > 0 else order[-1]
    i = max(0, min(len(order) - 1, list(order).index(current) + int(delta)))
    return order[i]
