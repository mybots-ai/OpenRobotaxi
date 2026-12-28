"""The one question in front of the app (owner rules D3-D6, 2026-12-25; fix round, writer A).

"In all these questions, Esc means "Cancel". Enter alone never chooses "Don't save" or "Replace". No key reaches
anything behind the question." A question is drawn in one modal omni.ui window (WINDOW_FLAGS_MODAL with the flags of
Kit's own prompts: omni.kit.hotkeys.window warning_window.py, omni.kit.window.file prompt_ui.py): while it is shown
the mouse cannot reach the app behind it. The extension keeps the one object as ``ext.question``:

- ``open`` (read only): True while a question is shown;
- ``cancel()``: what the shown question's Cancel does (nothing when none is shown).

The keyboard shortcuts (core/shortcuts.py, ui/hotkeys.py: writer B) do nothing while ``open`` is True, except Esc,
which calls ``cancel()``. The window itself binds no key (the screen code listens to no keys:
tests/unit/test_sensors_not_in_v020.py), so Enter never chooses an answer, only a click on a button does; in
Developer mode, where the shortcuts are off, a question is answered with its buttons. A text field in a question
(the Save as name) takes typing as any field.

The questions (``key``): "open" (views.LeftPanel: another rig would replace unsaved changes: Save / Don't save /
Cancel), "close" (extension: the app closes with unsaved changes: Save / Don't save / Cancel), "start" (Drive and
Calibration: the rig must be saved first: Save and start / Cancel), "save_as" (rig_view.RigView: the Save as name,
and Replace / Cancel when that name exists) and "delete" (recordings_view: Move to trash / Delete permanently).

A question belongs to the moment it was asked: it ends when it is answered or cancelled, when the screen changes and
when the rig changes under it (an edit, undo / redo, another rig opened), so its answer never applies to later edits.
One question at a time: a new one cancels the one shown. The owner of a question draws its content (the texts and
buttons of the inline rows it replaces) in ``draw``; it is built in the window one frame later (never inside the
click that asked it: the Container::clear-in-a-click rule of S/views.py).
"""
from __future__ import annotations

from typing import Callable, Optional

import omni.ui as ui

from . import theme

WIDTH = 460                     # px: a panel's content (ui/fit.py CONTENT_PX, 408) and the window's own margins
ENDING_RIG_ACTIONS = ("assign", "rate", "remove", "rename", "restore", "open")   # AppState "rig" events: the rig changed


class Question:
    def __init__(self):
        self.window = None
        self.key: Optional[str] = None
        self._draw: Optional[Callable[[], None]] = None
        self._cancel: Optional[Callable[[], None]] = None
        self._pending: Optional[Callable[[], bool]] = None
        self._gen = 0
        self.save_as: Optional[Callable] = None              # R-A5: opens the Save as window (example_save_as below)

    @property
    def open(self) -> bool:
        """True while a question is shown (asked and not yet answered or cancelled)."""
        return self.key is not None

    def attach(self, state):
        """Follow the app state: another screen or a rig change ends the shown question (D6)."""
        state.subscribe(self._on_event)

    def show(self, key: str, draw: Callable[[], None], cancel: Callable[[], None],
             pending: Optional[Callable[[], bool]] = None):
        """Show question `key`. `draw()` builds its content; `cancel()` is what its Cancel does (Esc, ``cancel()``,
        another screen, a rig change). `pending()` (optional): False once the owner's own state says the question is
        over (then it is hidden at the next state event). Shown again with the same key (its owner was rebuilt): drawn
        again with the new content."""
        if self.key is not None and self.key != key:
            self.cancel()
        self.key, self._draw, self._cancel, self._pending = key, draw, cancel, pending
        self._gen += 1
        gen = self._gen
        from ..views import defer
        defer(lambda: self._build(gen))

    def hide(self, key: Optional[str] = None):
        """Close the question (an answer was chosen, or its owner has none any more); `key`: only that question."""
        if key is not None and key != self.key:
            return
        self.key = self._draw = self._cancel = self._pending = None
        self._gen += 1
        if self.window is not None:
            self.window.visible = False

    def cancel(self, key: Optional[str] = None):
        """What the shown question's Cancel does; nothing when no question (or another than `key`) is shown."""
        if self.key is None or (key is not None and key != self.key):
            return
        fn = self._cancel
        self.hide()
        if fn is not None:
            fn()

    def destroy(self):
        self.key = self._draw = self._cancel = self._pending = self.save_as = None
        if self.window is not None:
            self.window.destroy()
            self.window = None

    # ------------------------------------------------------------------ inside
    def _on_event(self, e):
        if self.key is None:
            return
        if self._pending is not None and not self._pending():
            self.hide()
        elif e.kind == "step" or (e.kind == "rig" and e.detail.get("action") in ENDING_RIG_ACTIONS):
            self.cancel()

    def _build(self, gen: int):
        if gen != self._gen or self.key is None:
            return
        win = self._ensure_window()
        win.frame.clear()
        with win.frame:
            with ui.ZStack(height=0):
                ui.Rectangle(name="popup")
                with ui.HStack(height=0):
                    # 4 px at the sides: the content (a warn box with its own 12 px inset, the buttons) also fits the
                    # narrowest right page (295 px at 1420x686), where it was drawn before and where the offline
                    # layout checks (tests/unit/test_ui_panel_width.py, test_ui_pass_d d14f / d16c) measure it
                    ui.Spacer(width=theme.SPACE["s1"])
                    with ui.VStack(height=0, spacing=theme.SPACE["s2"]):
                        ui.Spacer(height=theme.SPACE["s2"])
                        self._draw()
                        ui.Spacer(height=theme.SPACE["s2"])
                    ui.Spacer(width=theme.SPACE["s1"])
        win.visible = True

    def _ensure_window(self):
        if self.window is None:
            flags = (ui.WINDOW_FLAGS_MODAL | ui.WINDOW_FLAGS_NO_TITLE_BAR | ui.WINDOW_FLAGS_NO_RESIZE
                     | ui.WINDOW_FLAGS_NO_MOVE | ui.WINDOW_FLAGS_NO_SCROLLBAR | ui.WINDOW_FLAGS_NO_COLLAPSE
                     | ui.WINDOW_FLAGS_NO_DOCKING)
            self.window = ui.Window("###mybots_studio_question", width=WIDTH, height=0, visible=False, flags=flags,
                                    auto_resize=True, padding_x=0, padding_y=0)
            self.window.frame.style = theme.style()
            self.window.set_visibility_changed_fn(self._visibility)
        return self.window

    def _visibility(self, visible: bool):
        """The window hidden by anything but an answer (hide() clears the key first): the question ends as with
        Cancel, so it never stays asked without being seen."""
        if not visible and self.key is not None:
            self.cancel()


QUESTION = Question()                                       # the extension's ``self.question``


# ---------------------------------------------------------------------------------------------- D3: closing
def unsaved_close(state, on_save: Callable[[], None], on_discard: Callable[[], None], message: Optional[str] = None):
    """D3: the content of the close question (extension._on_quit): unsaved rig changes when the app closes. The
    labels are core/rig_words.UNSAVED_BUTTONS; `message`: why the last Save did not save."""
    from ..core.rig_words import SAVE_BLOCKED_TEXT, UNSAVED_BUTTONS, developer, rig_display_name, unsaved_close_lines
    from . import widgets as W
    W.warn_box(unsaved_close_lines(rig_display_name(state), developer(state), state.rig_path), "warning")
    with ui.HStack(height=theme.SIZE["control"], spacing=theme.SPACE["s2"]):
        theme.dim_if_unavailable(ui.Button("Save", name="primary", width=80, enabled=not state.errors,
                                           clicked_fn=on_save))
        ui.Button(UNSAVED_BUTTONS[1], name="secondary", width=0, clicked_fn=on_discard)   # "Don't save": as wide as its text (84 px)
        ui.Button("Cancel", name="secondary", width=0, clicked_fn=lambda: QUESTION.cancel("close"))
        ui.Spacer()
    if state.errors:                                         # R-A6: why Save is dimmed
        ui.Label(SAVE_BLOCKED_TEXT, name="error", word_wrap=True, height=0)
    if message:
        ui.Label(message, name="error", word_wrap=True, height=0)


# ---------------------------------------------------------------------------------------------- example rigs: Save as
def example_save_as(state, then: Optional[Callable[[], None]] = None) -> bool:
    """Owner, message 8 (2026-12-26): "Example rigs: when the user chooses Save, also inside a question such as "Save
    and start", open "Save as" instead, so that Save never fails there. After saving under a new name, go on with what
    the user wanted. Cancel changes nothing." The questions' Save (open, close) and "Save and start" call this first:
    with an example rig open (core/state.is_example_rig: never written, D5) the Save as window opens
    (``QUESTION.save_as``: rig_view.RigView.open_save_as, set by the extension) and True is returned; `then` (what the
    Save was for) runs after the Save as saved, and its Cancel drops it. False: not an example rig (or no Save as
    window), the caller saves as before; AppState.save still refuses an example rig (the last guard)."""
    from ..core.state import is_example_rig
    if QUESTION.save_as is None or not getattr(state, "rig_path", None) or not is_example_rig(state.rig_path):
        return False
    QUESTION.save_as(then)
    return True


# ---------------------------------------------------------------------------------------------- D4: save first
def save_first(state, start: Callable, what: str) -> Callable:
    """D4 (owner rule 2026-12-25): "Starting a calibration run or a drive never writes the user's rig file without
    asking. If the rig must be saved first, ask "Save and start" or "Cancel". If a run only uses its own copy of the
    rig, leave it as it is." Returns what a Start calls in place of `start` (the controller's own start, which saves
    an unsaved rig after its own refusal checks, then starts). Decided at the click (the button's label is built
    earlier and can be stale): a saved rig, or a start with a recording's own rig copy (Recordings' Re-run: override
    "rig"), starts at once; an unsaved rig gets the question first, and only "Save and start" starts (and saves)."""
    def go(args, kw):
        QUESTION.hide("start")
        if example_save_as(state, lambda: start(*args, **kw)):     # an example rig: Save as first, then the start
            return
        start(*args, **kw)

    def gated(*args, **kw):
        override = args[0] if args else kw.get("override")
        if (override or {}).get("rig") or not state.dirty:
            return start(*args, **kw)
        QUESTION.show("start", lambda: _save_first_question(state, what, lambda: go(args, kw)), lambda: None)
    return gated


def _save_first_question(state, what: str, go: Callable[[], None]):
    from ..core.rig_words import START_BUTTONS, developer, rig_display_name, save_first_lines
    from ..core.state import is_example_rig
    from . import widgets as W
    W.warn_box(save_first_lines(rig_display_name(state), what, developer(state), state.rig_path,
                                example=bool(state.rig_path) and is_example_rig(state.rig_path)), "warning")
    with ui.HStack(height=theme.SIZE["control"], spacing=theme.SPACE["s2"]):
        ui.Button(START_BUTTONS[0], name="primary", width=0, clicked_fn=go)                # "Save and start"
        ui.Button("Cancel", name="secondary", width=0, clicked_fn=lambda: QUESTION.cancel("start"))
        ui.Spacer()
