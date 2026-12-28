"""The keyboard shortcut overlay (F1, or the keyboard button in the top bar). Built from ``core/shortcuts.SHORTCUTS``,
the same table the hotkeys are registered from, so the list cannot drift from what the keys do. Style names only
(``ui/theme.py``)."""
from __future__ import annotations

from typing import Callable

import omni.ui as ui

from ..core import shortcuts as K
from . import theme
from . import widgets as W

TITLE = "Keyboard shortcuts"
# The typing rule above the rows, shown only while the shortcuts are on (2026-12-26). Esc cancels a question and closes
# this help also while a field is being edited, and in the Layout window it leaves that window's field first (review
# B2 / B11; core/shortcuts.Commands._in_front). Bug 40 (second round): Esc closes the Layout window also while a field
# behind it is being edited, and a window in front takes the keys (D1: "With the help or the Layout window open, keys
# act only on that window"; D6: no key reaches anything behind a question). Bug 12 (2026-12-27, owner message 21 point
# 2: "The help, the hints in the list and the guide must say exactly this"): LIST_RULE is the owner's point 1; the
# list opens with its keys working and no key typed in its search box reaches the list (ui/hotkeys.py).
TYPING_RULE = ("While you type in a field, only the shortcuts marked 'also while typing' run; Delete, arrows, Enter, "
               "Esc and Ctrl+Z stay with the field.")
LIST_RULE = ("The sensor list opens with Up, Down, Enter and Esc working. To search, click in the search box and type. "
             "While the cursor is in the box, choose a result with the mouse. The first Esc ends the typing; after that "
             "the keys work on the filtered list.")
ESC_RULE = ("Esc still cancels a question or closes this help or the Layout window; in a field of the Layout window it "
            "leaves the field first.")
FRONT_RULE = "With a question open, only Esc works; with this help or the Layout window open, only Esc and F1 work."


def typing_rule() -> str:
    """The help's typing rule, the sensor list's keys and the exceptions. Shown only while the shortcuts are on: in
    Developer mode no shortcut runs (ui/hotkeys.py; review B8 and the lead's bug 4, 2026-12-26), and the help's first
    line says the shortcuts are off."""
    return " ".join([TYPING_RULE, LIST_RULE, ESC_RULE, FRONT_RULE])


class HelpOverlay:
    def __init__(self, developer: Callable[[], bool] = lambda: False):
        self.win = ui.Window(TITLE, width=560, height=600, visible=False,
                             flags=ui.WINDOW_FLAGS_NO_DOCKING | ui.WINDOW_FLAGS_NO_COLLAPSE)
        self.win.frame.style = theme.style()
        self._built = False
        self._developer = developer
        self._built_dev = None                          # the Developer mode the list was built for

    @property
    def open(self) -> bool:
        return bool(self.win.visible)

    def toggle(self):
        self.win.visible = not self.win.visible
        if self.win.visible and (not self._built or self._built_dev != bool(self._developer())):
            self.build()

    def close(self):
        self.win.visible = False

    def build(self):
        self._built = True
        self._built_dev = dev = bool(self._developer())
        self.win.frame.clear()
        with self.win.frame:
            with ui.ZStack():
                ui.Rectangle(name="panel")
                with ui.ScrollingFrame(horizontal_scrollbar_policy=ui.ScrollBarPolicy.SCROLLBAR_ALWAYS_OFF):
                    with ui.HStack(height=0):
                        ui.Spacer(width=theme.SPACE["s4"])
                        with ui.VStack(height=0, spacing=theme.SPACE["s1"]):
                            # UI pass step D (3.1 a): the title is the window's own (its title bar), shown once
                            ui.Spacer(height=theme.SPACE["s3"])
                            if dev:                     # no key reaches a hotkey there (ui/hotkeys.py, user 2026-12-25)
                                ui.Label("Developer mode is on: these keyboard shortcuts are off. Turn Developer mode "
                                         "off to use them.", name="body", word_wrap=True)
                            else:                       # the typing rule: only while the shortcuts are on (2026-12-26)
                                ui.Label(typing_rule(), name="muted", word_wrap=True)     # its exceptions: above
                            ui.Spacer(height=theme.SPACE["s2"])
                            for (keys, text), sc in zip(K.help_rows(), K.SHORTCUTS):
                                self._row(keys, text, sc.while_typing)
                            # two gaps, as when the empty section of planned shortcuts sat between them (never drawn
                            # since stage 4; removed with audit item 69, 2026-12-27)
                            ui.Spacer(height=theme.SPACE["s3"])
                            ui.Spacer(height=theme.SPACE["s3"])
                            # 2026-12-26 (the lead's bug 3): Esc closes this help only while the shortcuts are on
                            close = "Close" if dev else "Close (Esc)"
                            ui.Button(close, name="secondary", width=0, clicked_fn=self.close)
                            ui.Spacer(height=theme.SPACE["s3"])
                        ui.Spacer(width=theme.SPACE["s4"])

    @staticmethod
    def _row(keys: str, text: str, while_typing: bool):
        # UI pass step B: the row grows with its text (two lines of 18 px text do not fit the 28 px row); the key
        # column keeps the row at 28 px at least
        with ui.HStack(height=0, spacing=theme.SPACE["s3"]):
            with ui.HStack(width=170, height=theme.SIZE["row"]):
                W.chip(keys, "info")
                ui.Spacer()
            ui.Label(text, name="body", word_wrap=True)
            if while_typing:
                ui.Label("also while typing", name="caption", width=0)

    def destroy(self):
        self.win.destroy()
