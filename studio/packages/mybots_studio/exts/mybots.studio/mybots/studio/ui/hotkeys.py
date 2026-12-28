"""Studio keyboard shortcuts in Kit: one action per ``core/shortcuts.SHORTCUTS`` entry (``omni.kit.actions.core``)
and one hotkey per key, filtered to the Studio's own hotkey context (``omni.kit.hotkeys.core``).

Why a context: the Isaac Edit menu binds Ctrl+Z / Ctrl+Y globally to ``omni.kit.commands`` undo / redo
(``/opt/IsaacSim/exts/isaacsim.gui.menu/isaacsim/gui/menu/edit_menu/edit_menu.py:482-496``). Kit looks up a pressed
key in the current context first, then in the hovered window, then globally
(``omni.kit.hotkeys.core-1.4.0+00c488ae/omni/kit/hotkeys/core/trigger.py:108-123``), so with the Studio context
pushed the Studio's shortcuts win.

Isaac Sim's own shortcuts are off in the app, in normal and in Developer mode (user 2026-12-25, step 2 of the bug
round): its File and Edit menus bind Ctrl+S (it wrote Kit's view and render settings into the campus file, and the next
start was refused), Ctrl+N, Ctrl+O, Shift+Delete, H, P, Ctrl+D, Ctrl+G, F2, Space (play) and more, all global, and Kit
runs them even while a text field is being typed in. Kit's own allow list does it: when the setting
``/exts/omni.kit.hotkeys.core/allow_list`` holds key combinations, only those reach any hotkey
(``omni.kit.hotkeys.core-1.4.0+00c488ae/omni/kit/hotkeys/core/trigger.py:95-106``). In normal mode it holds exactly the
Studio's keys, and the Studio context makes the Studio's hotkey win where Isaac uses the same key (Delete, Ctrl+Z, ...).
Developer mode pops the Studio context as before and the allow list holds no key, so no shortcut runs there (the
help says so); text fields still take every key, and the top-bar undo / redo buttons still work. The setting is put
back when the Studio closes; nothing in the Isaac Sim installation or its menus changes.

The context guard (fix round 2026-12-26, the lead's finding in Kit's ``trigger.py:108-125``): a key runs the hotkey of
the context on top of Kit's context stack first, then the hovered window's, then the global one. Another extension can
push its own context on top of the Studio's (omni.curve.manipulator while a curve is edited, omni.kit.tool.measure,
omni.kit.waypoint.core's list window); then Isaac Sim's global hotkeys would run for the keys of the allow list: F1
would try to open a web page, Delete and Ctrl+Z would act on the scene. So the allow list holds the Studio's keys only
while the Studio context is on top of the stack, and no key otherwise. Kit writes the top of the stack into the
setting ``/exts/omni.kit.hotkeys.core/context`` on every push and pop (``context.py:14-41``); the Studio follows that
setting. F1 opens only the Studio's help window, never a web page, in normal and in Developer mode.

Esc for a question while the hotkeys cannot run (fix round 2026-12-26, the lead's addition to D6: "Esc must cancel an
open question also in Developer mode"): in Developer mode the allow list holds no key, so no hotkey runs at all; the
same while another extension's context is on top. The app then reads Esc itself from carb's keyboard events (the way
the Keyboard preview drive reads its keys, ``S/drive_view.py``): Esc pressed while a question is open cancels it
(``Commands.question_escape``, one frame later: never inside the key event, as the question window's own Esc did); no
other key and nothing outside a question. Esc counts as Kit's hotkeys count it: Shift, Ctrl, Alt or Super held make
it another key combination (``omni.kit.hotkeys.core-1.4.0 key_combination.py:63-69``). In normal mode with the app's
context on top the hotkey does it (``Commands.run("escape")``), so a key is never handled twice. The events are never
consumed (the callback returns True, as in ``S/drive_view.py`` and ``ui/camera_move.py``).

The sensor list (fix round 2026-12-27, Bug 12, owner message 21): the list opens with Up, Down, Enter and Esc working;
nothing gives its search box the keyboard (``Commands._open_picker``), so the four keys reach the hotkeys at once.
While a field is being edited Kit keeps every key in that field: no carb key event reaches a subscriber and no hotkey
runs (the lead's probe 1 in Kit, 2026-12-27; Enter and Esc end the typing at their press). So a search starts with a
click in the box, a result is chosen with the mouse while the cursor is in the box, and the first Esc ends the typing;
then the keys work on the filtered list. Every Enter pressed alone while the app's hotkeys run: the rows of the list
shown whole at its key press are read here (``Commands.list_seen``, Bugs 59, 76, 77) and kept for that Enter's
hotkey, which Kit runs only after the next draw.

Nothing is persisted: hotkeys registered by code are not user hotkeys, which are the only ones written to
``/persistent/omni.kit.hotkeys.core/userHotkeys`` (``.../hotkeys/core/storage.py:97-105``), and the Studio runs with
persistent settings off (``packages/mybots_studio/apps/mybots.studio.app.kit:52``).
"""
from __future__ import annotations

from typing import Callable

import carb

from ..core import shortcuts as K

ALLOW_LIST = "/exts/omni.kit.hotkeys.core/allow_list"
CONTEXT_SETTING = "/exts/omni.kit.hotkeys.core/context"   # the top of Kit's hotkey context stack (context.py)
NO_KEY = ["OpenRobotaxi: no keyboard shortcut in Developer mode"]   # matches no key combination: every hotkey is off


class StudioHotkeys:
    def __init__(self, ext_id: str, commands: "K.Commands"):
        self.ext_id = ext_id.split("-")[0] if ext_id else "mybots.studio"
        self.commands = commands
        self.registered = []
        self.pushed = False
        self.ok = False
        self.keys = []                                      # the allow list in normal mode: the Studio's own keys
        self._allow_before = None
        self.active = False                                 # normal mode (set_active(True)); Developer mode: False
        self._ctx_sub = None                                # the watch of Kit's context setting (the context guard)
        self._key_sub = None                                # carb keyboard events: Esc for a question (module doc)
        try:
            import omni.kit.actions.core as A
            import omni.kit.hotkeys.core as H
        except Exception as e:                              # noqa: BLE001  (the buttons still work without hotkeys)
            carb.log_warn(f"[mybots.studio] keyboard shortcuts unavailable: {e}")
            return
        self._A, self._H = A, H
        areg, hreg = A.get_action_registry(), H.get_hotkey_registry()
        if areg is None or hreg is None:
            carb.log_warn("[mybots.studio] keyboard shortcuts unavailable: action or hotkey registry not started")
            return
        flt = H.HotkeyFilter(context=K.CONTEXT)
        for sc in K.SHORTCUTS:
            for i, key in enumerate(sc.keys):
                # Kit keeps one hotkey per action and filter (omni.kit.hotkeys.core Hotkey.id = ext + action + filter,
                # registry.py:643-646 "Duplicated action definition"): a second key of the same shortcut (Ctrl+Y for
                # redo, B5 user 2026-12-23) gets its own action id that runs the same command
                aid = K.action_id(sc, i)
                areg.register_action(self.ext_id, aid, self._runner(sc.action), display_name=f"OpenRobotaxi: {sc.text}",
                                     description=sc.text, tag="OpenRobotaxi")   # D6: shown in the Kit hotkeys / actions window
                hk = hreg.register_hotkey(self.ext_id, H.KeyCombination(key), self.ext_id, aid, filter=flt)
                if hk is None:
                    carb.log_warn(f"[mybots.studio] shortcut {key} ({sc.action}) not registered: {hreg.last_error}")
                else:
                    self.registered.append(hk)
        self.keys = sorted({H.KeyCombination(key).as_string for sc in K.SHORTCUTS for key in sc.keys})
        settings = carb.settings.get_settings()
        self._allow_before = settings.get(ALLOW_LIST)
        self.ok = True
        self.set_active(True)                               # (after our push Kit's context setting exists)
        try:
            import omni.kit.app
            self._ctx_sub = omni.kit.app.SettingChangeSubscription(CONTEXT_SETTING, lambda *_a: self._sync())
        except Exception as e:                              # noqa: BLE001
            carb.log_warn(f"[mybots.studio] hotkey context watch unavailable: {e}")
        self._sync()
        try:
            import carb.input as cin                        # (as cin: a local "carb" would hide the module above)
            import omni.appwindow
            kb = omni.appwindow.get_default_app_window().get_keyboard()
            inp = cin.acquire_input_interface()
            self._key_sub = (inp, kb, inp.subscribe_to_keyboard_events(kb, self._on_key_event))
        except Exception as e:                              # noqa: BLE001
            carb.log_warn(f"[mybots.studio] Esc for a question in Developer mode unavailable: {e}")

    def _allow(self, keys):
        """Only these key combinations reach any Kit hotkey (Isaac Sim's own shortcuts never run in the Studio)."""
        carb.settings.get_settings().set_string_array(ALLOW_LIST, list(keys))

    def _runner(self, action: str) -> Callable:
        def run(*_a, **_k):
            try:
                done = self.commands.run(action)
            except Exception as e:                          # noqa: BLE001  (a shortcut must not stop the Studio)
                carb.log_error(f"[mybots.studio] shortcut {action} failed: {e}")
                return
            if done:
                carb.log_info(f"[mybots.studio] shortcut {action}: {done}")
        return run

    def set_active(self, on: bool):
        """Push (on) or pop (off) the Studio hotkey context; pop only our own entry. On: only the Studio's keys reach a
        hotkey, while the Studio context is on top of Kit's stack (_sync); off (Developer mode): no key does."""
        if not self.ok:
            return
        self.active = bool(on)
        ctx = self._H.get_hotkey_context()
        if on and not self.pushed:
            ctx.push(K.CONTEXT)
            self.pushed = True
        elif not on and self.pushed:
            if ctx.get() == K.CONTEXT:
                ctx.pop()
                self.pushed = False
            else:
                carb.log_warn("[mybots.studio] hotkey context: another context is on top; the OpenRobotaxi hotkey context stays")
        self._sync()

    def _on_top(self) -> bool:
        return self._H.get_hotkey_context().get() == K.CONTEXT

    def _sync(self):
        """The context guard (module docstring): the Studio's keys while normal mode is on and the Studio context is
        on top of Kit's context stack; no key otherwise."""
        if not self.ok:
            return
        self._allow(self.keys if self.active and self._on_top() else NO_KEY)

    def _on_key_event(self, e, *_a):
        """A carb keyboard event (module doc: Esc for a question; the sensor list). Only a key pressed without Shift,
        Ctrl, Alt or Super. While no hotkey of the app can run (Developer mode, or another context on top): Esc,
        Commands.question_escape one frame later. While they run: every Enter, the rows shown whole now, at its key
        press (Commands.list_seen, kept for that Enter's hotkey; Bugs 59, 76, 77). Never takes the event from anyone
        else."""
        try:
            import carb.input as cin
            held = (int(cin.KEYBOARD_MODIFIER_FLAG_SHIFT) | int(cin.KEYBOARD_MODIFIER_FLAG_CONTROL)
                    | int(cin.KEYBOARD_MODIFIER_FLAG_ALT) | int(cin.KEYBOARD_MODIFIER_FLAG_SUPER))
            if not (self.ok and self.commands is not None and e.type == cin.KeyboardEventType.KEY_PRESS
                    and not int(e.modifiers) & held):
                return True
            from ..views import defer
            if not (self.active and self._on_top()):
                if e.input == cin.KeyboardInput.ESCAPE:
                    defer(self._question_escape)
                return True
            # Bugs 59, 76, 77: the rows shown whole at an Enter's key press, for the Enter hotkey (Commands.list_seen
            # keeps it for that Enter)
            if e.input == cin.KeyboardInput.ENTER:
                self.commands.list_seen()
        except Exception as ex:                             # noqa: BLE001  (a key must not stop the Studio)
            carb.log_error(f"[mybots.studio] key for the question or the sensor list failed: {ex}")
        return True

    def _question_escape(self):
        try:
            done = self.commands.question_escape()
        except Exception as ex:                             # noqa: BLE001
            carb.log_error(f"[mybots.studio] Esc for the question failed: {ex}")
            return
        if done:
            carb.log_info(f"[mybots.studio] Esc (shortcuts off): {done}")

    def destroy(self):
        if not self.ok:
            return
        if self._key_sub is not None:
            inp, kb, sub = self._key_sub
            self._key_sub = None
            try:
                inp.unsubscribe_to_keyboard_events(kb, sub)
            except Exception as e:                          # noqa: BLE001
                carb.log_warn(f"[mybots.studio] keyboard events not unsubscribed: {e}")
        self._ctx_sub = None                                # the watch ends (omni.kit.app: unsubscribed when dropped)
        self.set_active(False)
        try:                                                # the allow list as it was before the Studio
            settings = carb.settings.get_settings()
            if self._allow_before:
                settings.set_string_array(ALLOW_LIST, list(self._allow_before))
            else:
                settings.destroy_item(ALLOW_LIST)
        except Exception as e:                              # noqa: BLE001
            carb.log_warn(f"[mybots.studio] hotkey allow list not put back: {e}")
        try:
            hreg = self._H.get_hotkey_registry()
            for hk in self.registered:
                hreg.deregister_hotkey(hk)
            self._A.get_action_registry().deregister_all_actions_for_extension(self.ext_id)
        except Exception as e:                              # noqa: BLE001
            carb.log_warn(f"[mybots.studio] shortcuts not fully removed: {e}")
        self.registered = []
        self.ok = False


class StudioShortcutHooks:
    """The UI hooks ``core/shortcuts.Commands`` calls, on the running extension (missing parts are skipped)."""

    def __init__(self, ext):
        self.ext = ext
        rc = getattr(ext, "run_controller", None)           # Bug 11: the preview drive's keys stop while a window is
        if rc is not None:                                  # in front (built before the shortcuts, _build_hotkeys)
            rc.window_in_front = self.window_in_front

    def window_in_front(self) -> bool:
        """A question, the help or the Layout window is open: keys act only on that window (D1, D6)."""
        return bool(self.question_open() or self.help_open() or self.layout_open())

    def focus_filter(self):
        from ..views import defer
        mt = self.ext.mount_table
        if mt is not None:
            defer(mt.focus_filter)                           # after a screen change has rebuilt the table

    def table_order(self):
        mt = self.ext.mount_table
        return mt.order() if mt is not None else []

    def picker_move(self, delta: int):
        if self.ext.sensor_settings is not None:
            self.ext.sensor_settings.picker_move(delta)

    def picker_choose(self, seen=None) -> bool:
        return bool(self.ext.sensor_settings is not None and self.ext.sensor_settings.picker_choose(seen))

    def picker_seen(self):
        """Bug 59: the sensor list's rows shown whole on the screen now (None: no settings panel)."""
        ss = self.ext.sensor_settings
        return ss.picker_seen() if ss is not None else None

    def picker_shown(self) -> bool:
        """The sensor list is on screen: the right panel shown and the list built there for the selected mount."""
        ss = self.ext.sensor_settings
        return bool(ss is not None and self.panel_shown("right") and ss.list_shown())

    def panel_shown(self, side: str) -> bool:
        """A side panel's content is on screen (not collapsed, not hidden while it opens or closes)."""
        lay = self.ext.layout
        return True if lay is None else bool(lay.shown(side))

    def show_panel(self, side: str):
        if self.ext.layout is not None:
            self.ext.layout.set_collapsed(side, False)

    def toggle_bottom(self):
        if self.ext.layout is not None:
            self.ext.layout.toggle("bottom")

    def set_tab(self, tab: str):
        if self.ext.bottom_panel is not None:
            self.ext.bottom_panel.set_tab(tab)

    def toggle_help(self):
        if self.ext.help_overlay is not None:
            self.ext.help_overlay.toggle()

    def help_open(self) -> bool:
        return bool(self.ext.help_overlay is not None and self.ext.help_overlay.open)

    def close_help(self):
        if self.ext.help_overlay is not None:
            self.ext.help_overlay.close()

    def layout_open(self) -> bool:
        ls = getattr(self.ext, "layout_settings", None)
        return bool(ls is not None and ls.open)

    def close_layout(self):
        ls = getattr(self.ext, "layout_settings", None)
        if ls is not None:
            ls.close()

    def set_view(self, view: str):
        return self.ext.set_view(view)

    def frame_selected(self):
        return self.ext.frame_selected()

    def camera_moving(self) -> bool:
        return bool(self.ext.camera is not None and self.ext.camera.moving)

    def cancel_camera(self):
        if self.ext.camera is not None:
            self.ext.camera.cancel("Esc")

    def question_open(self) -> bool:
        """A question window is shown (``ext.question``, ui/question.py: read-only ``open``); False while the
        extension has none."""
        return bool(getattr(getattr(self.ext, "question", None), "open", False))

    def cancel_question(self):
        q = getattr(self.ext, "question", None)
        if q is not None and getattr(q, "open", False):
            q.cancel()
