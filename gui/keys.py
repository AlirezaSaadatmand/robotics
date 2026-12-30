"""Keyboard helpers shared by the controller panels (Member 4, GUI).

Shortcuts are read from the typed character / keysym on Latin keyboard
layouts.  When a non-Latin layout is active (for example Persian), the typed
character is not a Latin letter, so the physical key code is used instead.
This keeps W/A/S/D/... working without asking the user to switch layout.
"""

from __future__ import annotations

import tkinter as tk
from typing import Collection

# Tk state bits for Control, Mod1 (Alt/Command), Mod4 (Super), and Windows Alt.
SHORTCUT_MODIFIERS = 0x0004 | 0x0008 | 0x0040 | 0x20000


def _x11_letter_keycodes() -> dict[int, str]:
    """X11/evdev key codes of the letter keys on a standard keyboard."""
    keycodes: dict[int, str] = {}
    for first_code, row in ((24, "qwertyuiop"), (38, "asdfghjkl"), (52, "zxcvbnm")):
        for offset, letter in enumerate(row):
            keycodes[first_code + offset] = letter
    return keycodes


_PHYSICAL_KEYCODES = {
    "x11": _x11_letter_keycodes(),
    # Windows virtual-key codes of letters equal the upper-case ASCII code.
    "win32": {ord(letter.upper()): letter for letter in "abcdefghijklmnopqrstuvwxyz"},
}


def physical_key_map(widget: tk.Misc) -> dict[int, str]:
    """Return the key-code -> letter map for the running windowing system."""
    try:
        windowing_system = str(widget.tk.call("tk", "windowingsystem"))
    except tk.TclError:
        windowing_system = ""
    return dict(_PHYSICAL_KEYCODES.get(windowing_system, {}))


def event_key(event, physical_keys: dict[int, str], wanted: Collection[str]) -> str:
    """Return the lower-case shortcut letter for a Tk key event.

    ``wanted`` is the set of letters the caller handles.  A printable Latin
    character that is not wanted is returned unchanged (it is simply not a
    shortcut).  Non-Latin characters fall back to the physical key code.
    """
    char = getattr(event, "char", "") or ""
    keysym = getattr(event, "keysym", "") or ""
    for candidate in (char.lower(), keysym.lower()):
        if candidate in wanted:
            return candidate
    if len(char) == 1 and char.isascii() and char.isprintable():
        return char.lower()
    physical = physical_keys.get(getattr(event, "keycode", None))
    if physical is not None:
        return physical
    return keysym.lower() or char.lower()


def is_text_widget(widget) -> bool:
    """True for widgets where typed letters must not trigger shortcuts."""
    return isinstance(widget, (tk.Entry, tk.Text, tk.Spinbox))


__all__ = [
    "SHORTCUT_MODIFIERS",
    "event_key",
    "is_text_widget",
    "physical_key_map",
]
