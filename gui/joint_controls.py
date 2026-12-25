"""WASD joint controller sidebar for the UR5 simulator (forward kinematics).

Controls:
    - ``W`` / ``S``: jog the active joint positive / negative; hold for smooth
      continuous motion
    - ``A`` / ``D``: select the previous / next joint
    - ``R``: reset the robot and controller to the home configuration
    - Per-joint sliders: drag to set a joint goal directly
    - Step selector: choose the angle applied by one ``W`` / ``S`` tap

The same actions are available as clickable on-screen buttons (W/S buttons
also support press-and-hold).  Joint rows can be clicked to select a joint.

Shortcuts also work when a non-Latin keyboard layout (for example Persian) is
active: the physical W/A/S/D/R keys are recognized by their key codes on X11
and Windows.

The public interface (constructor arguments, ``bind_keys``,
``update_joint_angles``, ``reset`` and the ``on_jog(index, delta_rad)`` /
``on_reset()`` callbacks) is unchanged, so ``simulation/simulator.py`` works
without modification.  Sliders reuse ``on_jog`` by sending the difference
between the requested and the current goal angle.
"""

from __future__ import annotations

import math
import tkinter as tk
from tkinter import ttk
from typing import Callable, Sequence

# Tk state bits for Control, Mod1 (Alt/Command), Mod4 (Super), and Windows Alt.
_SHORTCUT_MODIFIERS = 0x0004 | 0x0008 | 0x0040 | 0x20000

# Press-and-hold jog timing.
_HOLD_DELAY_MS = 280
_HOLD_INTERVAL_MS = 50
_RELEASE_GRACE_MS = 120

# Negative font sizes are pixel sizes, independent of display DPI scaling, so
# the sidebar layout stays predictable.  Sizes are chosen to stay readable on
# Linux desktops while still fitting the fixed-width sidebar.
_TITLE_FONT = ("TkDefaultFont", -14, "bold")
_HEADING_FONT = ("TkDefaultFont", -12, "bold")
_BODY_FONT = ("TkDefaultFont", -11)
_BODY_BOLD_FONT = ("TkDefaultFont", -11, "bold")
_SMALL_FONT = ("TkDefaultFont", -10)
_TABLE_HEADER_FONT = ("TkDefaultFont", -10, "bold")

# Selectable jog step sizes (degrees per W/S tap).
_STEP_CHOICES_DEG = (0.5, 1.0, 2.0, 5.0)

# A goal closer than this to a joint limit is reported as "at limit".
_LIMIT_TOLERANCE_DEG = 0.05

# Colours.
_ACTIVE_BACKGROUND = "#dbeafe"
_LIMIT_FOREGROUND = "#b91c1c"
_HEADER_FOREGROUND = "#64748b"

# Shortcut keys handled by this panel.
_COMMAND_KEYS = frozenset(("w", "a", "s", "d", "r"))

# Physical key codes of W/A/S/D/R, used only when the active keyboard layout
# produces non-Latin characters (for example the Persian layout).
_PHYSICAL_KEYCODES = {
    # X11 / evdev key codes.
    "x11": {25: "w", 38: "a", 39: "s", 40: "d", 27: "r"},
    # Windows virtual-key codes.
    "win32": {87: "w", 65: "a", 83: "s", 68: "d", 82: "r"},
}


def _short_joint_name(name: str) -> str:
    """``shoulder_pan_joint`` -> ``shoulder pan``."""
    return name.replace("_joint", "").replace("_", " ")


def _compact_joint_name(name: str) -> str:
    """``shoulder_pan_joint`` -> ``pan`` (fits the narrow joint table)."""
    return name.replace("_joint", "").replace("shoulder_", "").replace("_", " ")


class JointControlPanel(ttk.Frame):
    """Compact keyboard/button/slider controller panel for the UR5 joints."""

    def __init__(
        self,
        parent,
        *,
        joint_names: Sequence[str],
        joint_limits_deg: Sequence[tuple[float, float]],
        initial_joints_deg: Sequence[float],
        on_jog: Callable[[int, float], object] | None = None,
        on_reset: Callable[[], object] | None = None,
        on_select: Callable[[int], object] | None = None,
        step_deg: float = 2.0,
    ) -> None:
        super().__init__(parent, padding=10)
        self._names = tuple(str(name) for name in joint_names)
        self._limits_deg = tuple(
            (float(lower), float(upper)) for lower, upper in joint_limits_deg
        )
        self._initial_deg = tuple(float(value) for value in initial_joints_deg)
        count = len(self._names)
        if count == 0:
            raise ValueError("joint_names must not be empty.")
        if len(self._limits_deg) != count or len(self._initial_deg) != count:
            raise ValueError(
                "joint_names, joint_limits_deg, and initial_joints_deg "
                "must have equal lengths."
            )
        if any(lower >= upper for lower, upper in self._limits_deg):
            raise ValueError("each joint limit must satisfy lower < upper.")
        if not math.isfinite(float(step_deg)) or float(step_deg) <= 0.0:
            raise ValueError("step_deg must be positive and finite.")

        self._on_jog = on_jog
        self._on_reset = on_reset
        self._on_select = on_select
        self._step_rad = math.radians(float(step_deg))
        self._selected = 0
        self._current_rad = tuple(math.radians(value) for value in self._initial_deg)
        self._goal_rad = self._current_rad
        self._last_display_state: tuple | None = None

        # Hold-to-jog state.
        self._held_key: str | None = None
        self._hold_source: str | None = None
        self._hold_direction = 0.0
        self._hold_job: str | None = None
        self._release_job: str | None = None
        self._key_window: tk.Misc | None = None

        # Slider state.
        self._sliders: list[ttk.Scale] = []
        self._dragging_joint: int | None = None
        self._syncing_sliders = False

        # Layout-independent shortcut support.
        try:
            windowing_system = str(self.tk.call("tk", "windowingsystem"))
        except tk.TclError:
            windowing_system = ""
        self._physical_keys = _PHYSICAL_KEYCODES.get(windowing_system, {})

        try:
            self._default_background = self.master.winfo_toplevel().cget("background")
        except tk.TclError:
            self._default_background = "#f0f0f0"
        probe = tk.Label(self)
        self._default_foreground = probe.cget("foreground")
        probe.destroy()

        style = ttk.Style(self)
        style.configure("Compact.TButton", font=_BODY_FONT, padding=(4, 2))
        style.configure("Compact.TRadiobutton", font=_SMALL_FONT)

        ttk.Label(
            self,
            text="UR5 Controller",
            font=_TITLE_FONT,
        ).pack(anchor="w")

        ttk.Label(
            self,
            text="Hold W / S to jog · A / D select · R reset · drag a slider to set a goal",
            wraplength=300,
            justify="left",
            font=_SMALL_FONT,
        ).pack(anchor="w", pady=(2, 7))

        self._active_label = ttk.Label(
            self,
            text="",
            font=_HEADING_FONT,
        )
        self._active_label.pack(anchor="w")

        self._active_angle_label = ttk.Label(self, text="", font=_BODY_FONT)
        self._active_angle_label.pack(anchor="w", pady=(1, 0))

        self._active_range_label = ttk.Label(
            self, text="", font=_SMALL_FONT, foreground=_HEADER_FOREGROUND
        )
        self._active_range_label.pack(anchor="w", pady=(0, 8))

        # On-screen WASD keypad (mirrors the keyboard bindings).
        keypad = ttk.Frame(self)
        keypad.pack(fill="x", pady=(0, 3))
        for column in range(3):
            keypad.grid_columnconfigure(column, weight=1)

        def add_jog_button(text: str, row: int, column: int, direction: float) -> None:
            button = ttk.Button(
                keypad,
                text=text,
                takefocus=False,
                style="Compact.TButton",
            )
            button.grid(row=row, column=column, padx=2, pady=2, sticky="ew")
            button.bind(
                "<ButtonPress-1>",
                lambda _event, d=direction: self._on_jog_button_press(d),
            )
            button.bind("<ButtonRelease-1>", self._on_jog_button_release)

        def add_action_button(text: str, row: int, column: int, command) -> None:
            button = ttk.Button(
                keypad,
                text=text,
                command=command,
                takefocus=False,
                style="Compact.TButton",
            )
            button.grid(row=row, column=column, padx=2, pady=2, sticky="ew")

        add_jog_button("W  +", 0, 1, 1.0)
        add_action_button("A  ◀", 1, 0, self.select_previous)
        add_jog_button("S  −", 1, 1, -1.0)
        add_action_button("D  ▶", 1, 2, self.select_next)

        # Step-size selector (degrees per W/S tap).
        step_frame = ttk.Frame(self)
        step_frame.pack(fill="x", pady=(2, 7))
        ttk.Label(step_frame, text="Step per tap:", font=_SMALL_FONT).pack(side="left")
        self._step_var = tk.DoubleVar(self, value=float(step_deg))
        for value in sorted(set(_STEP_CHOICES_DEG) | {float(step_deg)}):
            ttk.Radiobutton(
                step_frame,
                text=f"{value:g}°",
                value=value,
                variable=self._step_var,
                command=self._on_step_change,
                takefocus=False,
                style="Compact.TRadiobutton",
            ).pack(side="left", padx=(6, 0))

        # Joint table: marker | name | goal slider | measured | goal.
        joint_list = tk.Frame(
            self,
            background=self._default_background,
            highlightbackground="#cbd5e1",
            highlightthickness=1,
            padx=4,
            pady=2,
        )
        joint_list.pack(fill="x", pady=(0, 4))
        joint_list.grid_columnconfigure(2, weight=1)

        headers = (
            ("", 2, "w"),
            ("Joint", 10, "w"),
            ("Set goal", 0, "center"),
            ("Now°", 6, "e"),
            ("Goal°", 6, "e"),
        )
        for column, (text, width, anchor) in enumerate(headers):
            tk.Label(
                joint_list,
                text=text,
                width=width,
                anchor=anchor,
                background=self._default_background,
                foreground=_HEADER_FOREGROUND,
                font=_TABLE_HEADER_FONT,
            ).grid(row=0, column=column, sticky="ew", padx=1)

        self._joint_rows: list[dict[str, tk.Label]] = []
        for index, name in enumerate(self._names):
            row_number = index + 1
            marker = tk.Label(
                joint_list,
                width=2,
                anchor="w",
                background=self._default_background,
                font=_BODY_FONT,
            )
            marker.grid(row=row_number, column=0, sticky="w", padx=1)
            name_label = tk.Label(
                joint_list,
                text=f"J{index + 1} {_compact_joint_name(name)}",
                width=10,
                anchor="w",
                background=self._default_background,
                font=_BODY_FONT,
            )
            name_label.grid(row=row_number, column=1, sticky="w", padx=1)

            lower_deg, upper_deg = self._limits_deg[index]
            slider = ttk.Scale(
                joint_list,
                from_=lower_deg,
                to=upper_deg,
                orient="horizontal",
                length=80,
                takefocus=False,
                command=lambda value, i=index: self._on_slider_moved(i, value),
            )
            slider.grid(row=row_number, column=2, sticky="ew", padx=3, pady=1)
            slider.bind(
                "<ButtonPress-1>",
                lambda _event, i=index: self._on_slider_press(i),
                add="+",
            )
            slider.bind("<ButtonRelease-1>", self._on_slider_release, add="+")
            self._sliders.append(slider)

            angle_label = tk.Label(
                joint_list,
                width=6,
                anchor="e",
                background=self._default_background,
                font=_BODY_FONT,
            )
            angle_label.grid(row=row_number, column=3, sticky="e", padx=1)
            goal_label = tk.Label(
                joint_list,
                width=6,
                anchor="e",
                background=self._default_background,
                font=_BODY_FONT,
            )
            goal_label.grid(row=row_number, column=4, sticky="e", padx=1)

            row = {
                "marker": marker,
                "name": name_label,
                "angle": angle_label,
                "goal": goal_label,
            }
            self._joint_rows.append(row)
            for widget in row.values():
                widget.bind(
                    "<ButtonPress-1>",
                    lambda _event, i=index: self.select_joint(i),
                )

        # Joint-limit warning.  A blank line is kept so the layout does not
        # jump when a warning appears or disappears.
        self._limit_label = ttk.Label(
            self,
            text=" ",
            font=_SMALL_FONT,
            foreground=_LIMIT_FOREGROUND,
            wraplength=300,
            justify="left",
        )
        self._limit_label.pack(anchor="w", pady=(0, 6))

        ttk.Button(
            self,
            text="Reset to Home (R)",
            command=self.reset,
            takefocus=False,
            style="Compact.TButton",
        ).pack(fill="x")

        self._refresh(force=True)

    # ------------------------------------------------------------------
    # Public properties and callbacks
    # ------------------------------------------------------------------
    @property
    def selected_joint(self) -> int:
        """Zero-based index of the currently active joint."""
        return self._selected

    @property
    def step_rad(self) -> float:
        """Angular increment applied by a single W/S tap (radians)."""
        return self._step_rad

    def bind_keys(self, window: tk.Misc) -> None:
        """Bind WASD/R shortcuts and focus handling on the containing window."""
        self._key_window = window
        window.bind("<KeyPress>", self._handle_key, add="+")
        window.bind("<KeyRelease>", self._handle_key_release, add="+")
        window.bind("<FocusOut>", self._handle_focus_out, add="+")

    def select_joint(self, index: int) -> None:
        """Make ``index`` the active joint."""
        count = len(self._names)
        if not 0 <= int(index) < count:
            raise IndexError(f"joint index must be in [0, {count - 1}]")
        self._stop_hold()
        self._selected = int(index)
        self._refresh(force=True)
        if self._on_select is not None:
            self._on_select(self._selected)

    def select_next(self) -> None:
        self.select_joint((self._selected + 1) % len(self._names))

    def select_previous(self) -> None:
        self.select_joint((self._selected - 1) % len(self._names))

    def jog_selected(self, direction: float) -> None:
        """Jog the active joint by ``direction * step`` radians."""
        if self._on_jog is not None:
            self._on_jog(self._selected, float(direction) * self._step_rad)

    def reset(self) -> None:
        """Reset the displayed state and notify the controller reset handler."""
        self._stop_hold()
        self._dragging_joint = None
        self._selected = 0
        self._current_rad = tuple(math.radians(value) for value in self._initial_deg)
        self._goal_rad = self._current_rad
        self._refresh(force=True)
        if self._on_reset is not None:
            self._on_reset()

    def update_joint_angles(
        self,
        current_angles_rad: Sequence[float],
        goal_angles_rad: Sequence[float] | None = None,
    ) -> None:
        """Refresh the displayed measured and target joint angles."""
        current = tuple(float(value) for value in current_angles_rad)
        if len(current) != len(self._names):
            raise ValueError("current_angles_rad has the wrong length.")
        goal = current if goal_angles_rad is None else tuple(
            float(value) for value in goal_angles_rad
        )
        if len(goal) != len(self._names):
            raise ValueError("goal_angles_rad has the wrong length.")
        self._current_rad = current
        self._goal_rad = goal
        self._refresh()

    # ------------------------------------------------------------------
    # Step size
    # ------------------------------------------------------------------
    def _on_step_change(self) -> None:
        try:
            step_deg = float(self._step_var.get())
        except (tk.TclError, ValueError):
            return
        if math.isfinite(step_deg) and step_deg > 0.0:
            self._step_rad = math.radians(step_deg)

    # ------------------------------------------------------------------
    # Sliders
    # ------------------------------------------------------------------
    def _on_slider_press(self, index: int) -> None:
        # Mark the slider as user-controlled before Tk's class binding moves
        # it, so periodic refreshes do not fight the drag.
        self._dragging_joint = index
        if index != self._selected:
            self.select_joint(index)

    def _on_slider_release(self, _event) -> None:
        self._dragging_joint = None
        self._refresh(force=True)

    def _on_slider_moved(self, index: int, value) -> None:
        # Only react to real user interaction with this slider; programmatic
        # updates made while synchronizing with the controller are ignored.
        if self._syncing_sliders or self._dragging_joint != index:
            return
        try:
            target_deg = float(value)
        except (TypeError, ValueError):
            return
        lower_deg, upper_deg = self._limits_deg[index]
        target_deg = min(max(target_deg, lower_deg), upper_deg)
        target_rad = math.radians(target_deg)
        delta = target_rad - self._goal_rad[index]
        if abs(delta) < 1e-6:
            return
        if self._on_jog is not None:
            self._on_jog(index, delta)
        # Track the new goal immediately so further drag events before the
        # next controller update compute their delta from the right value.
        goal = list(self._goal_rad)
        goal[index] = target_rad
        self._goal_rad = tuple(goal)
        self._refresh()

    def _sync_sliders(self) -> None:
        self._syncing_sliders = True
        try:
            for index, slider in enumerate(self._sliders):
                if index == self._dragging_joint:
                    continue
                value = math.degrees(self._goal_rad[index])
                if abs(float(slider.get()) - value) > 0.05:
                    slider.set(value)
        finally:
            self._syncing_sliders = False

    # ------------------------------------------------------------------
    # Press-and-hold jogging
    # ------------------------------------------------------------------
    def _on_jog_button_press(self, direction: float) -> str:
        self._start_hold(f"button{direction:+.0f}", direction, source="button")
        return "break"

    def _on_jog_button_release(self, _event) -> str:
        if self._hold_source == "button":
            self._stop_hold()
        return "break"

    def _start_hold(self, key: str, direction: float, *, source: str) -> None:
        self._cancel_jobs()
        self._held_key = key
        self._hold_direction = float(direction)
        self._hold_source = source
        self.jog_selected(direction)
        self._hold_job = self.after(_HOLD_DELAY_MS, self._repeat_hold)

    def _repeat_hold(self) -> None:
        self._hold_job = None
        if self._held_key is None:
            return
        self.jog_selected(self._hold_direction)
        self._hold_job = self.after(_HOLD_INTERVAL_MS, self._repeat_hold)

    def _stop_hold(self) -> None:
        self._cancel_jobs()
        self._held_key = None
        self._hold_source = None
        self._hold_direction = 0.0

    def _cancel_jobs(self) -> None:
        if self._hold_job is not None:
            try:
                self.after_cancel(self._hold_job)
            except (tk.TclError, ValueError):
                pass
            self._hold_job = None
        if self._release_job is not None:
            try:
                self.after_cancel(self._release_job)
            except (tk.TclError, ValueError):
                pass
            self._release_job = None

    # ------------------------------------------------------------------
    # Key handling and display
    # ------------------------------------------------------------------
    def _event_key(self, event) -> str:
        """Return the shortcut name for ``event`` (``"w"``, ``"a"``, ...).

        Latin layouts are read from the typed character / keysym.  When the
        layout produces non-Latin characters (for example Persian), the
        physical key code is used so W/A/S/D/R keep working.
        """
        char = getattr(event, "char", "") or ""
        keysym = getattr(event, "keysym", "") or ""
        for candidate in (char.lower(), keysym.lower()):
            if candidate in _COMMAND_KEYS:
                return candidate
        # A printable Latin character means a Latin layout produced some
        # other key: it is not one of our shortcuts.
        if len(char) == 1 and char.isascii() and char.isprintable():
            return char.lower()
        physical = self._physical_keys.get(getattr(event, "keycode", None))
        if physical is not None:
            return physical
        return keysym.lower() or char.lower()

    def _handle_key(self, event) -> str | None:
        if event.state & _SHORTCUT_MODIFIERS:
            return None
        if isinstance(event.widget, (tk.Entry, tk.Text, tk.Spinbox)):
            return None

        key = self._event_key(event)

        if key in ("w", "s"):
            direction = 1.0 if key == "w" else -1.0
            # Ignore OS auto-repeat events for the key we are already holding;
            # our own timer drives smooth continuous motion.
            if self._hold_source == "key" and self._held_key == key:
                self._cancel_release_job()
                return "break"
            self._start_hold(key, direction, source="key")
            return "break"
        if key == "a":
            self.select_previous()
            return "break"
        if key == "d":
            self.select_next()
            return "break"
        if key == "r":
            self.reset()
            return "break"
        return None

    def _handle_key_release(self, event) -> str | None:
        if isinstance(event.widget, (tk.Entry, tk.Text, tk.Spinbox)):
            return None
        key = self._event_key(event)
        if self._hold_source != "key" or key != self._held_key:
            return None
        # Give OS auto-repeat a short grace period: X11 sends a Release/Press
        # pair for each repeated character, so only stop after a real release.
        self._cancel_release_job()
        self._release_job = self.after(
            _RELEASE_GRACE_MS, self._finish_key_release, key
        )
        return "break"

    def _finish_key_release(self, key: str) -> None:
        self._release_job = None
        if self._hold_source == "key" and self._held_key == key:
            self._stop_hold()

    def _cancel_release_job(self) -> None:
        if self._release_job is not None:
            try:
                self.after_cancel(self._release_job)
            except (tk.TclError, ValueError):
                pass
            self._release_job = None

    def _handle_focus_out(self, event) -> None:
        if self._key_window is not None and event.widget is self._key_window:
            self._stop_hold()

    def _limit_side(self, index: int) -> float | None:
        """Return the limit (deg) the goal of joint ``index`` sits on, if any."""
        goal_deg = math.degrees(self._goal_rad[index])
        lower_deg, upper_deg = self._limits_deg[index]
        if goal_deg >= upper_deg - _LIMIT_TOLERANCE_DEG:
            return upper_deg
        if goal_deg <= lower_deg + _LIMIT_TOLERANCE_DEG:
            return lower_deg
        return None

    def _refresh(self, *, force: bool = False) -> None:
        state = (self._selected, self._current_rad, self._goal_rad)
        if not force and state == self._last_display_state:
            return
        self._last_display_state = state

        name = self._names[self._selected]
        self._active_label.configure(
            text=f"Active: J{self._selected + 1} — {_short_joint_name(name)}"
        )
        current_deg = math.degrees(self._current_rad[self._selected])
        goal_deg = math.degrees(self._goal_rad[self._selected])
        self._active_angle_label.configure(
            text=f"Now: {current_deg:6.1f}°    Target: {goal_deg:6.1f}°"
        )
        lower_deg, upper_deg = self._limits_deg[self._selected]
        self._active_range_label.configure(
            text=f"Range: {lower_deg:+.0f}° … {upper_deg:+.0f}°"
        )

        warnings = []
        for index, row in enumerate(self._joint_rows):
            active = index == self._selected
            background = _ACTIVE_BACKGROUND if active else self._default_background
            for widget in row.values():
                widget.configure(background=background)
            row["marker"].configure(text="▶" if active else "")
            row["name"].configure(font=_BODY_BOLD_FONT if active else _BODY_FONT)
            row["angle"].configure(text=f"{math.degrees(self._current_rad[index]):6.1f}")
            limit = self._limit_side(index)
            row["goal"].configure(
                text=f"{math.degrees(self._goal_rad[index]):6.1f}",
                foreground=(
                    _LIMIT_FOREGROUND if limit is not None else self._default_foreground
                ),
            )
            if limit is not None:
                warnings.append(f"J{index + 1} ({limit:+.0f}°)")

        self._limit_label.configure(
            text=("⚠ Joint limit reached: " + ", ".join(warnings)) if warnings else " "
        )
        self._sync_sliders()


def create_joint_controls(
    parent,
    *,
    joint_names: Sequence[str],
    joint_limits_deg: Sequence[tuple[float, float]],
    initial_joints_deg: Sequence[float],
    on_jog: Callable[[int, float], object] | None = None,
    on_reset: Callable[[], object] | None = None,
    on_select: Callable[[int], object] | None = None,
    step_deg: float = 2.0,
) -> JointControlPanel:
    """Create and return the WASD :class:`JointControlPanel`."""
    return JointControlPanel(
        parent,
        joint_names=joint_names,
        joint_limits_deg=joint_limits_deg,
        initial_joints_deg=initial_joints_deg,
        on_jog=on_jog,
        on_reset=on_reset,
        on_select=on_select,
        step_deg=step_deg,
    )


__all__ = ["JointControlPanel", "create_joint_controls"]
