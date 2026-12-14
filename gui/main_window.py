
import tkinter as tk
from tkinter import ttk

from .position_controls import bind_position_keys, create_position_slider


def create_window(on_position_change=None):
    window = tk.Tk()
    window.title("UR5 Virtual Teleoperation")
    window.minsize(360, 120)

    status_label = ttk.Label(
        window,
        text="IK status: Waiting for integration",
        padding=12,
    )
    status_label.pack(anchor="w")

    initial_position = {"X": 0.0, "Y": 0.0, "Z": 0.0}
    sliders = {}

    for axis, initial_value in initial_position.items():
        slider = create_position_slider(
            window, axis,
            minimum=-0.5,
            maximum=0.5,
            initial=initial_value
        )
        slider.pack(fill="x", padx=12, pady=(0, 12))
        sliders[axis] = slider

    bind_position_keys(window, sliders)

    target_label = ttk.Label(window, padding=12)
    target_label.pack(anchor="w")

    last_position = None

    def update_target(_value=None):
        nonlocal last_position

        position = tuple(
            float(sliders[axis].get())
            for axis in ("X", "Y", "Z")
        )

        if position == last_position:
            return

        last_position = position
        x, y, z = position

        target_label.configure(
            text=f"Target: X={x:.2f}  Y={y:.2f}  Z={z:.2f} m"
        )

        if on_position_change is not None:
            on_position_change(position)

    for slider in sliders.values():
        slider.configure(command=update_target)

    def reset_position():
        for axis, initial_value in initial_position.items():
            sliders[axis].set(initial_value)

        update_target()

    reset_button = ttk.Button(
        window,
        text="Reset position",
        command=reset_position
    )
    reset_button.pack(anchor="w", padx=12, pady=(0, 12))

    window.after_idle(update_target)

    return window


if __name__ == "__main__":
    create_window().mainloop()
