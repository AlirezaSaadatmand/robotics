import tkinter as tk
from tkinter import ttk

from .position_controls import bind_position_keys, create_position_slider


def create_window():
    window = tk.Tk()
    window.title("UR5 Virtual Teleoperation")
    window.minsize(360, 120)

    status_label = ttk.Label(
        window,
        text="IK status: Waiting for target",
        padding=12,
    )
    status_label.pack(anchor="w")

    initial_position = {"X": 0.0, "Y": 0.0, "Z": 0.0}
    sliders = {}
    for axis, initial_value in initial_position.items():
        slider = create_position_slider(
            window, axis, minimum=-0.5, maximum=0.5, initial=initial_value
        )
        slider.pack(fill="x", padx=12, pady=(0, 12))
        sliders[axis] = slider

    bind_position_keys(window, sliders)

    def reset_position():
        for axis, initial_value in initial_position.items():
            sliders[axis].set(initial_value)

    reset_button = ttk.Button(window, text="Reset position", command=reset_position)
    reset_button.pack(anchor="w", padx=12, pady=(0, 12))

    return window


if __name__ == "__main__":
    create_window().mainloop()
