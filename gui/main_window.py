import tkinter as tk
from tkinter import ttk

from .position_controls import create_position_slider, create_x_slider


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

    x_slider = create_x_slider(
        window, min_x=-0.5, max_x=0.5, initial_x=0.0
    )
    x_slider.pack(fill="x", padx=12, pady=(0, 12))

    y_slider = create_position_slider(
        window, "Y", minimum=-0.5, maximum=0.5, initial=0.0
    )
    y_slider.pack(fill="x", padx=12, pady=(0, 12))

    return window


if __name__ == "__main__":
    create_window().mainloop()
