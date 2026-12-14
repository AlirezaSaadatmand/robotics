
import tkinter as tk
from tkinter import ttk
import math


def create_orientation_controls(parent, on_rotate):
    frame = ttk.LabelFrame(
        parent,
        text="Orientation Controls",
        padding=10
    )

    rotation_step = math.radians(5)

    axes = {
        "X": (1.0, 0.0, 0.0),
        "Y": (0.0, 1.0, 0.0),
        "Z": (0.0, 0.0, 1.0)
    }

    for row, (name, axis) in enumerate(axes.items()):
        ttk.Label(
            frame,
            text=f"Rotate around {name}"
        ).grid(row=row, column=0, padx=10, pady=5)

        ttk.Button(
            frame,
            text="-5°",
            command=lambda a=axis: on_rotate(a, -rotation_step)
        ).grid(row=row, column=1, padx=5)

        ttk.Button(
            frame,
            text="+5°",
            command=lambda a=axis: on_rotate(a, rotation_step)
        ).grid(row=row, column=2, padx=5)

    return frame


if __name__ == "__main__":
    window = tk.Tk()
    window.title("Orientation Controls Test")

    def test_rotation(axis, angle):
        print(f"Axis: {axis}, Angle: {angle:.4f} rad")

    controls = create_orientation_controls(
        window,
        test_rotation
    )
    controls.pack(padx=15, pady=15)

    window.mainloop()
