
import math
import tkinter as tk
from tkinter import ttk


def create_orientation_controls(parent, on_rotate):
    frame = ttk.LabelFrame(parent, text="Orientation Controls", padding=10)
    step = math.radians(5)
    axes = {
        "X": (1.0, 0.0, 0.0),
        "Y": (0.0, 1.0, 0.0),
        "Z": (0.0, 0.0, 1.0),
    }
    for row, (name, axis) in enumerate(axes.items()):
        ttk.Label(frame, text=f"Rotate around {name}").grid(
            row=row, column=0, sticky="w", padx=5, pady=4
        )
        for column, sign in ((1, -1), (2, 1)):
            ttk.Button(
                frame,
                text=f"{sign * 5:+d}°",
                command=lambda a=axis, s=sign: on_rotate(a, s * step),
            ).grid(row=row, column=column, padx=5, pady=4)
    return frame


if __name__ == "__main__":
    window = tk.Tk()
    window.title("Orientation Controls Test")
    create_orientation_controls(window, lambda axis, angle: print(
        f"Axis: {axis}, Angle: {angle:.4f} rad"
    )).pack(padx=15, pady=15)
    window.mainloop()
