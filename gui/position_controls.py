import tkinter as tk


def create_x_slider(parent, *, min_x, max_x, initial_x):
    slider = tk.Scale(
        parent,
        label="Target X (m)",
        from_=min_x,
        to=max_x,
        orient=tk.HORIZONTAL,
        resolution=0.01,
        length=280,
    )
    slider.set(initial_x)
    return slider
