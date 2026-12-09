import tkinter as tk


def create_position_slider(parent, axis, *, minimum, maximum, initial):
    slider = tk.Scale(
        parent,
        label=f"Target {axis} (m)",
        from_=minimum,
        to=maximum,
        orient=tk.HORIZONTAL,
        resolution=0.01,
        length=280,
    )
    slider.set(initial)
    return slider


def create_x_slider(parent, *, min_x, max_x, initial_x):
    return create_position_slider(
        parent, "X", minimum=min_x, maximum=max_x, initial=initial_x
    )
