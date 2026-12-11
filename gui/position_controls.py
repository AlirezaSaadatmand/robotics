import tkinter as tk


# Tk state bits for Control, Mod1 (Alt/Command), Mod4 (Super), and Windows Alt.
_SHORTCUT_MODIFIERS = 0x0004 | 0x0008 | 0x0040 | 0x20000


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


def bind_position_keys(window, sliders):
    key_pairs = {"X": ("a", "d"), "Y": ("s", "w"), "Z": ("q", "e")}
    moves = {}
    for axis, (decrease, increase) in key_pairs.items():
        if axis not in sliders:
            continue
        slider = sliders[axis]
        slider.configure(
            label=f"Target {axis} (m)    {decrease.upper()} (-) / {increase.upper()} (+)"
        )
        moves[decrease] = (slider, -1)
        moves[increase] = (slider, 1)

    def handle_key(event):
        if event.state & _SHORTCUT_MODIFIERS:
            return
        if isinstance(event.widget, (tk.Entry, tk.Text, tk.Spinbox)):
            return
        movement = moves.get(event.char.lower())
        if movement is None:
            return
        slider, direction = movement
        step = float(slider.cget("resolution"))
        slider.set(slider.get() + direction * step)
        return "break"

    window.bind("<KeyPress>", handle_key, add="+")
