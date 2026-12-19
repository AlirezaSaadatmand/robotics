
import math
import tkinter as tk
from tkinter import ttk

from teleop_contract import Pose
from .position_controls import bind_position_keys, create_position_slider
from .orientation_controls import create_orientation_controls


def create_window(on_position_change=None, *, on_pose_change=None,
                  rotate=None, initial_pose=None):

    home = initial_pose if initial_pose is not None else Pose(
        (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)
    )
    initial_position = tuple(home.position)
    initial_orientation = tuple(home.orientation)
    orientation = initial_orientation
    window = tk.Tk()
    window.title("UR5 Virtual Teleoperation")
    window.minsize(360, 120)

    status_label = ttk.Label(window, text="IK status: Waiting for target",
                             padding=12, wraplength=350)
    status_label.pack(anchor="w")
    sliders = {}
    for axis, value in zip("XYZ", initial_position):
        slider = create_position_slider(window, axis,
                                        minimum=min(-0.5, value),
                                        maximum=max(0.5, value), initial=value)
        slider.pack(fill="x", padx=12, pady=(0, 8))
        sliders[axis] = slider
    bind_position_keys(window, sliders)

    target_label = ttk.Label(window, padding=(12, 4))
    target_label.pack(anchor="w")
    quaternion_label = ttk.Label(window, padding=(12, 4))
    quaternion_label.pack(anchor="w")
    last_position = None
    last_pose = None
    pending = None

    def set_status(message):
        status_label.configure(text=f"IK status: {message}")

    def update_target():
        nonlocal pending, last_position, last_pose
        pending = None
        position = tuple(float(sliders[a].get()) for a in "XYZ")
        pose = Pose(position, orientation)
        target_label.configure(text="Target (m): " + "  ".join(
            f"{a}={v:.2f}" for a, v in zip("XYZ", position)))
        quaternion_label.configure(text="Quaternion (xyzw): " + ", ".join(
            f"{v:.3f}" for v in orientation))
        if pose == last_pose:
            return
        position_changed = position != last_position
        last_pose, last_position = pose, position
        try:
            if position_changed and on_position_change is not None:
                on_position_change(position)
            if on_pose_change is None:
                set_status("UI only — robot not connected")
            else:
                result = on_pose_change(pose)
                set_status(result if isinstance(result, str) else "Target sent")
        except Exception as exc:
            set_status(f"Integration error: {exc}")

    def schedule_update(_value=None):
        nonlocal pending
        if pending is None:
            pending = window.after_idle(update_target)

    def handle_rotation(axis, angle):
        nonlocal orientation
        if rotate is None:
            set_status(f"Rotation requested: {axis}, {math.degrees(angle):+.0f}°; module not connected")
            return
        try:
            candidate = tuple(float(v) for v in rotate(orientation, axis, angle))
            if (len(candidate) != 4 or not all(math.isfinite(v) for v in candidate)
                    or not math.isclose(math.hypot(*candidate), 1.0, abs_tol=1e-5)):
                raise ValueError("Expected a normalized xyzw quaternion")
            orientation = candidate
            schedule_update()
        except Exception as exc:
            set_status(f"Rotation error: {exc}")

    create_orientation_controls(window, handle_rotation).pack(
        fill="x", padx=12, pady=8)
    for slider in sliders.values():
        slider.configure(command=schedule_update)

    def reset_position():
        for axis, value in zip("XYZ", initial_position):
            sliders[axis].set(value)
        schedule_update()

    def reset_orientation():
        nonlocal orientation
        orientation = initial_orientation
        schedule_update()

    buttons = ttk.Frame(window, padding=12)
    buttons.pack(fill="x")
    ttk.Button(buttons, text="Reset position", command=reset_position).pack(side="left", padx=(0, 5))
    ttk.Button(buttons, text="Reset orientation", command=reset_orientation).pack(side="left")
    schedule_update()
    return window


if __name__ == "__main__":
    create_window().mainloop()
