import tkinter as tk
from tkinter import ttk


def create_window():
    window = tk.Tk()
    window.title("UR5 Virtual Teleoperation")
    window.minsize(360, 120)
    ttk.Label(window, text="IK status: Waiting for target", padding=12).pack(anchor="w")
    return window


if __name__ == "__main__":
    create_window().mainloop()
