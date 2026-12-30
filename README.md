# UR5 Virtual Teleoperation

Modern Robotics Project 5 will let a user move a simulated UR5 end effector by
adjusting its target position and orientation. A Python GUI will send each
target to an inverse kinematics solver, which computes joint angles for the
simulator.

The Python package scaffold is in place. Detailed requirements, module
interfaces, and acceptance checks are in the [project specification](project.md).

## Running the simulator

Start the single-window simulator from the repository root:

```sh
python main.py
```

The robot view fills the window, with a compact controller sidebar on the
right. On Linux/X11 the view embeds PyBullet's hardware-OpenGL window directly
into the Tkinter window for smooth, full-resolution rendering with shadows and
anti-aliasing. When native embedding is unavailable or fails, a fallback canvas
renders with PyBullet's hardware EGL renderer when available (or the software
renderer otherwise) and scales frames smoothly with Pillow.

**Controller (`WASD` or on-screen buttons)**

- `W` / `S`: jog the active joint positive / negative by 2°. Hold for smooth
  continuous motion; the controller accelerates and brakes gently.
- `A` / `D`: select the previous / next joint. Joint rows can also be clicked.
- `R`: reset the robot to its home configuration.

**Robot view (mouse)**

- Left-drag: orbit the camera around the robot.
- Right-drag or middle-drag: pan the view.
- Mouse wheel: zoom in / out with a short eased transition.
- Double-click: smoothly reset the camera to its default view.
- Tick **Pick with mouse** and single-click in the view to pick an
  end-effector target with the mouse. The click ray is intersected with a
  horizontal plane at the **Pick Z (m)** height (0.50 m by default), the X/Y/Z
  fields are filled, and IK commands the arm to that point. Dragging still
  orbits the camera; hold **Shift** while clicking to pick without toggling the
  option.

The sidebar also reports the forward-kinematics tool pose and compares it with
the PyBullet model in real time. The complete Persian documentation (derivation,
formulas, numerical examples, and formula-to-code map) is in
[FORWARD_KINEMATICS.md](FORWARD_KINEMATICS.md). A print-ready version for
generating a PDF (`Ctrl+P` → Save as PDF) is in
[FORWARD_KINEMATICS.html](FORWARD_KINEMATICS.html).

For a quick team walkthrough, open [forward-kinematics-presentation.html](forward-kinematics-presentation.html)
(English) or [forward-kinematics-presentation-fa.html](forward-kinematics-presentation-fa.html) (فارسی)
in a browser: use the arrow keys (or Space) to move, `F` for full screen, and print to PDF for
eight 16:9 slides covering the chain, a home-pose example, and how each project role uses FK.

For the short four-person project presentation, open
[project-presentation.html](project-presentation.html) (English) or
[project-presentation-fa.html](project-presentation-fa.html) (فارسی). It has five 16:9
slides: a title/agenda slide and one compact slide per presenter covering the simulator and
forward kinematics, math core and orientation, inverse kinematics, and UI integration.

## Planned teleoperation controls

- Adjust the target X, Y, and Z position with sliders or keyboard shortcuts.
- Rotate the target about the robot base axes in small increments. A unit
  quaternion stores the target orientation.
- View the target pose, current end-effector pose, and inverse kinematics
  status. Use the reset control to restore the initial pose.

## Inverse Kinematics Error Handling

The inverse kinematics solver should handle invalid or unreachable target poses safely.

- **Workspace Validation:** Detect target positions outside the robot's reachable workspace.
- **Joint Limit Checking:** Ensure all calculated joint angles remain within their configured limits.
- **Singularity Detection:** Identify singular or near-singular configurations and warn the user.
- **Last Valid Configuration:** Preserve the last valid joint configuration when inverse kinematics fails.
- **GUI Feedback:** Display clear error and warning messages to inform the user about IK failures.

## Project layout

```text
.
├── project.md
├── FORWARD_KINEMATICS.md         UR5 FK mathematics, examples, and code map (Persian)
├── FORWARD_KINEMATICS.html       Print-ready Persian HTML for PDF export
├── forward-kinematics-presentation.html      Short FK slide deck (English, HTML)
├── forward-kinematics-presentation-fa.html   Short FK slide deck (Persian, HTML)
├── project-presentation.html                 Four-person team deck (English, HTML)
├── project-presentation-fa.html              Four-person team deck (Persian, HTML)
├── requirements.txt
├── main.py                       Application entry point
├── config/
│   └── robot_config.py           UR5 geometry, joint limits, and home configuration
├── gui/
│   ├── main_window.py            Window, controls, and live feedback
│   ├── robot_view.py             Embedded interactive PyBullet robot view
│   ├── joint_controls.py         WASD controller sidebar
│   ├── position_controls.py      Position sliders and keyboard input
│   └── orientation_controls.py   Incremental rotation controls
├── robotics/
│   ├── quaternion.py             Quaternion math and conversions
│   ├── transformations.py       Pose and SE(3) operations
│   ├── forward_kinematics/      Modular FK package (same import path)
│   │   ├── __init__.py          Public API
│   │   ├── parameters.py        UR5 DH table and fixed frames
│   │   ├── validation.py        Joint-angle validation
│   │   ├── dh.py                Standard DH transform primitives
│   │   ├── rotations.py         Rotation/quaternion/pose conversions
│   │   ├── chain.py             Frame chain and tool pose
│   │   └── jacobian.py          Geometric Jacobian
│   └── inverse_kinematics/        Modular IK package (same import path)
│       ├── __init__.py            Public API
│       ├── parameters.py          Solver defaults and workspace bounds
│       ├── validation.py          Target, limit, and option validation
│       ├── result.py              IK result and joint-angle types
│       ├── least_squares.py       Damped least-squares step and pose errors
│       ├── restarts.py            Deterministic fallback seeds
│       ├── solver.py              Full-pose, position-only, and target solvers
│       └── interface.py           Kinematics interface adapter and wrappers
└── simulation/
    ├── robot_model.py            UR5 model loading
    ├── simulator.py              Single-window simulator, scene, and loop
    └── robot_controller.py       Joint commands and smooth motion updates
```

## Development setup

The stack is Python with Tkinter for the GUI, NumPy for numerical operations,
and PyBullet for visualization. ``Pillow`` enables smooth frame scaling in the
fallback canvas, and ``python-xlib`` is used on Linux/X11 to embed PyBullet's
native OpenGL window; both are installed from ``requirements.txt``. Use a
graphical desktop session with Tkinter available to run the interface.

Run the application from the repository root once the entry point and
dependency list are complete.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python main.py
```

## Team Roles & Task Division

| Member | Role | Core Responsibilities & Related Chapter | Target Module |
| :--- | :--- | :--- | :--- |
| **Member 1** (علیرضا سعادتمند) | **Simulator & Forward Kinematics** | Set up the 3D simulation environment (UR5 model), camera, and joint angle updates (Chapter 3) | `simulation/`, `robotics/forward_kinematics/` |
| **Member 2** (ابوالفضل شاکری) | **Math Core & Orientation** | Implement quaternion and $SE(3)$ transformations, incremental rotations, and gimbal lock prevention (Chapter 2) | `robotics/quaternion.py`, `robotics/transformations.py` |
| **Member 3** (آرش گندم کار) | **Real-Time Inverse Kinematics** | Compute joint angles from the target pose in real time and handle workspace limits and singularities (Chapter 4) | `robotics/inverse_kinematics/` |
| **Member 4** (علی کمالی فر, `ali-kmli`) | **UI & System Integration** | Build the Tkinter GUI (sliders and keyboard controls), main control loop, and final documentation | `gui/`, `main.py` |
