# UR5 Virtual Teleoperation

Modern Robotics Project 5 will let a user move a simulated UR5 end effector by
adjusting its target position and orientation. A Python GUI will send each
target to an inverse kinematics solver, which computes joint angles for the
simulator.

The Python package scaffold is in place. Detailed requirements, module
interfaces, and acceptance checks are in the [project specification](project.md).

## Planned controls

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
├── requirements.txt
├── main.py                       Application entry point
├── config/
│   └── robot_config.py           UR5 geometry, joint limits, and home configuration
├── gui/
│   ├── main_window.py            Window, controls, and live feedback
│   ├── position_controls.py      Position sliders and keyboard input
│   └── orientation_controls.py   Incremental rotation controls
├── robotics/
│   ├── quaternion.py             Quaternion math and conversions
│   ├── transformations.py       Pose and SE(3) operations
│   ├── forward_kinematics.py      Joint angles to end-effector pose
│   └── inverse_kinematics.py      Target pose to joint angles
└── simulation/
    ├── robot_model.py            UR5 model loading
    ├── simulator.py              PyBullet scene and camera
    └── robot_controller.py       Joint commands and motion updates
```

## Development setup

The planned stack is Python with Tkinter for the GUI, NumPy for numerical
operations, and PyBullet for visualization. Use a graphical desktop session
with Tkinter available to run the interface.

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
| **Member 1** (علیرضا سعادتمند) | **Simulator & Forward Kinematics** | Set up the 3D simulation environment (UR5 model), camera, and joint angle updates (Chapter 3) | `simulation/`, `robotics/forward_kinematics.py` |
| **Member 2** (ابوالقضل شاکری) | **Math Core & Orientation** | Implement quaternion and $SE(3)$ transformations, incremental rotations, and gimbal lock prevention (Chapter 2) | `robotics/quaternion.py`, `robotics/transformations.py` |
| **Member 3** (آرش گندوم کار) | **Real-Time Inverse Kinematics** | Compute joint angles from the target pose in real time and handle workspace limits and singularities (Chapter 4) | `robotics/inverse_kinematics.py` |
| **Member 4** (علی کمالی فر, `ali-kmli`) | **UI & System Integration** | Build the Tkinter GUI (sliders and keyboard controls), main control loop, and final documentation | `gui/`, `main.py` |
