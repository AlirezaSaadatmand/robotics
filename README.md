## Team Roles & Task Division

| Member | Role | Core Responsibilities & Related Chapter | Target Module |
| :--- | :--- | :--- | :--- |
| **Member 1** (`[Name]`) | **Simulator & Forward Kinematics** | Set up the 3D simulation environment (UR5 model), camera, and joint angle updates (Chapter 3) | `simulator.py` |
| **Member 2** (`[Name]`) | **Math Core & Orientation** | Implement Quaternion / $SE(3)$ transformations, incremental rotations, and Gimbal Lock prevention (Chapter 2) | `orientation_math.py` |
| **Member 3** (`[Name]`) | **Real-Time Inverse Kinematics** | Compute joint angles from target pose in real-time and handle workspace limits/singularities (Chapter 4) | `ik_solver.py` |
| **Member 4** (`ali-kmli`) | **UI & System Integration** | Build the Tkinter/PyQt GUI (sliders & keyboard controls), main control loop, and final documentation | `main_ui.py` |# modern robotics
