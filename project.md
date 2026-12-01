# Project 5 — Virtual Teleoperation with the UR5

## Objective

Build a desktop application that lets an operator command the position and orientation of a simulated UR5 end effector. A control change updates the target pose, inverse kinematics computes a joint configuration, and the simulator moves the arm toward that configuration. The interface shows the target pose, current tool pose, and solver status.

## Planned stack

Use Python for the application, Tkinter for operator controls, NumPy for pose and kinematics calculations, and PyBullet for the 3D robot view and joint state. The simulator can load an existing UR5 model. Use the same joint order, base frame, tool frame, and geometric parameters in the model and the kinematics.

## Operator controls

- Use X, Y, and Z sliders and keyboard increments to change the target position in the robot base frame.
- Provide positive and negative orientation increments about each base-frame axis. Compose each increment with the target orientation so successive rotations accumulate.
- Display the requested position and orientation alongside the current end-effector pose. Report whether the solver accepted the target or failed to reach it.
- Provide a reset control that restores the robot to its home joint configuration and synchronizes the target and GUI controls with the corresponding tool pose.

## Pose and kinematics conventions

Represent the target as a three-element position in metres and a unit quaternion `(qx, qy, qz, qw)` with the scalar last. Validate finite values, reject a zero quaternion, and normalize orientation after composition. Unit quaternions allow the controls to pass through orientations where an Euler-angle representation encounters gimbal lock.

For a rotation about a base-frame axis, left-multiply the target quaternion by the increment using the Hamilton product.

The homogeneous transform `T_base_tool` maps tool-frame coordinates into the robot base frame. Its upper-left `3 × 3` block is the rotation converted from the quaternion, and its upper-right column is the position. The last row is `(0, 0, 0, 1)`. Store joint angles in radians in UR5 model order.

Forward kinematics maps the six joint angles to `T_base_tool`. Inverse kinematics takes a target pose and a seed joint configuration. Seed each solve with the previous accepted configuration, using the current robot configuration at startup. Measure convergence using both position and orientation error, bound the solve, and enforce joint limits. Handle near-singular Jacobians, unreachable poses, and exhausted iterations by returning a solver result that the controller can report.

## Module interfaces

```mermaid
flowchart LR
    GUI[Position and orientation controls] --> Pose[Target pose]
    Pose --> IK[Inverse kinematics]
    IK --> Controller[Joint controller]
    Controller --> Simulator[PyBullet UR5]
    Simulator --> Feedback[Current pose and status]
    IK --> Feedback
```

| Module | Planned responsibility |
| --- | --- |
| `main.py` | Start the application and connect the window, joint controller, and simulator. |
| `config/robot_config.py` | Define UR5 geometry, joint order and limits, the home configuration, and motion bounds. |
| `gui/main_window.py` | Collect target changes and display the simulator view, current pose, and IK status. |
| `gui/position_controls.py`, `gui/orientation_controls.py` | Edit the position and compose incremental quaternion rotations. |
| `robotics/quaternion.py`, `robotics/transformations.py` | Validate and compose rotations, convert between quaternions and rotation matrices, and convert poses to and from SE(3) transforms. |
| `robotics/forward_kinematics.py` | Compute the tool pose from joint angles and provide the Jacobian if used by the IK solver. |
| `robotics/inverse_kinematics.py` | Solve for joint angles from the target pose and seed. Return a success flag, candidate angles, and position and orientation errors. |
| `simulation/robot_model.py`, `simulation/simulator.py` | Load the UR5, map its joint and tool identifiers, read joint and tool state, and render the camera view. |
| `simulation/robot_controller.py` | Accept successful IK results as joint goals and advance the robot toward them with bounded joint motion. On rejection, continue tracking the previous accepted goal and report the failure. |

The update loop should process the latest requested pose while continuing to render and display feedback. Apply new motion commands only for successful solutions to the current target.

## Implementation sequence

1. Load the UR5 model and identify its six joints and end-effector frame.
2. Implement quaternion and SE(3) operations, then check forward kinematics against the simulator at several joint configurations.
3. Implement seeded IK and test nearby reachable poses, unreachable targets, and configurations near singularity.
4. Connect the GUI controls to the controller and simulator, then test motion, feedback, and reset through the application.

## Acceptance checks

| Check | Expected result |
| --- | --- |
| Start the application | The UR5 appears at its configured home pose. Joint state and the current tool pose are available. |
| Change X, Y, or Z from a reachable pose | The target updates along the selected axis and the tool reaches it within the configured pose tolerances. |
| Compose rotations about different axes | The target quaternion stays unit length and the tool tracks the composed orientation for reachable poses. |
| Compare model and kinematics | Forward kinematics and the simulator report the same tool pose within numerical tolerance for several joint configurations. |
| Request an unreachable or unsolved pose | The interface reports failure and the robot tracks its last accepted goal. |
| Make small or rapid target changes | The robot moves within configured limits and the controls and view stay responsive. |
| Reset | The robot, target controls, and feedback return to the home state. |

## Assignment deliverables

- A GitHub repository with source, documentation, and a commit history showing development over time.
- A final PDF report explaining the mathematics and control flow, with representative plots and simulator screenshots.
- A three-minute demonstration video with a verbal explanation by a team member.
- A presentation covering the project and a related research paper. The suggested paper is Joan Solà’s *Quaternion kinematics for the error-state Kalman filter*. Explain how its treatment of rotations relates to the project’s pose representation. [Paper](https://arxiv.org/abs/1711.02508)
- An individual oral defense. Each of the five team members should be able to explain the full system.

Credit external code, models, and mathematical references where they are used. See the team’s module assignments in the [README](README.md).

## Technical references

- *Modern Robotics* material on rigid-body motions and kinematics. [Book and companion software](https://modernrobotics.northwestern.edu/)
- Universal Robots’ published link geometry and Denavit–Hartenberg parameters. [Robot motion DH parameters](https://www.universal-robots.com/developer/hardware-and-motion/robot-motion-dh-parameters/)
- Bullet Physics documentation and Python simulator source. [Bullet Physics repository](https://github.com/bulletphysics/bullet3)
