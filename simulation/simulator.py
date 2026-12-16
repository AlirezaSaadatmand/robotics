"""Real-time UR5 simulator with a Tkinter joint controller and FK feedback.

Run ``python main.py`` to open the PyBullet view together with a Tkinter window
containing one slider per joint, keyboard increment keys for every joint, and a
reset button.  The Tkinter controls follow the same style as the existing
``gui`` controls; the simulation loop advances the robot in real time and shows
the forward-kinematics tool pose beside PyBullet's simulated tool pose.
"""

from __future__ import annotations

from math import degrees, radians
from time import perf_counter
from typing import Sequence

import pybullet as bullet
import pybullet_data

from config.robot_config import (
    SIMULATION_TIME_STEP,
    UR5_HOME_JOINTS,
    UR5_JOINT_NAMES,
    UR5_URDF_PATH,
)
from robotics import quaternion as quat
from robotics.forward_kinematics import forward_kinematics
from simulation.robot_controller import RobotController
from simulation.robot_model import RobotModel

# Backwards-compatible module constants.
UR5_MODEL = UR5_URDF_PATH
HOME_POSE = dict(zip(UR5_JOINT_NAMES, UR5_HOME_JOINTS))
TIME_STEP = SIMULATION_TIME_STEP

SUBSTEPS_PER_GUI_FRAME = 4
GUI_FRAME_PERIOD = TIME_STEP * SUBSTEPS_PER_GUI_FRAME  # 60 Hz


def load_scene(client_id: int) -> RobotModel:
    """Load the ground plane and UR5 into ``client_id`` and set the home pose."""
    bullet.setAdditionalSearchPath(
        pybullet_data.getDataPath(), physicsClientId=client_id
    )
    bullet.setGravity(0.0, 0.0, -9.81, physicsClientId=client_id)
    bullet.setTimeStep(TIME_STEP, physicsClientId=client_id)
    bullet.loadURDF("plane.urdf", physicsClientId=client_id)

    model = RobotModel(client_id)
    model.reset_to_home()
    return model


def setup_camera(client_id: int) -> None:
    """Configure the default camera view of the UR5."""
    bullet.configureDebugVisualizer(bullet.COV_ENABLE_GUI, 0, physicsClientId=client_id)
    bullet.resetDebugVisualizerCamera(
        cameraDistance=1.35,
        cameraYaw=45,
        cameraPitch=-25,
        cameraTargetPosition=(0.15, 0.0, 0.35),
        physicsClientId=client_id,
    )


def _create_tool_axes(client_id: int) -> list[int]:
    colors = ((1.0, 0.15, 0.15), (0.15, 0.85, 0.15), (0.2, 0.35, 1.0))
    return [
        bullet.addUserDebugLine(
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            color,
            lineWidth=2.0,
            lifeTime=0.0,
            physicsClientId=client_id,
        )
        for color in colors
    ]


def _update_tool_axes(
    axis_ids: Sequence[int],
    position: Sequence[float],
    orientation: Sequence[float],
    client_id: int,
    *,
    length: float = 0.12,
) -> None:
    axes = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    colors = ((1.0, 0.15, 0.15), (0.15, 0.85, 0.15), (0.2, 0.35, 1.0))
    origin = [float(value) for value in position]
    for axis_id, axis, color in zip(axis_ids, axes, colors):
        direction = quat.rotate_vector(orientation, axis)
        endpoint = [origin[i] + length * direction[i] for i in range(3)]
        bullet.addUserDebugLine(
            origin,
            endpoint,
            color,
            lineWidth=2.0,
            lifeTime=0.0,
            replaceItemUniqueId=axis_id,
            physicsClientId=client_id,
        )


def _format_feedback(
    model: RobotModel,
    controller: RobotController,
    text_item_id: int,
    client_id: int,
) -> int:
    joints = model.get_joint_positions()
    fk_pose = forward_kinematics(joints)
    sim_pose = model.get_tool_pose()

    position_error = sum(
        (a - b) ** 2 for a, b in zip(fk_pose.position, sim_pose.position)
    ) ** 0.5
    orientation_error = quat.rotation_distance(
        fk_pose.orientation, sim_pose.orientation
    )

    joint_degrees = "  ".join(
        f"J{i + 1}={degrees(q):6.1f}" for i, q in enumerate(joints)
    )
    status = controller.last_error or "tracking"
    text = (
        f"FK tool: x={fk_pose.position[0]:.3f}  "
        f"y={fk_pose.position[1]:.3f}  z={fk_pose.position[2]:.3f} m\n"
        f"FK vs PyBullet: pos={position_error * 1000.0:.2f} mm  "
        f"ori={degrees(orientation_error):.2f} deg\n"
        f"{joint_degrees}\n"
        f"Status: {status}"
    )
    return bullet.addUserDebugText(
        text,
        [-0.25, 0.0, 1.0],
        textColorRGB=[0.95, 0.95, 0.95],
        textSize=1.0,
        lifeTime=0.0,
        replaceItemUniqueId=text_item_id,
        physicsClientId=client_id,
    )


def _feedback_text(model: RobotModel, controller: RobotController) -> str:
    joints = model.get_joint_positions()
    fk_pose = forward_kinematics(joints)
    sim_pose = model.get_tool_pose()
    position_error = sum(
        (a - b) ** 2 for a, b in zip(fk_pose.position, sim_pose.position)
    ) ** 0.5
    orientation_error = quat.rotation_distance(
        fk_pose.orientation, sim_pose.orientation
    )
    qx, qy, qz, qw = fk_pose.orientation
    status = controller.last_error or "tracking target"
    return (
        f"FK tool: X={fk_pose.position[0]:.3f}  "
        f"Y={fk_pose.position[1]:.3f}  Z={fk_pose.position[2]:.3f} m\n"
        f"FK quaternion: qx={qx:.3f} qy={qy:.3f} qz={qz:.3f} qw={qw:.3f}\n"
        f"FK vs PyBullet: {position_error * 1000.0:.2f} mm, "
        f"{degrees(orientation_error):.2f} deg\n"
        f"Status: {status}"
    )


def _step_simulation(
    model: RobotModel,
    controller: RobotController,
    substeps: int = 1,
) -> None:
    for _ in range(substeps):
        controller.update(TIME_STEP)
        model.step()


def _run_headless(max_steps: int | None) -> None:
    client_id = bullet.connect(bullet.DIRECT)
    try:
        model = load_scene(client_id)
        controller = RobotController(model)
        setup_camera(client_id)
        step_index = 0
        while bullet.isConnected(client_id):
            _step_simulation(model, controller)
            step_index += 1
            if max_steps is not None and step_index >= max_steps:
                break
    finally:
        if bullet.isConnected(client_id):
            bullet.disconnect(client_id)


def _run_with_gui(max_steps: int | None) -> None:
    import tkinter as tk
    from tkinter import ttk

    from gui.joint_controls import create_joint_controls

    client_id = bullet.connect(bullet.GUI)
    window = None
    try:
        model = load_scene(client_id)
        controller = RobotController(model)
        setup_camera(client_id)
        axis_ids = _create_tool_axes(client_id)
        text_item_id = -1

        window = tk.Tk()
        window.title("UR5 Virtual Teleoperation - Joint Control")
        window.minsize(420, 360)

        status_label = ttk.Label(
            window,
            text="FK status: Ready",
            padding=12,
        )
        status_label.pack(anchor="w")

        joint_limits_deg = tuple(
            (degrees(lower), degrees(upper))
            for lower, upper in model.get_joint_limits()
        )
        initial_joints_deg = tuple(degrees(q) for q in UR5_HOME_JOINTS)

        def handle_joint_change(joints_deg):
            target = tuple(radians(value) for value in joints_deg)
            controller.set_joint_goal(target)

        def handle_reset():
            controller.reset()
            status_label.configure(text="FK status: Reset to home")

        controls_frame, _sliders = create_joint_controls(
            window,
            joint_names=UR5_JOINT_NAMES,
            joint_limits_deg=joint_limits_deg,
            initial_joints_deg=initial_joints_deg,
            on_change=handle_joint_change,
            on_reset=handle_reset,
        )
        controls_frame.pack(fill="x", padx=12, pady=4)

        feedback_label = ttk.Label(
            window,
            text="",
            padding=12,
            justify="left",
        )
        feedback_label.pack(anchor="w")

        running = True
        step_index = 0
        next_frame = perf_counter()

        def close_window(*_args):
            nonlocal running
            running = False
            if window is not None:
                try:
                    window.destroy()
                except tk.TclError:
                    pass

        def tick():
            nonlocal running, step_index, next_frame, text_item_id

            if not running:
                return
            if not bullet.isConnected(client_id):
                close_window()
                return

            _step_simulation(model, controller, SUBSTEPS_PER_GUI_FRAME)
            step_index += SUBSTEPS_PER_GUI_FRAME

            if step_index % 12 == 0:
                fk_pose = forward_kinematics(model.get_joint_positions())
                _update_tool_axes(
                    axis_ids, fk_pose.position, fk_pose.orientation, client_id
                )
                text_item_id = _format_feedback(
                    model, controller, text_item_id, client_id
                )
                feedback_label.configure(text=_feedback_text(model, controller))
                status_label.configure(
                    text=(
                        "FK status: "
                        + (controller.last_error or "tracking joint targets")
                    )
                )

            if max_steps is not None and step_index >= max_steps:
                close_window()
                return

            next_frame += GUI_FRAME_PERIOD
            remaining = next_frame - perf_counter()
            if remaining < 0.0:
                next_frame = perf_counter()
                remaining = 0.0
            window.after(max(1, int(remaining * 1000)), tick)

        window.protocol("WM_DELETE_WINDOW", close_window)
        window.after(0, tick)
        window.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if bullet.isConnected(client_id):
            bullet.disconnect(client_id)


def run_simulation(*, use_gui: bool = True, max_steps: int | None = None) -> None:
    """Run the UR5 simulation with a real-time joint controller.

    With ``use_gui=True`` (default) the PyBullet 3D view opens alongside the
    Tkinter joint control window.  ``use_gui=False`` runs a headless DIRECT
    simulation, useful for tests.
    """
    if use_gui:
        _run_with_gui(max_steps)
    else:
        _run_headless(max_steps)


if __name__ == "__main__":
    run_simulation()
