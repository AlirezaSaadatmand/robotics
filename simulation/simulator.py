"""Real-time UR5 simulator with an embedded robot view and WASD controller.

Run ``python main.py`` to open a single Tkinter window: the rendered UR5 view
fills most of the window and the controller sidebar occupies a narrow strip on
the right.  ``W``/``S`` jog the active joint smoothly (hold for continuous
motion), ``A``/``D`` select a joint, and ``R`` resets to the home
configuration.  Drag with the left mouse button to orbit the camera,
right-drag to pan, use the wheel to zoom, and double-click to reset the view.
The simulation loop advances the robot in real time and shows the
forward-kinematics tool pose beside PyBullet's simulated tool pose.
"""

from __future__ import annotations

from math import degrees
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


def _create_environment(client_id: int) -> None:
    """Add a studio-style floor and subtle reference grid."""
    floor_visual = bullet.createVisualShape(
        bullet.GEOM_BOX,
        halfExtents=[6.0, 6.0, 0.04],
        rgbaColor=[0.62, 0.66, 0.72, 1.0],
        physicsClientId=client_id,
    )
    floor_collision = bullet.createCollisionShape(
        bullet.GEOM_BOX,
        halfExtents=[6.0, 6.0, 0.04],
        physicsClientId=client_id,
    )
    floor_id = bullet.createMultiBody(
        baseMass=0.0,
        baseCollisionShapeIndex=floor_collision,
        baseVisualShapeIndex=floor_visual,
        basePosition=[0.0, 0.0, -0.04],
        physicsClientId=client_id,
    )
    try:
        # A near-matte floor avoids a distracting highlight blob.
        bullet.changeVisualShape(
            floor_id,
            -1,
            specularColor=[0.02, 0.02, 0.03],
            physicsClientId=client_id,
        )
    except Exception:
        pass

    extent = 4.0
    spacing = 0.25
    count = int(round(extent / spacing))
    for index in range(-count, count + 1):
        value = index * spacing
        if index == 0:
            color = (0.33, 0.37, 0.45)
            line_width = 1.5
        elif index % 4 == 0:
            color = (0.44, 0.49, 0.57)
            line_width = 1.2
        else:
            color = (0.53, 0.57, 0.64)
            line_width = 1.0
        bullet.addUserDebugLine(
            [value, -extent, 0.002],
            [value, extent, 0.002],
            color,
            lineWidth=line_width,
            lifeTime=0.0,
            physicsClientId=client_id,
        )
        bullet.addUserDebugLine(
            [-extent, value, 0.002],
            [extent, value, 0.002],
            color,
            lineWidth=line_width,
            lifeTime=0.0,
            physicsClientId=client_id,
        )


def _style_robot(client_id: int, robot_id: int) -> None:
    """Give the UR5 a clean two-tone finish that reads well under shading."""
    palette = (
        (0.15, 0.18, 0.22, 1.0),  # base pedestal
        (0.30, 0.39, 0.50, 1.0),  # shoulder
        (0.69, 0.71, 0.75, 1.0),  # upper arm
        (0.69, 0.71, 0.75, 1.0),  # forearm
        (0.30, 0.39, 0.50, 1.0),  # wrist 1
        (0.69, 0.71, 0.75, 1.0),  # wrist 2
        (0.30, 0.39, 0.50, 1.0),  # wrist 3
    )
    specular = [0.38, 0.42, 0.48]
    for link_index, rgba in enumerate(palette):
        try:
            bullet.changeVisualShape(
                robot_id,
                link_index,
                rgbaColor=list(rgba),
                specularColor=specular,
                physicsClientId=client_id,
            )
        except Exception:
            break


def load_scene(client_id: int) -> RobotModel:
    """Load the floor, UR5 into ``client_id`` and set the home pose."""
    bullet.setAdditionalSearchPath(
        pybullet_data.getDataPath(), physicsClientId=client_id
    )
    bullet.setGravity(0.0, 0.0, -9.81, physicsClientId=client_id)
    bullet.setTimeStep(TIME_STEP, physicsClientId=client_id)
    _create_environment(client_id)

    model = RobotModel(client_id)
    _style_robot(client_id, model.robot_id)
    model.reset_to_home()
    return model


def setup_camera(client_id: int) -> None:
    """Configure the default camera view of the UR5."""
    bullet.configureDebugVisualizer(bullet.COV_ENABLE_GUI, 0, physicsClientId=client_id)
    bullet.configureDebugVisualizer(
        bullet.COV_ENABLE_SHADOWS, 1, physicsClientId=client_id
    )
    bullet.resetDebugVisualizerCamera(
        cameraDistance=0.74,
        cameraYaw=43.8,
        cameraPitch=-16.8,
        cameraTargetPosition=(0.05, 0.0, 0.50),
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
    from gui.robot_view import (
        NativeRobotView,
        RobotView,
        hide_pybullet_windows,
        list_pybullet_windows,
        native_embedding_available,
        preload_egl_renderer,
    )

    # Remember any PyBullet windows that already exist (for example from
    # another running instance) so we only embed the window we create.
    existing_windows = (
        list_pybullet_windows() if native_embedding_available() else set()
    )

    client_id: int | None = None
    use_native = False
    window = None
    try:
        if native_embedding_available():
            try:
                client_id = bullet.connect(bullet.GUI)
                # Hide PyBullet's top-level window until it is reparented into
                # the Tk frame, avoiding a separate window flashing on screen.
                hide_pybullet_windows(ignore_ids=existing_windows)
                use_native = True
            except Exception:
                if client_id is not None and bullet.isConnected(client_id):
                    try:
                        bullet.disconnect(client_id)
                    except Exception:
                        pass
                client_id = None
                use_native = False

        if not use_native:
            client_id = bullet.connect(bullet.DIRECT)
            # The EGL plugin must exist before the scene is loaded so it
            # registers every visual shape.
            preload_egl_renderer(client_id)

        model = load_scene(client_id)
        controller = RobotController(model)
        setup_camera(client_id)

        window = tk.Tk()
        window.title("UR5 Virtual Teleoperation")
        window.minsize(920, 660)

        screen_w = window.winfo_screenwidth()
        screen_h = window.winfo_screenheight()
        win_w = min(1240, max(920, screen_w - 80))
        win_h = min(800, max(660, screen_h - 100))
        pos_x = max(0, (screen_w - win_w) // 2)
        pos_y = max(0, (screen_h - win_h) // 2)
        window.geometry(f"{win_w}x{win_h}+{pos_x}+{pos_y}")

        # The robot view takes all remaining space; the controller sidebar has
        # a fixed narrow width on the right.
        window.grid_columnconfigure(0, weight=1, minsize=520)
        window.grid_columnconfigure(1, weight=0)
        window.grid_rowconfigure(0, weight=1)

        robot_view = (
            NativeRobotView(window, width=880, height=760)
            if use_native
            else RobotView(window, width=880, height=760)
        )
        robot_view.grid(row=0, column=0, sticky="nsew")

        sidebar = ttk.Frame(window, width=340)
        sidebar.pack_propagate(False)
        sidebar.grid(row=0, column=1, sticky="ns", padx=(8, 10), pady=10)

        joint_limits_deg = tuple(
            (degrees(lower), degrees(upper))
            for lower, upper in model.get_joint_limits()
        )
        initial_joints_deg = tuple(degrees(q) for q in UR5_HOME_JOINTS)

        def handle_jog(joint_index, delta_radians):
            controller.jog_joint(joint_index, delta_radians)

        def handle_reset():
            controller.reset()

        control_panel = create_joint_controls(
            sidebar,
            joint_names=UR5_JOINT_NAMES,
            joint_limits_deg=joint_limits_deg,
            initial_joints_deg=initial_joints_deg,
            on_jog=handle_jog,
            on_reset=handle_reset,
        )
        control_panel.pack(fill="x")
        control_panel.bind_keys(window)

        feedback_label = ttk.Label(
            sidebar,
            text="",
            padding=(4, 8, 4, 4),
            justify="left",
            wraplength=312,
            font=("TkDefaultFont", -7),
        )
        feedback_label.pack(fill="x", anchor="w")

        ttk.Label(
            sidebar,
            text=(
                "View: left-drag orbit · right/middle-drag pan\n"
                "Wheel zoom · double-click reset"
            ),
            padding=(4, 8, 4, 4),
            justify="left",
            wraplength=312,
            font=("TkDefaultFont", -7),
            foreground="#64748b",
        ).pack(fill="x", anchor="w")

        if use_native:
            try:
                window.update()
                robot_view.attach(client_id, ignore_window_ids=existing_windows)
                robot_view.apply_camera(client_id)
            except Exception:
                # If embedding fails, reconnect headless and use the
                # software/EGL canvas renderer in the same window layout.
                try:
                    robot_view.destroy()
                except Exception:
                    pass
                if client_id is not None and bullet.isConnected(client_id):
                    try:
                        bullet.disconnect(client_id)
                    except Exception:
                        pass
                client_id = bullet.connect(bullet.DIRECT)
                preload_egl_renderer(client_id)
                model = load_scene(client_id)
                controller = RobotController(model)
                setup_camera(client_id)
                use_native = False
                robot_view = RobotView(window, width=880, height=760)
                robot_view.grid(row=0, column=0, sticky="nsew")
                window.update_idletasks()

        running = True
        step_index = 0
        last_tick = perf_counter()
        accumulator = 0.0
        last_feedback: str | None = None
        last_render_joints: tuple[float, ...] | None = None
        render_failed = False
        max_substeps = SUBSTEPS_PER_GUI_FRAME * 8

        def close_window(*_args):
            nonlocal running
            if not running:
                return
            running = False
            # Disconnect PyBullet before Tk destroys the host frame so the
            # embedded OpenGL window is shut down cleanly by PyBullet.
            if client_id is not None and bullet.isConnected(client_id):
                try:
                    bullet.disconnect(client_id)
                except Exception:
                    pass
            if window is not None:
                try:
                    window.destroy()
                except tk.TclError:
                    pass

        def update_ui():
            nonlocal last_feedback, last_render_joints, render_failed
            joints = model.get_joint_positions()
            control_panel.update_joint_angles(joints, controller.goal_joints)
            moving_visually = last_render_joints is not None and any(
                abs(a - b) > 1e-4
                for a, b in zip(joints, last_render_joints)
            )
            # Quantize the visual key to 1e-3 rad (~0.06 deg, sub-pixel) so
            # tiny settling motion does not force unnecessary redraws.
            visual_key = tuple(round(value, 3) for value in joints)
            try:
                robot_view.render(
                    client_id, scene_key=visual_key, moving=moving_visually
                )
                render_failed = False
            except Exception:
                # Keep the controller usable even if camera rendering fails.
                if not render_failed:
                    robot_view.show_message("Robot view unavailable")
                    render_failed = True
            last_render_joints = joints
            feedback = _feedback_text(model, controller)
            if feedback != last_feedback:
                last_feedback = feedback
                feedback_label.configure(text=feedback)

        def tick():
            nonlocal running, step_index, last_tick, accumulator

            if not running:
                return
            if client_id is not None and not bullet.isConnected(client_id):
                close_window()
                return

            tick_start = perf_counter()
            elapsed = max(0.0, tick_start - last_tick)
            last_tick = tick_start

            # Fixed-step physics with a real-time accumulator keeps motion
            # smooth and consistent even when a software camera frame takes
            # longer than one display tick.
            accumulator += elapsed
            substeps = 0
            while accumulator >= TIME_STEP and substeps < max_substeps:
                controller.update(TIME_STEP)
                model.step()
                accumulator -= TIME_STEP
                substeps += 1
            if substeps >= max_substeps:
                accumulator = 0.0
            step_index += substeps

            update_ui()

            if max_steps is not None and step_index >= max_steps:
                close_window()
                return

            # Schedule relative to the start of this tick so rendering time
            # does not add an extra idle delay between frames.
            frame_elapsed = perf_counter() - tick_start
            delay_ms = max(1, int((GUI_FRAME_PERIOD - frame_elapsed) * 1000))
            window.after(delay_ms, tick)

        window.protocol("WM_DELETE_WINDOW", close_window)
        window.after(0, tick)
        window.focus_force()
        window.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if window is not None:
            try:
                window.destroy()
            except Exception:
                pass
        if client_id is not None and bullet.isConnected(client_id):
            try:
                bullet.disconnect(client_id)
            except Exception:
                pass


def run_simulation(*, use_gui: bool = True, max_steps: int | None = None) -> None:
    """Run the UR5 simulation with a real-time joint controller.

    With ``use_gui=True`` (default) one Tkinter window shows the embedded
    PyBullet robot view together with the WASD controller panel.
    ``use_gui=False`` runs a headless DIRECT simulation, useful for tests.
    """
    if use_gui:
        _run_with_gui(max_steps)
    else:
        _run_headless(max_steps)


if __name__ == "__main__":
    run_simulation()
