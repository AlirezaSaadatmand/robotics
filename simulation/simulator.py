from math import pi
from pathlib import Path
from time import sleep

import pybullet as bullet
import pybullet_data


UR5_MODEL = Path(__file__).resolve().parent / "assets" / "ur5" / "ur5.urdf"
HOME_POSE = {
    "shoulder_pan_joint": 0,
    "shoulder_lift_joint": -pi / 2,
    "elbow_joint": pi / 2,
    "wrist_1_joint": -pi / 2,
    "wrist_2_joint": -pi / 2,
    "wrist_3_joint": 0,
}
TIME_STEP = 1 / 240


def load_scene(client_id):
    bullet.setAdditionalSearchPath(pybullet_data.getDataPath(), physicsClientId=client_id)
    bullet.setGravity(0, 0, -9.81, physicsClientId=client_id)
    bullet.setTimeStep(TIME_STEP, physicsClientId=client_id)
    bullet.loadURDF("plane.urdf", physicsClientId=client_id)

    robot_id = bullet.loadURDF(
        str(UR5_MODEL),
        useFixedBase=True,
        flags=bullet.URDF_USE_INERTIA_FROM_FILE,
        physicsClientId=client_id,
    )

    # Set the initial angles and hold them against gravity.
    for joint_index in range(bullet.getNumJoints(robot_id, physicsClientId=client_id)):
        joint_info = bullet.getJointInfo(robot_id, joint_index, physicsClientId=client_id)
        joint_name = joint_info[1].decode()
        if joint_name in HOME_POSE:
            angle = HOME_POSE[joint_name]
            bullet.resetJointState(robot_id, joint_index, angle, physicsClientId=client_id)
            bullet.setJointMotorControl2(
                robot_id,
                joint_index,
                bullet.POSITION_CONTROL,
                targetPosition=angle,
                force=joint_info[10],
                physicsClientId=client_id,
            )


def run_simulation():
    client_id = bullet.connect(bullet.GUI)
    try:
        load_scene(client_id)
        bullet.configureDebugVisualizer(bullet.COV_ENABLE_GUI, 0, physicsClientId=client_id)
        bullet.resetDebugVisualizerCamera(
            cameraDistance=1.05,
            cameraYaw=45,
            cameraPitch=-25,
            cameraTargetPosition=(0.2, 0, 0.35),
            physicsClientId=client_id,
        )

        while bullet.isConnected(client_id):
            bullet.stepSimulation(physicsClientId=client_id)
            sleep(TIME_STEP)
    except KeyboardInterrupt:
        pass
    finally:
        if bullet.isConnected(client_id):
            bullet.disconnect(client_id)
