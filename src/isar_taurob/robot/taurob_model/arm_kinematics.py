"""Forward kinematics of the Taurob 4-DOF arm, derived from the robot's TF tree.

The chain is base_link -> chassis_link -> arm_flange_link -> arm_link_1..4 ->
sensorhead_camera_assembly_center_link -> camera_sensorhead_rgb_link ->
camera_sensorhead_rgb_optical. Static transforms are taken from /tf_static. Each
joint transform is a fixed translation plus extrinsic xyz Euler angles, with the
joint value entering one angle as `sign * joint + offset`. These models were fitted
from recorded /tf against /joint_states and reproduce /tf within 7 mm and 0.3 deg.
"""

import math
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

# base_link -> chassis_link -> arm_flange_link (pure translation)
JOINT_1_AXIS_IN_BASE_LINK = np.array([0.147, 0.035, 0.354])

# Value of joint 1 at which the arm points along the x-axis of base_link
JOINT_1_AT_ZERO_YAW: float = 2.0071


def _transform(
    translation: tuple[float, float, float] = (0.0, 0.0, 0.0),
    euler_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = Rotation.from_euler("xyz", euler_xyz).as_matrix()
    matrix[:3, 3] = translation
    return matrix


# arm_link_4 -> sensorhead_camera_assembly_center_link -> camera_sensorhead_rgb_link
# -> camera_sensorhead_rgb_optical (the optical z-axis is the viewing direction)
_LINK_4_TO_RGB_OPTICAL: np.ndarray = (
    _transform((0.160, 0.189, 0.043), (-math.pi / 2, 0.0, math.pi / 2))
    @ _transform((0.0, 0.0, -0.020))
    @ _transform(euler_xyz=(-math.pi / 2, 0.0, -math.pi / 2))
)


def link_4_in_base_link(j1: float, j2: float, j3: float, j4: float) -> np.ndarray:
    """Homogeneous transform base_link -> arm_link_4"""
    return (
        _transform(tuple(JOINT_1_AXIS_IN_BASE_LINK))
        @ _transform(euler_xyz=(0.0, 0.0, j1 - JOINT_1_AT_ZERO_YAW))
        @ _transform((0.0, -0.0592, 0.079), (math.pi / 2, 3.3516 - j2, 0.0))
        @ _transform((-0.4167, 0.0, 0.0902), (0.0, 0.0, j3 - 0.2396))
        @ _transform((0.611, 0.0, -0.116), (math.pi, 0.0, 3.1067 - j4))
    )


def camera_in_base_link(j1: float, j2: float, j3: float, j4: float) -> np.ndarray:
    """Homogeneous transform base_link -> camera_sensorhead_rgb_optical"""
    return link_4_in_base_link(j1, j2, j3, j4) @ _LINK_4_TO_RGB_OPTICAL


@dataclass(frozen=True)
class InspectionGeometry:
    """Arm geometry for a fixed joint 2 and joint 3, expressed in a frame that has
    its origin at the joint 1 axis (at base_link height) and is yawed with joint 1.

    With joints 2 and 3 fixed, the joint 4 axis is horizontal and perpendicular to
    the vertical plane that contains the camera's optical axis.
    """

    # Horizontal offset of the optical-axis plane from the joint 1 axis
    camera_lateral_offset: float
    # Horizontal distance from the joint 1 axis to the joint 4 axis
    joint_4_axis_forward: float
    # Height of the joint 4 axis above base_link
    joint_4_axis_height: float
    # Perpendicular distance from the joint 4 axis to the optical axis
    camera_axis_offset: float
    # Optical-axis pitch (up positive) is camera_pitch_at_zero_joint_4 - joint 4
    camera_pitch_at_zero_joint_4: float


def inspection_geometry(j2: float, j3: float) -> InspectionGeometry:
    link_4 = link_4_in_base_link(JOINT_1_AT_ZERO_YAW, j2, j3, 0.0)
    camera = camera_in_base_link(JOINT_1_AT_ZERO_YAW, j2, j3, 0.0)
    joint_4_axis_origin = link_4[:3, 3]
    camera_origin = camera[:3, 3]
    view = camera[:3, 2]
    normal_in_plane = np.array([-view[2], 0.0, view[0]])

    return InspectionGeometry(
        camera_lateral_offset=float(camera_origin[1] - JOINT_1_AXIS_IN_BASE_LINK[1]),
        joint_4_axis_forward=float(
            joint_4_axis_origin[0] - JOINT_1_AXIS_IN_BASE_LINK[0]
        ),
        joint_4_axis_height=float(joint_4_axis_origin[2]),
        camera_axis_offset=float(
            (camera_origin - joint_4_axis_origin) @ normal_in_plane
        ),
        camera_pitch_at_zero_joint_4=math.atan2(view[2], view[0]),
    )
