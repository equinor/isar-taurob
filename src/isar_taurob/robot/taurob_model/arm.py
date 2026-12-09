import logging
import math

import numpy as np
from alitra import Position
from robot_interface.models.exceptions.robot_exceptions import (
    RobotException,
    RobotInfeasibleTaskException,
)
from scipy.spatial.transform import Rotation

from isar_taurob.config import settings
from isar_taurob.robot.taurob_model import arm_kinematics
from isar_taurob.robot.taurob_model.joints import Joints
from isar_taurob.robot.taurob_model.taurob_pose import TaurobPose


class TaurobArm:
    def __init__(self, number_of_joints) -> None:
        self.logger = logging.getLogger(settings.LOGGER_NAME)

        self.number_of_joints: int = number_of_joints
        self.link_1: float
        self.link_2: float
        if number_of_joints == 2:
            self.link_1 = settings.TWO_DOF_ARM_LINK_1
            self.link_2 = settings.TWO_DOF_ARM_LINK_2
            self.arm_placement = np.array(
                [
                    settings.TWO_DOF_ARM_BASE_X,
                    settings.TWO_DOF_ARM_BASE_Y,
                    settings.TWO_DOF_ARM_BASE_Z,
                ]
            )
        elif number_of_joints == 4:
            self.inspection_geometry: arm_kinematics.InspectionGeometry = (
                arm_kinematics.inspection_geometry(
                    j2=settings.FOUR_DOF_INSPECTION_JOINT_2,
                    j3=settings.FOUR_DOF_INSPECTION_JOINT_3,
                )
            )
            # The arm frame is base_link moved horizontally to the joint 1 axis
            self.arm_placement = np.array(
                [
                    arm_kinematics.JOINT_1_AXIS_IN_BASE_LINK[0],
                    arm_kinematics.JOINT_1_AXIS_IN_BASE_LINK[1],
                    0.0,
                ]
            )
        else:
            error_description: str = (
                f"An invalid number of joints "
                f"({settings.ROBOT_NUMBER_OF_JOINTS}) was configured"
            )
            self.logger.error(error_description)
            raise RobotException(error_description=error_description)

        self.joint_1_at_zero: float = settings.TWO_DOF_JOINT_1_AT_ZERO_YAW
        self.joint_2_at_vertical_arm: float = settings.TWO_DOF_JOINT_2_AT_VERTICAL_ARM
        self.number_of_joints = number_of_joints

    @staticmethod
    def _rotation_arm_to_navigation_frame(theta: float) -> np.ndarray:
        """Get rotation matrix for arm frame to navigation frame"""
        return Rotation.from_euler("z", theta).as_matrix()

    @staticmethod
    def _rotation_navigation_to_arm_frame(theta: float) -> np.ndarray:
        """Get rotation matrix for navigation frame to arm frame"""
        return np.transpose(Rotation.from_euler("z", theta).as_matrix())

    def _check_feasible_inspection(
        self, distance: float, minimum_distance: float
    ) -> None:
        """Check feasible inspection"""
        if distance < minimum_distance:
            error_description: str = (
                "The target is too close to the robot base position"
            )
            self.logger.error(error_description)
            raise RobotInfeasibleTaskException(error_description=error_description)

    def _calc_arm_position_in_navigation_frame(
        self, robot_pose: TaurobPose
    ) -> Position:
        """Calculate arm position in navigation frame frame, given robot pose"""
        robot_in_navigation_frame = robot_pose.to_pose().position.to_array()
        arm_in_navigation_frame: np.ndarray = (
            robot_in_navigation_frame
            + TaurobArm._rotation_arm_to_navigation_frame(theta=robot_pose.theta)
            @ self.arm_placement
        )
        return Position.from_array(position=arm_in_navigation_frame, frame="navigation")

    def _calc_point_in_arm_frame(
        self, robot_pose: TaurobPose, point_in_navigation_frame: Position
    ) -> Position:
        """Calculate point in arm frame, given point in navigation frame and robot pose"""
        arm_in_navigation_frame: Position = self._calc_arm_position_in_navigation_frame(
            robot_pose=robot_pose
        )
        point_in_arm_frame: np.ndarray = TaurobArm._rotation_navigation_to_arm_frame(
            theta=robot_pose.theta
        ) @ (point_in_navigation_frame.to_array() - arm_in_navigation_frame.to_array())

        return Position.from_array(position=point_in_arm_frame, frame="arm")

    def _solve_inverse_kinematics_joint_1(self, target_in_arm_frame: Position) -> float:
        """Solve inverse kinematics joint 1

        x/y/z_at: x/y/z-component of target in arm frame
        """
        x_at, y_at, _ = target_in_arm_frame.to_array()
        xy_distance_arm_to_target: float = math.sqrt(x_at**2 + y_at**2)

        self._check_feasible_inspection(
            distance=xy_distance_arm_to_target, minimum_distance=self.link_1
        )

        heading_angle_arm_frame_to_target = math.atan2(y_at, x_at)
        offset_angle_from_link_length = math.asin(
            self.link_1 / xy_distance_arm_to_target
        )

        joint_1: float = (
            self.joint_1_at_zero
            + heading_angle_arm_frame_to_target
            + offset_angle_from_link_length
        )
        return joint_1

    def _solve_inverse_kinematics_joint_2(self, target_in_arm_frame: Position) -> float:
        """Solve inverse kinematics joint 2

        x/y/z_at: x/y/z-component of target in arm frame
        """
        x_at, y_at, z_at = target_in_arm_frame.to_array()
        xy_distance_arm_to_target: float = math.sqrt(x_at**2 + y_at**2)
        xy_distance_link_1_tip_to_target: float = math.sqrt(
            xy_distance_arm_to_target**2 - self.link_1**2
        )
        distance_link_1_tip_to_target: float = math.sqrt(
            xy_distance_link_1_tip_to_target**2 + z_at**2
        )

        self._check_feasible_inspection(
            distance=distance_link_1_tip_to_target, minimum_distance=self.link_2
        )

        pitch_angle_link_1_tip_to_target = math.atan2(
            z_at, xy_distance_link_1_tip_to_target
        )
        offset_angle_from_link_length = math.asin(
            self.link_2 / distance_link_1_tip_to_target
        )

        joint_2: float = (
            self.joint_2_at_vertical_arm
            + pitch_angle_link_1_tip_to_target
            - offset_angle_from_link_length
        )

        return joint_2

    def solve_inverse_kinematics(
        self, robot_pose: TaurobPose, target: Position
    ) -> Joints:
        """Both robot_pose and target are in navigation frame"""
        if self.number_of_joints == 2:
            return self._solve_inverse_kinematics_two_dof(robot_pose, target)
        elif self.number_of_joints == 4:
            return self._solve_inverse_kinematics_four_dof(robot_pose, target)
        else:
            error_description: str = (
                f"An invalid number of joints "
                f"({settings.ROBOT_NUMBER_OF_JOINTS}) was configured"
            )
            self.logger.error(error_description)
            raise RobotInfeasibleTaskException(error_description=error_description)

    def _solve_inverse_kinematics_two_dof(
        self,
        robot_pose: TaurobPose,
        target_in_navigation_frame: Position,
    ) -> Joints:
        """Solve inverse kinematics for two degrees of freedom arm"""
        target_in_arm_frame = self._calc_point_in_arm_frame(
            robot_pose=robot_pose, point_in_navigation_frame=target_in_navigation_frame
        )

        joint_1 = self._solve_inverse_kinematics_joint_1(
            target_in_arm_frame=target_in_arm_frame
        )

        joint_2 = self._solve_inverse_kinematics_joint_2(
            target_in_arm_frame=target_in_arm_frame
        )

        return Joints(j1=joint_1, j2=joint_2, number_of_joints=self.number_of_joints)

    def _solve_inverse_kinematics_joint_1_four_dof(
        self, target_in_arm_frame: Position
    ) -> float:
        """Solve joint 1 so that the camera's optical-axis plane contains the target.

        The arm frame has its origin at the joint 1 axis, at base_link height.
        """
        x_at, y_at, _ = target_in_arm_frame.to_array()
        lateral_offset: float = self.inspection_geometry.camera_lateral_offset
        horizontal_distance_to_target: float = math.hypot(x_at, y_at)
        self._check_feasible_inspection(
            distance=horizontal_distance_to_target,
            minimum_distance=abs(lateral_offset),
        )
        heading_angle_arm_frame_to_target: float = math.atan2(y_at, x_at)
        offset_angle_from_lateral_offset: float = math.asin(
            lateral_offset / horizontal_distance_to_target
        )
        joint_1: float = (
            arm_kinematics.JOINT_1_AT_ZERO_YAW
            + heading_angle_arm_frame_to_target
            - offset_angle_from_lateral_offset
        )
        return self._normalize(joint_1)

    def _solve_inverse_kinematics_joint_4_four_dof(
        self, target_in_arm_frame: Position
    ) -> float:
        """Solve joint 4 so that the camera's optical axis passes through the target.

        Works in the vertical plane containing the optical axis, where the joint 4
        axis is a point and the optical axis is offset from it by a fixed distance.
        """
        x_at, y_at, z_at = target_in_arm_frame.to_array()
        geometry = self.inspection_geometry
        forward_distance_joint_4_to_target: float = (
            math.sqrt(x_at**2 + y_at**2 - geometry.camera_lateral_offset**2)
            - geometry.joint_4_axis_forward
        )
        height_joint_4_to_target: float = z_at - geometry.joint_4_axis_height
        distance_joint_4_to_target: float = math.hypot(
            forward_distance_joint_4_to_target, height_joint_4_to_target
        )
        self._check_feasible_inspection(
            distance=distance_joint_4_to_target,
            minimum_distance=abs(geometry.camera_axis_offset),
        )
        camera_pitch: float = math.atan2(
            height_joint_4_to_target, forward_distance_joint_4_to_target
        ) - math.asin(geometry.camera_axis_offset / distance_joint_4_to_target)
        joint_4: float = geometry.camera_pitch_at_zero_joint_4 - camera_pitch
        return self._normalize(joint_4)

    def _solve_inverse_kinematics_four_dof(
        self, robot_pose: TaurobPose, target_in_navigation_frame: Position
    ) -> Joints:
        """Solve inverse kinematics for four degrees of freedom arm, with joint 2
        and joint 3 fixed in the inspection posture"""
        target_in_arm_frame: Position = self._calc_point_in_arm_frame(
            robot_pose=robot_pose, point_in_navigation_frame=target_in_navigation_frame
        )
        joint_1: float = self._solve_inverse_kinematics_joint_1_four_dof(
            target_in_arm_frame=target_in_arm_frame
        )
        joint_4: float = self._solve_inverse_kinematics_joint_4_four_dof(
            target_in_arm_frame=target_in_arm_frame
        )
        return Joints(
            j1=joint_1,
            j2=settings.FOUR_DOF_INSPECTION_JOINT_2,
            j3=settings.FOUR_DOF_INSPECTION_JOINT_3,
            j4=joint_4,
            impose_constraints_on_joints=True,
            number_of_joints=self.number_of_joints,
        )

    def _normalize(self, radians: float) -> float:
        """Normalize angle to range [0, 2*pi)"""
        if radians < 0:
            return (2 * math.pi) - abs(radians) % (2 * math.pi)
        elif radians >= 2 * math.pi:
            return radians % (2 * math.pi)
        return radians
