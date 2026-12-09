import math

import numpy as np
import pytest
from alitra import Frame, Position
from robot_interface.models.exceptions.robot_exceptions import (
    RobotInfeasibleTaskException,
)
from scipy.spatial.transform import Rotation

from isar_taurob.config import settings
from isar_taurob.robot.taurob_model import arm_kinematics
from isar_taurob.robot.taurob_model.arm import TaurobArm
from isar_taurob.robot.taurob_model.joints import Joints
from isar_taurob.robot.taurob_model.taurob_pose import TaurobPose

TWO_DOF_ARM_BASE_X = settings.TWO_DOF_ARM_BASE_X
TWO_DOF_ARM_BASE_Y = settings.TWO_DOF_ARM_BASE_Y
TWO_DOF_ARM_BASE_Z = settings.TWO_DOF_ARM_BASE_Z


def is_position_equal(p1: Position, p2: Position):
    return (
        math.isclose(p1.x, p2.x, abs_tol=1e-09)
        and math.isclose(p1.y, p2.y, abs_tol=1e-09)
        and math.isclose(p1.z, p2.z, abs_tol=1e-09)
    )


mock_taurob_arm = TaurobArm(2)

mock_arm_base_position = mock_taurob_arm._calc_arm_position_in_navigation_frame(
    robot_pose=TaurobPose(x=0, y=0, theta=0, map_name="test_map")
)


mock_arm_base_position_neg45 = mock_taurob_arm._calc_arm_position_in_navigation_frame(
    robot_pose=TaurobPose(x=0, y=0, theta=-math.pi / 4, map_name="test_map")
)


@pytest.mark.parametrize(
    "robot_pose, expected_arm_position",
    [
        (
            TaurobPose(x=0, y=0, theta=0, map_name=""),
            Position(
                x=TWO_DOF_ARM_BASE_X,
                y=TWO_DOF_ARM_BASE_Y,
                z=TWO_DOF_ARM_BASE_Z,
                frame="arm",
            ),
        ),
        (
            TaurobPose(x=0, y=0, theta=math.pi / 2, map_name=""),
            Position(
                x=-TWO_DOF_ARM_BASE_Y,
                y=TWO_DOF_ARM_BASE_X,
                z=TWO_DOF_ARM_BASE_Z,
                frame="arm",
            ),
        ),
        (
            TaurobPose(x=0, y=0, theta=math.pi, map_name=""),
            Position(
                x=-TWO_DOF_ARM_BASE_X,
                y=-TWO_DOF_ARM_BASE_Y,
                z=TWO_DOF_ARM_BASE_Z,
                frame="arm",
            ),
        ),
        (
            TaurobPose(x=0, y=0, theta=-math.pi / 2, map_name=""),
            Position(
                x=TWO_DOF_ARM_BASE_Y,
                y=-TWO_DOF_ARM_BASE_X,
                z=TWO_DOF_ARM_BASE_Z,
                frame="arm",
            ),
        ),
        (
            TaurobPose(x=1, y=0, theta=-math.pi / 2, map_name=""),
            Position(
                x=1 + TWO_DOF_ARM_BASE_Y,
                y=-TWO_DOF_ARM_BASE_X,
                z=TWO_DOF_ARM_BASE_Z,
                frame="arm",
            ),
        ),
        (
            TaurobPose(x=0, y=1, theta=math.pi, map_name=""),
            Position(
                x=-TWO_DOF_ARM_BASE_X,
                y=1 - TWO_DOF_ARM_BASE_Y,
                z=TWO_DOF_ARM_BASE_Z,
                frame="arm",
            ),
        ),
    ],
)
def test_calc_arm_position_in_navigation_frame(
    robot_pose, expected_arm_position, taurob_arm_2_joints: TaurobArm
):
    arm_in_navigation_frame = (
        taurob_arm_2_joints._calc_arm_position_in_navigation_frame(
            robot_pose=robot_pose
        )
    )

    assert is_position_equal(p1=arm_in_navigation_frame, p2=expected_arm_position)


@pytest.mark.parametrize(
    "robot_pose, target_nav_frame, expected_target_arm_frame",
    [
        (
            TaurobPose(
                x=-TWO_DOF_ARM_BASE_X, y=-TWO_DOF_ARM_BASE_Y, theta=0, map_name=""
            ),
            Position(x=1, y=1, z=TWO_DOF_ARM_BASE_Z, frame="nav"),
            Position(x=1, y=1, z=0, frame="arm"),
        ),
        (
            TaurobPose(x=0, y=0, theta=math.pi / 2, map_name=""),
            Position(
                x=-TWO_DOF_ARM_BASE_Y + 1,
                y=TWO_DOF_ARM_BASE_X,
                z=TWO_DOF_ARM_BASE_Z,
                frame="nav",
            ),
            Position(x=0, y=-1, z=0, frame="arm"),
        ),
        (
            TaurobPose(x=0, y=0, theta=math.pi, map_name=""),
            Position(
                x=-TWO_DOF_ARM_BASE_X + 1,
                y=-TWO_DOF_ARM_BASE_Y,
                z=TWO_DOF_ARM_BASE_Z,
                frame="nav",
            ),
            Position(x=-1, y=0, z=0, frame="arm"),
        ),
        (
            TaurobPose(x=1, y=2, theta=-math.pi / 2, map_name=""),
            Position(
                x=1 + TWO_DOF_ARM_BASE_Y + 30,
                y=2 - TWO_DOF_ARM_BASE_X + 40,
                z=TWO_DOF_ARM_BASE_Z + 50,
                frame="nav",
            ),
            Position(x=-40, y=30, z=50, frame="arm"),
        ),
    ],
)
def test_calc_point_in_arm_frame(
    robot_pose,
    target_nav_frame: Position,
    expected_target_arm_frame: Position,
    taurob_arm_2_joints: TaurobArm,
):
    target_arm_frame = taurob_arm_2_joints._calc_point_in_arm_frame(
        robot_pose=robot_pose, point_in_navigation_frame=target_nav_frame
    )

    assert is_position_equal(target_arm_frame, expected_target_arm_frame)


@pytest.mark.parametrize(
    "current_pose, target, expected_joints",
    [
        (
            TaurobPose(x=0, y=0, theta=math.pi / 2, map_name="test_map"),
            Position(
                x=-settings.TWO_DOF_ARM_BASE_Y + settings.TWO_DOF_ARM_LINK_1,
                y=2,
                z=settings.TWO_DOF_ARM_BASE_Z + settings.TWO_DOF_ARM_LINK_2,
                frame=Frame("robot"),
            ),
            Joints(
                j1=mock_taurob_arm.joint_1_at_zero,
                j2=mock_taurob_arm.joint_2_at_vertical_arm,
                number_of_joints=2,
            ),
        ),
        (
            TaurobPose(x=0, y=0, theta=0, map_name="test_map"),
            Position(
                x=mock_arm_base_position.x
                + 2
                + settings.TWO_DOF_ARM_LINK_1 * math.cos(math.pi / 4),
                y=mock_arm_base_position.y
                + 2
                - settings.TWO_DOF_ARM_LINK_1 * math.sin(math.pi / 4),
                z=mock_arm_base_position.z + settings.TWO_DOF_ARM_LINK_2,
                frame=Frame("robot"),
            ),
            Joints(
                j1=mock_taurob_arm.joint_1_at_zero + math.pi / 4,
                j2=mock_taurob_arm.joint_2_at_vertical_arm,
                number_of_joints=2,
            ),
        ),
        (
            TaurobPose(x=0, y=0, theta=-math.pi / 4, map_name="test_map"),
            Position(
                x=mock_arm_base_position_neg45.x
                + 2
                - settings.TWO_DOF_ARM_LINK_1 * math.cos(math.pi / 4),
                y=mock_arm_base_position_neg45.y
                - 2
                - settings.TWO_DOF_ARM_LINK_1 * math.sin(math.pi / 4),
                z=mock_arm_base_position_neg45.z + settings.TWO_DOF_ARM_LINK_2,
                frame=Frame("robot"),
            ),
            Joints(
                j1=mock_taurob_arm.joint_1_at_zero,
                j2=mock_taurob_arm.joint_2_at_vertical_arm,
                number_of_joints=2,
            ),
        ),
        (
            TaurobPose(x=0, y=0, theta=0, map_name="test_map"),
            Position(
                x=100000,
                y=-100000,
                z=settings.TWO_DOF_ARM_BASE_Z + settings.TWO_DOF_ARM_LINK_2,
                frame=Frame("robot"),
            ),
            Joints(
                j1=mock_taurob_arm.joint_1_at_zero - math.pi / 4,
                j2=mock_taurob_arm.joint_2_at_vertical_arm,
                number_of_joints=2,
            ),
        ),
        (
            TaurobPose(x=0, y=0, theta=0, map_name="test_map"),
            Position(
                x=settings.TWO_DOF_ARM_BASE_X
                + settings.TWO_DOF_ARM_LINK_2 * math.sqrt(2),
                y=settings.TWO_DOF_ARM_BASE_Y - settings.TWO_DOF_ARM_LINK_1,
                z=settings.TWO_DOF_ARM_BASE_Z,
                frame=Frame("robot"),
            ),
            Joints(
                j1=mock_taurob_arm.joint_1_at_zero,
                j2=mock_taurob_arm.joint_2_at_vertical_arm - math.pi / 4,
                number_of_joints=2,
            ),
        ),
    ],
)
def test_inverse_kinematics_two_dof(
    current_pose, target, expected_joints, taurob_arm_2_joints: TaurobArm
):
    joints: Joints = taurob_arm_2_joints._solve_inverse_kinematics_two_dof(
        robot_pose=current_pose, target_in_navigation_frame=target
    )

    assert math.isclose(joints.j1, expected_joints.j1, abs_tol=1e-05)
    assert math.isclose(joints.j2, expected_joints.j2, abs_tol=1e-05)


def test_basic_logic_inverse_kinematics_four_dof(taurob_arm_4_joints: TaurobArm):
    pose = TaurobPose(x=0, y=0, theta=0, map_name="test_map")
    target_1 = Position(
        x=0,
        y=100000,
        z=0,
        frame=Frame("robot"),
    )
    target_2 = Position(
        x=100000,
        y=0,
        z=0,
        frame=Frame("robot"),
    )
    target_3 = Position(
        x=100000 / math.sqrt(2),
        y=100000 / math.sqrt(2),
        z=0,
        frame=Frame("robot"),
    )

    joints_case1 = taurob_arm_4_joints._solve_inverse_kinematics_four_dof(
        robot_pose=pose, target_in_navigation_frame=target_1
    )
    joints_case2 = taurob_arm_4_joints._solve_inverse_kinematics_four_dof(
        robot_pose=pose, target_in_navigation_frame=target_2
    )
    joints_case3 = taurob_arm_4_joints._solve_inverse_kinematics_four_dof(
        robot_pose=pose, target_in_navigation_frame=target_3
    )

    assert math.isclose(joints_case1.j4, joints_case2.j4, abs_tol=1e-06)
    assert math.isclose(joints_case1.j4, joints_case3.j4, abs_tol=1e-06)

    assert math.isclose(
        abs(joints_case1.j1 - joints_case2.j1), math.pi / 2, abs_tol=1e-03
    )
    assert math.isclose(
        abs(joints_case1.j1 - joints_case3.j1), math.pi / 4, abs_tol=1e-03
    )


def _camera_in_navigation_frame(
    robot_pose: TaurobPose, joints: Joints
) -> tuple[np.ndarray, np.ndarray]:
    camera = arm_kinematics.camera_in_base_link(
        joints.j1, joints.j2, joints.j3, joints.j4
    )
    rotation = Rotation.from_euler("z", robot_pose.theta).as_matrix()
    robot_position = np.array([robot_pose.x, robot_pose.y, robot_pose.z])
    return robot_position + rotation @ camera[:3, 3], rotation @ camera[:3, 2]


@pytest.mark.parametrize(
    "robot_pose",
    [
        TaurobPose(x=0, y=0, theta=0, map_name=""),
        TaurobPose(x=9.972, y=15.994, theta=6.279, map_name="", z=1.851),
        TaurobPose(x=-3, y=2, theta=-2.1, map_name="", z=-0.4),
    ],
)
def test_inverse_kinematics_four_dof_points_camera_at_target(
    robot_pose: TaurobPose, taurob_arm_4_joints: TaurobArm
):
    rng = np.random.default_rng(seed=0)
    rotation = Rotation.from_euler("z", robot_pose.theta).as_matrix()
    robot_position = np.array([robot_pose.x, robot_pose.y, robot_pose.z])
    for _ in range(200):
        distance = rng.uniform(1, 10)
        azimuth = rng.uniform(-1.9, 2.5)  # avoid the joint 1 blind zone
        height = rng.uniform(-1, 2.5)
        target = robot_position + rotation @ np.array(
            [distance * math.cos(azimuth), distance * math.sin(azimuth), height]
        )

        joints = taurob_arm_4_joints.solve_inverse_kinematics(
            robot_pose=robot_pose,
            target=Position.from_array(position=target, frame="robot"),
        )

        assert joints.constrainted_joints == []
        camera_origin, view_direction = _camera_in_navigation_frame(robot_pose, joints)
        camera_to_target = target - camera_origin
        assert camera_to_target @ view_direction > 0
        assert np.linalg.norm(np.cross(view_direction, camera_to_target)) < 1e-6


def test_inverse_kinematics_four_dof_reproduces_recorded_inspection_joints(
    taurob_arm_4_joints: TaurobArm,
):
    # Joint 1 and joint 4 recorded during an inspection in mission 17470
    recorded_j1, recorded_j4 = 1.994, 3.133
    camera = arm_kinematics.camera_in_base_link(
        recorded_j1,
        settings.FOUR_DOF_INSPECTION_JOINT_2,
        settings.FOUR_DOF_INSPECTION_JOINT_3,
        recorded_j4,
    )
    target = camera[:3, 3] + 3.0 * camera[:3, 2]

    joints = taurob_arm_4_joints.solve_inverse_kinematics(
        robot_pose=TaurobPose(x=0, y=0, theta=0, map_name=""),
        target=Position.from_array(position=target, frame="robot"),
    )

    assert math.isclose(joints.j1, recorded_j1, abs_tol=1e-9)
    assert math.isclose(joints.j4, recorded_j4, abs_tol=1e-9)


def test_inverse_kinematics_four_dof_target_at_joint_4_axis_is_infeasible(
    taurob_arm_4_joints: TaurobArm,
):
    joint_4_axis = arm_kinematics.link_4_in_base_link(
        arm_kinematics.JOINT_1_AT_ZERO_YAW,
        settings.FOUR_DOF_INSPECTION_JOINT_2,
        settings.FOUR_DOF_INSPECTION_JOINT_3,
        0.0,
    )[:3, 3]

    with pytest.raises(RobotInfeasibleTaskException):
        taurob_arm_4_joints.solve_inverse_kinematics(
            robot_pose=TaurobPose(x=0, y=0, theta=0, map_name=""),
            target=Position.from_array(position=joint_4_axis, frame="robot"),
        )


@pytest.mark.parametrize(
    "angle, normalized_angle",
    [
        (0, 0),
        (2 * math.pi, 0),
        (-1 / 2 * math.pi, 3 / 2 * math.pi),
        (5 / 2 * math.pi, 1 / 2 * math.pi),
        (9 / 2 * math.pi, 1 / 2 * math.pi),
    ],
)
def test_normalize(angle, normalized_angle, taurob_arm_2_joints: TaurobArm):
    assert taurob_arm_2_joints._normalize(radians=angle) == normalized_angle
