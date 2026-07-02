import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import pytest

from arm_sim.kinematics import ArmChain, degrees_to_radians


def test_single_link_forward_kinematics_zero_angle():
    arm = ArmChain(link_lengths=[1.0])
    points = arm.forward_kinematics()
    assert points[0] == pytest.approx((0.0, 0.0))
    assert points[1] == pytest.approx((1.0, 0.0))


def test_single_link_forward_kinematics_90_degrees():
    arm = ArmChain(link_lengths=[2.0], joint_angles=degrees_to_radians([90]))
    x, y = arm.end_effector()
    assert x == pytest.approx(0.0, abs=1e-9)
    assert y == pytest.approx(2.0, abs=1e-9)


def test_two_link_arm_straight_reach():
    arm = ArmChain(link_lengths=[1.0, 1.0])
    x, y = arm.end_effector()
    assert (x, y) == pytest.approx((2.0, 0.0))


def test_total_reach():
    arm = ArmChain(link_lengths=[1.0, 1.5, 0.5])
    assert arm.total_reach == pytest.approx(3.0)


def test_rejects_mismatched_angle_count():
    with pytest.raises(ValueError):
        ArmChain(link_lengths=[1.0, 1.0], joint_angles=[0.0])


def test_rejects_empty_links():
    with pytest.raises(ValueError):
        ArmChain(link_lengths=[])


def test_rejects_non_positive_link_length():
    with pytest.raises(ValueError):
        ArmChain(link_lengths=[1.0, -0.5])


def test_inverse_kinematics_reaches_target_within_tolerance():
    arm = ArmChain(link_lengths=[1.0, 1.0, 0.5])
    target = (1.2, 0.8)
    angles, converged = arm.inverse_kinematics(target, tolerance=1e-3)
    assert converged
    x, y = arm.end_effector()
    assert math.hypot(target[0] - x, target[1] - y) < 1e-2


def test_inverse_kinematics_unreachable_target_reports_false():
    arm = ArmChain(link_lengths=[1.0, 1.0])
    target = (10.0, 10.0)
    _, converged = arm.inverse_kinematics(target)
    assert converged is False


def test_set_joint_angles_validates_length():
    arm = ArmChain(link_lengths=[1.0, 1.0])
    with pytest.raises(ValueError):
        arm.set_joint_angles([0.0])
