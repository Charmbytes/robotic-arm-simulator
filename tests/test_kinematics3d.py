import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from arm_sim.kinematics3d import ArmChain3D, DHLink, default_arm_4dof


def test_forward_kinematics_zero_pose_matches_link_geometry():
    arm = default_arm_4dof()
    points = arm.forward_kinematics()
    assert len(points) == arm.num_joints + 1
    assert points[0] == (0.0, 0.0, 0.0)
    # At the zero pose the arm extends straight along x with a fixed
    # base height from the first link's d parameter.
    end = np.array(points[-1])
    assert end[2] == pytest.approx(1.0, abs=1e-9)


def test_base_yaw_rotates_end_effector_in_xy_plane():
    arm = default_arm_4dof()
    arm.set_joint_angles([math.pi / 2, 0.0, 0.0, 0.0])
    x, y, z = arm.end_effector()
    # Rotating the base 90 degrees should swing the reach from the x axis
    # onto the y axis.
    assert x == pytest.approx(0.0, abs=1e-6)
    assert y > 3.0


def test_single_link_chain_reaches_expected_point():
    arm = ArmChain3D(links=[DHLink(a=2.0, alpha=0.0, d=0.0)])
    x, y, z = arm.end_effector()
    assert (x, y, z) == pytest.approx((2.0, 0.0, 0.0), abs=1e-9)


def test_inverse_kinematics_converges_on_reachable_target():
    arm = default_arm_4dof()
    target = (2.0, 1.0, 1.5)
    angles, converged = arm.inverse_kinematics(target)
    assert converged
    end = np.array(arm.end_effector())
    assert end == pytest.approx(np.array(target), abs=1e-2)


def test_inverse_kinematics_flags_unreachable_target():
    arm = ArmChain3D(links=[DHLink(a=1.0, alpha=0.0, d=0.0)])
    angles, converged = arm.inverse_kinematics((100.0, 0.0, 0.0), max_iterations=50)
    assert not converged


def test_set_joint_angles_validates_length():
    arm = default_arm_4dof()
    with pytest.raises(ValueError):
        arm.set_joint_angles([0.0, 0.0])


def test_empty_links_raise():
    with pytest.raises(ValueError):
        ArmChain3D(links=[])
