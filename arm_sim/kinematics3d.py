"""
arm_sim.kinematics3d

Forward and inverse kinematics for a general serial-link robotic arm
described using standard Denavit-Hartenberg (DH) parameters.

This generalizes the planar model in kinematics.py to full 3D, so the arm
can bend and rotate through space rather than only within a single plane
- much closer to how a real industrial robotic arm (e.g. a palletizing
robot) actually moves.

Standard DH convention: for each joint i, the transform from frame i-1 to
frame i is:

    T_i = Rot_z(theta_i) * Trans_z(d_i) * Trans_x(a_i) * Rot_x(alpha_i)

    - theta_i : joint angle (the variable for a revolute joint)
    - d_i     : link offset along the previous z axis
    - a_i     : link length along the new x axis
    - alpha_i : link twist, rotation about the new x axis
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Tuple

import numpy as np

Vec3 = Tuple[float, float, float]


@dataclass
class DHLink:
    """A single revolute joint/link described by DH parameters."""

    a: float
    alpha: float
    d: float
    theta_offset: float = 0.0


def dh_transform(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    ct, st = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


@dataclass
class ArmChain3D:
    """A serial chain of revolute joints defined by DH parameters."""

    links: List[DHLink]
    joint_angles: List[float] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not self.links:
            raise ValueError("links must contain at least one joint")
        if not self.joint_angles:
            self.joint_angles = [0.0] * len(self.links)
        if len(self.joint_angles) != len(self.links):
            raise ValueError("joint_angles must match links in length")

    @property
    def num_joints(self) -> int:
        return len(self.links)

    def set_joint_angles(self, angles: List[float]) -> None:
        if len(angles) != self.num_joints:
            raise ValueError(f"expected {self.num_joints} angles, got {len(angles)}")
        self.joint_angles = list(angles)

    def forward_kinematics(self) -> List[Vec3]:
        """Return the (x, y, z) position of the base plus every joint/end effector."""
        T = np.eye(4)
        points: List[Vec3] = [(0.0, 0.0, 0.0)]
        for link, theta in zip(self.links, self.joint_angles):
            T = T @ dh_transform(theta + link.theta_offset, link.d, link.a, link.alpha)
            points.append((float(T[0, 3]), float(T[1, 3]), float(T[2, 3])))
        return points

    def end_effector(self) -> Vec3:
        return self.forward_kinematics()[-1]

    def _jacobian(self, epsilon: float = 1e-6) -> np.ndarray:
        """
        Numerical (finite-difference) Jacobian of end-effector position
        with respect to joint angles. Shape: 3 x num_joints.

        A finite-difference Jacobian is used instead of an analytical one
        because it stays correct for *any* DH chain (arbitrary a/alpha/d
        per joint) without deriving a new closed-form Jacobian each time
        the arm's geometry changes.
        """
        base_angles = list(self.joint_angles)
        base_pos = np.array(self.end_effector())
        J = np.zeros((3, self.num_joints))
        for i in range(self.num_joints):
            perturbed = list(base_angles)
            perturbed[i] += epsilon
            self.joint_angles = perturbed
            pos = np.array(self.end_effector())
            J[:, i] = (pos - base_pos) / epsilon
        self.joint_angles = base_angles
        return J

    def inverse_kinematics(
        self,
        target: Vec3,
        max_iterations: int = 150,
        tolerance: float = 1e-3,
        damping: float = 0.05,
    ) -> Tuple[List[float], bool]:
        """
        Solve for joint angles that bring the end effector to a 3D target,
        using damped least-squares (Levenberg-Marquardt style) Jacobian
        inversion.

        CCD (used for the 2D arm) relies on geometric reasoning that only
        works cleanly within a single plane. In 3D, with arbitrary link
        twists, a Jacobian-based solver generalizes correctly, and the
        damping term keeps it numerically stable near singularities
        (e.g. a fully outstretched arm) where a plain pseudo-inverse would
        blow up.
        """
        target_vec = np.array(target, dtype=float)

        for _ in range(max_iterations):
            current = np.array(self.end_effector())
            error = target_vec - current
            if np.linalg.norm(error) < tolerance:
                return self.joint_angles, True

            J = self._jacobian()
            lhs = J @ J.T + (damping**2) * np.eye(3)
            dtheta = J.T @ np.linalg.solve(lhs, error)

            self.joint_angles = [a + d for a, d in zip(self.joint_angles, dtheta)]

        current = np.array(self.end_effector())
        converged = bool(np.linalg.norm(target_vec - current) < tolerance)
        return self.joint_angles, converged


def default_arm_4dof() -> ArmChain3D:
    """
    A representative 4-DOF arm resembling a small palletizing robot: a
    rotating base (yaw) followed by three pitching joints (shoulder,
    elbow, wrist) that move together in whatever vertical plane the base
    is currently facing - the same overall layout used by most
    industrial pick-and-place arms.
    """
    links = [
        DHLink(a=0.0, alpha=math.pi / 2, d=1.0),  # base yaw
        DHLink(a=1.5, alpha=0.0, d=0.0),  # shoulder
        DHLink(a=1.2, alpha=0.0, d=0.0),  # elbow
        DHLink(a=0.8, alpha=0.0, d=0.0),  # wrist
    ]
    return ArmChain3D(links=links)
