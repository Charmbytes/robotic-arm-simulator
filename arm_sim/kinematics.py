"""
arm_sim.kinematics

Forward and inverse kinematics for a planar N-link revolute robotic arm.

Coordinate convention:
    - The base of the arm is fixed at the origin (0, 0).
    - Each joint angle is measured relative to the *previous link's*
      orientation (i.e. these are relative/local joint angles, the way a
      real servo chain works), not absolute angles in world space.
    - Angles are in radians internally; helper methods accept degrees too.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import List, Tuple


Point = Tuple[float, float]


@dataclass
class ArmChain:
    """A serial chain of rigid links connected by revolute joints."""

    link_lengths: List[float]
    joint_angles: List[float] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not self.link_lengths:
            raise ValueError("link_lengths must contain at least one link")
        if any(length <= 0 for length in self.link_lengths):
            raise ValueError("link_lengths must all be positive")

        if not self.joint_angles:
            self.joint_angles = [0.0] * len(self.link_lengths)

        if len(self.joint_angles) != len(self.link_lengths):
            raise ValueError("joint_angles must match link_lengths in length")

    @property
    def num_joints(self) -> int:
        return len(self.link_lengths)

    @property
    def total_reach(self) -> float:
        """Maximum distance the end effector can reach from the base."""
        return sum(self.link_lengths)

    def set_joint_angles(self, angles: List[float]) -> None:
        if len(angles) != self.num_joints:
            raise ValueError(f"expected {self.num_joints} angles, got {len(angles)}")
        self.joint_angles = list(angles)

    def forward_kinematics(self) -> List[Point]:
        """
        Compute the (x, y) position of every joint plus the end effector.

        Returns a list of length num_joints + 1: index 0 is the base,
        and the last entry is the end-effector position.
        """
        x, y = 0.0, 0.0
        cumulative_angle = 0.0
        points: List[Point] = [(x, y)]

        for length, angle in zip(self.link_lengths, self.joint_angles):
            cumulative_angle += angle
            x += length * math.cos(cumulative_angle)
            y += length * math.sin(cumulative_angle)
            points.append((x, y))

        return points

    def end_effector(self) -> Point:
        return self.forward_kinematics()[-1]

    def inverse_kinematics(
        self,
        target: Point,
        max_iterations: int = 200,
        tolerance: float = 1e-3,
    ) -> Tuple[List[float], bool]:
        """
        Solve for joint angles that bring the end effector to `target`,
        using Cyclic Coordinate Descent (CCD).

        CCD works link-by-link from the tip back to the base: for each
        joint, rotate it so the remaining chain points as directly at the
        target as possible, then repeat until convergence. It's simple,
        numerically stable, and works for arms with any number of joints
        (unlike closed-form solutions, which only exist for 2-link arms).

        Returns (angles, converged).
        """
        tx, ty = target
        distance_to_target = math.hypot(tx, ty)
        if distance_to_target > self.total_reach:
            # Unreachable: stretch the arm straight toward the target instead
            # of leaving it in a nonsensical pose.
            angle_to_target = math.atan2(ty, tx)
            angles = [angle_to_target] + [0.0] * (self.num_joints - 1)
            self.set_joint_angles(angles)
            return angles, False

        for _ in range(max_iterations):
            points = self.forward_kinematics()
            end_x, end_y = points[-1]
            if math.hypot(tx - end_x, ty - end_y) < tolerance:
                return self.joint_angles, True

            # Walk from the last joint back to the first (CCD).
            for i in range(self.num_joints - 1, -1, -1):
                points = self.forward_kinematics()
                joint_x, joint_y = points[i]
                end_x, end_y = points[-1]

                to_end = (end_x - joint_x, end_y - joint_y)
                to_target = (tx - joint_x, ty - joint_y)

                angle_end = math.atan2(to_end[1], to_end[0])
                angle_target = math.atan2(to_target[1], to_target[0])
                delta = angle_target - angle_end

                # Normalize to [-pi, pi] to avoid winding issues.
                delta = (delta + math.pi) % (2 * math.pi) - math.pi

                self.joint_angles[i] += delta

        points = self.forward_kinematics()
        end_x, end_y = points[-1]
        converged = math.hypot(tx - end_x, ty - end_y) < tolerance
        return self.joint_angles, converged


def degrees_to_radians(angles_deg: List[float]) -> List[float]:
    return [math.radians(a) for a in angles_deg]


def radians_to_degrees(angles_rad: List[float]) -> List[float]:
    return [math.degrees(a) for a in angles_rad]
