"""Analytical MoveJ/MoveL inverse kinematics from the authored Piper-X joint axes."""

import numpy as np
from motion import MotionError, Piper, transform
from scipy.spatial.transform import Rotation


class AnalyticPiper(Piper):
    def __init__(self, *args, **kwargs):
        from eaik.IK_HP import HPRobot

        super().__init__(*args, **kwargs)
        zero = np.zeros(6)
        self.base_from_world = np.linalg.inv(self.world_from_base)
        nominal = self.base_from_world @ self.flange(zero)
        self.sdk_rotation = nominal[:3, :3]
        by_link = self.arm_poses(zero)
        axes, points = [], [np.zeros(3)]
        for joint in self.arm:
            frame = self.base_from_world @ by_link[joint.parent] @ joint.parent_from_joint
            axes.append(frame[:3, :3] @ joint.axis)
            points.append(frame[:3, 3])
        points.append(nominal[:3, 3])
        self.ik = HPRobot(np.round(axes, 10), np.round(np.diff(points, axis=0), 10))
        if not self.ik.hasKnownDecomposition():
            raise MotionError(f"EAIK could not decompose the Piper-X axes ({self.ik.getKinematicFamily()}).")

    def solve(self, xyz, attitude, seed):
        request = self.base_from_world @ transform(attitude, xyz)
        request[:3, :3] = request[:3, :3] @ self.sdk_rotation.T
        variants = self.ik.IK(request).Q
        checked = []
        for answer in variants:
            q = (np.asarray(answer) + np.pi) % (2.0 * np.pi) - np.pi
            if (
                not np.isfinite(q).all()
                or np.any(q < self.limits[:, 0] - 2.0e-6)
                or np.any(q > self.limits[:, 1] + 2.0e-6)
            ):
                continue
            q = np.clip(q, *self.limits.T)
            reached = self.flange(q)
            position_error = np.linalg.norm(reached[:3, 3] - xyz)
            angle_error = Rotation.from_matrix(reached[:3, :3].T @ attitude).magnitude()
            if position_error <= 0.00008 and angle_error <= 0.001:
                checked.append(q)
        if not checked:
            raise MotionError(f"No within-limit EAIK solution at {np.round(xyz, 5)} m.")
        return min(checked, key=lambda q: np.linalg.norm(q - seed))
