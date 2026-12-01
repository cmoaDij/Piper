"""Rigid transforms shared by the camera and motion backends."""

import numpy as np

from station_skills import StationError


class MotionError(StationError):
    pass


def transform(rotation, position):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = position
    return matrix


def apply(matrix, points):
    return points @ matrix[:3, :3].T + matrix[:3, 3]
