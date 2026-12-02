"""Coordinate conversion between CARLA's UE basis and optical SLAM poses."""
import math
import numpy as np

OPTICAL_TO_UE = np.array([[0., 0., 1., 0.], [1., 0., 0., 0.],
                          [0., -1., 0., 0.], [0., 0., 0., 1.]])


def yaw(matrix):
    return math.atan2(matrix[1, 0], matrix[0, 0])


def angle_error(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def rear_position(body_pose, rear_axle_x):
    return (body_pose @ np.array([rear_axle_x, 0., 0., 1.]))[:2]


class InitialPoseAnchor:
    """A single initial pose is the only oracle input to this conversion."""
    def __init__(self, initial_vehicle_pose, camera_mount):
        self.initial_camera = np.asarray(initial_vehicle_pose) @ np.asarray(camera_mount)
        self.inverse_mount = np.linalg.inv(camera_mount)
        self.anchor = None

    def convert(self, map_camera_pose):
        if self.anchor is None:
            self.anchor = self.initial_camera @ OPTICAL_TO_UE @ np.linalg.inv(map_camera_pose)
        return self.anchor @ map_camera_pose @ OPTICAL_TO_UE.T @ self.inverse_mount


class Route:
    def __init__(self, points):
        self.points = np.asarray(points, dtype=float)
        self.vectors = np.diff(self.points[:, :2], axis=0)
        self.lengths = np.linalg.norm(self.vectors, axis=1)
        if len(self.lengths) < 2 or np.any(self.lengths <= 1e-6):
            raise ValueError('Route needs distinct ordered points')
        self.arclength = np.r_[0., np.cumsum(self.lengths)]

    def project(self, point, start=0, stop=None):
        stop = len(self.lengths) if stop is None else min(stop, len(self.lengths))
        start = min(max(start, 0), stop - 1)
        offsets = np.asarray(point)[:2] - self.points[start:stop, :2]
        vectors = self.vectors[start:stop]
        fractions = np.clip(np.sum(offsets * vectors, axis=1) / self.lengths[start:stop] ** 2, 0, 1)
        residuals = offsets - fractions[:, None] * vectors
        local = int(np.argmin(np.linalg.norm(residuals, axis=1)))
        index = start + local
        cross = vectors[local, 0] * offsets[local, 1] - vectors[local, 1] * offsets[local, 0]
        cte = float(cross / self.lengths[index])
        return float(self.arclength[index] + fractions[local] * self.lengths[index]), cte, index

    def at(self, progress):
        progress = float(np.clip(progress, 0, self.arclength[-1]))
        index = min(int(np.searchsorted(self.arclength, progress, side='right') - 1), len(self.lengths) - 1)
        fraction = (progress - self.arclength[index]) / self.lengths[index]
        return self.points[index, :2] + fraction * self.vectors[index]
