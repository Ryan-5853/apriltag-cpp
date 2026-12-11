"""Piecewise-linear interpolation over measured encoder coordinates."""

import numpy as np
from scipy.spatial import Delaunay, QhullError
from scipy.spatial.transform import Rotation


class PoseTable:
    def __init__(self, samples, limits):
        # A repeated readback represents one table coordinate. Prefer the latest
        # measured pose, while preserving all measurements in the capture file.
        self.samples = {tuple(sample['ticks']): sample for sample in samples}
        self.dimension = len(limits)
        self.scale = np.maximum(1, np.ptp(limits, axis=1))
        self.lower = np.asarray(limits)[:, 0]
        self.mesh = None
        if len(self.samples) <= self.dimension:
            return
        rows = list(self.samples.values())
        points = (np.asarray(list(self.samples)) - self.lower) / self.scale
        if np.linalg.matrix_rank(points - points[0]) < self.dimension:
            return
        try:
            self.mesh = Delaunay(points)
        except QhullError:
            return
        self.positions = np.asarray([row['position'] for row in rows])
        self.quaternions = Rotation.from_quat([row['quaternion'] for row in rows]).as_quat()

    def lookup(self, ticks):
        exact = self.samples.get(tuple(ticks))
        if exact is not None:
            return {key: exact[key] for key in ('position', 'quaternion')}
        if self.mesh is None:
            return None
        point = (np.asarray(ticks) - self.lower) / self.scale
        simplex = self.mesh.find_simplex(point).item()
        if simplex < 0:
            return None
        transform = self.mesh.transform[simplex]
        weights = transform[:-1] @ (point - transform[-1])
        weights = np.r_[weights, 1 - weights.sum()].clip(0, 1)
        weights /= weights.sum()
        indices = self.mesh.simplices[simplex]
        quaternions = self.quaternions[indices]
        # Align equivalent q/-q representations before normalized blending.
        signs = np.where(quaternions @ quaternions[weights.argmax()] < 0, -1, 1)
        quaternion = (weights * signs) @ quaternions
        return dict(position=(weights @ self.positions[indices]).tolist(),
                    quaternion=(quaternion / np.linalg.norm(quaternion)).tolist())
