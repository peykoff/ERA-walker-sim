import numpy as np
import spatialmath as sm

from era.model.arm import SCALE
from era.model.payload import SIZE
from era.model.station import Module


BASE_POINTS = (
    (1.665, -1.328, 1.128),
    (1.965, -1.343, -1.086),
    (3.469, -1.575, -1.056),
    (3.547, 1.490, -1.251),
)
PADS = ((-2.75, 44), (-1, 40), (0.45, 39), (2.55, 57), (3.8, 60), (-2.4, 18))
AXIS = (-5.0265, -3.85, 0.65, 1.03, 3.98, 5.0265)
RADII = (1.35, 2.05, 2.05, 1.44, 1.44, 1.12)
NAUKA_BOXES = (
    ((1.71, -1.89, -12.02), (2.01, 1.84, -1.52)),
    ((1.71, -1.89, 1.55), (2.01, 1.84, 12.05)),
    ((5.04, -3.65, -0.78), (6.60, -0.91, 0.78)),
    ((-3.22, -9.02, -1.76), (-0.21, -2.31, -1.67)),
)
BOX_ANGLES = (0, 0, 0, -35)


class Nauka(Module):
    def __init__(self):
        super().__init__(radius=2.05, length=10.053)
        self.hull_axis = np.array(AXIS) * SCALE
        self.hull_radii = np.array(RADII) * SCALE
        self.boxes = np.array(NAUKA_BOXES) * SCALE
        self.box_rotations = np.array([sm.SO3.Rx(angle, unit='deg').R for angle in BOX_ANGLES])

    def surface_radius(self, x):
        return np.interp(x / SCALE, AXIS, RADII) * SCALE

    def fixture(self, s, angle_deg=0.0):
        offset = self.surface_radius(s * SCALE) - self.radius
        return super().fixture(s, angle_deg) * sm.SE3.Tz(offset)

    def cargo_pad(self, s, angle):
        x = s * SCALE
        half_box = SIZE[0] / 2
        support = max(self.surface_radius(x - half_box), self.surface_radius(x), self.surface_radius(x + half_box))
        return self.fixture(s, angle) * sm.SE3.Tz(support - self.surface_radius(x))

    def fixtures(self):
        frames = []
        for s, y, z in BASE_POINTS:
            radial = np.hypot(y, z) * SCALE
            angle = np.degrees(np.arctan2(-y, z))
            frames.append(self.fixture(s, angle) * sm.SE3.Tz(radial - self.surface_radius(s * SCALE)))
        return frames

    def above(self, point):
        x, y, z = self.local(point)[0]
        return np.hypot(y, z) - self.surface_radius(x)

    def hull_clearance(self, points):
        x, y, z = self.local(points).T
        dr = np.hypot(y, z) - self.surface_radius(x)
        dx = np.abs(x) - self.half_length
        outside = np.hypot(np.maximum(dx, 0), np.maximum(dr, 0))
        return float((outside + np.minimum(np.maximum(dx, dr), 0)).min())

    def obstacle_clearance(self, points):
        local = self.local(points)[None, :, :] @ self.box_rotations
        low, high = self.boxes[:, 0, None], self.boxes[:, 1, None]
        delta = np.maximum(low - local, local - high)
        outside = np.linalg.norm(np.maximum(delta, 0), axis=-1)
        inside = np.minimum(delta.max(axis=-1), 0)
        return float((outside + inside).min())

    def clearance(self, points):
        return min(self.hull_clearance(points), self.obstacle_clearance(points))

    def arm_obstacle_clearance(self, arm, q):
        return self.obstacle_clearance(arm.body_points(q, trim=0))

    def posture_seeds(self, arm):
        yield from super().posture_seeds(arm)
        for roll in (0, -np.pi / 4, np.pi / 4):
            seed = arm.qr.copy()
            seed[[0, -1]] = roll, -roll
            yield seed
            yield -seed
