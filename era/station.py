"""The station module: a cylinder with fixtures (base points) where the arm can latch."""

import numpy as np
import spatialmath as sm


class Station:
    """Cylinder along the world x axis, centered at the origin (size of Nauka: about 4.2 x 13 m)."""

    def __init__(self, radius=2.1, length=13.0):
        self.radius = radius
        self.length = length

    def fixture(self, s, phi_deg):
        """Frame of a fixture at `s` meters along the axis and `phi` degrees around it.

        z = outward normal of the surface, x = axis of the cylinder.
        """
        phi = np.deg2rad(phi_deg)
        normal = np.array([0.0, np.cos(phi), np.sin(phi)])
        x_axis = np.array([1.0, 0.0, 0.0])
        y_axis = np.cross(normal, x_axis)
        R = np.column_stack([x_axis, y_axis, normal])
        position = np.array([s, 0.0, 0.0]) + self.radius * normal
        return sm.SE3.Rt(R, position)

    def distance(self, points):
        """Signed distance of points (N x 3) from the surface of the module (negative = inside)."""
        points = np.atleast_2d(points)
        # how far each point is outside the curved surface (dr) and beyond the ends (dx)
        dr = np.hypot(points[:, 1], points[:, 2]) - self.radius
        dx = np.abs(points[:, 0]) - self.length / 2
        outside = np.hypot(np.maximum(dr, 0), np.maximum(dx, 0))
        inside = np.minimum(np.maximum(dr, dx), 0)
        return outside + inside
