"""The station module: a cylinder with fixtures (base points) where the arm can latch."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import spatialmath as sm


@dataclass
class Station:
    """Cylinder along the world x axis, centered at the origin (size of Nauka: about 4.2 x 13 m)."""

    radius: float = 2.1
    length: float = 13.0

    def fixture(self, s: float, phi_deg: float) -> sm.SE3:
        """Frame of a fixture at `s` meters along the axis and `phi` degrees around it.

        z = outward normal of the surface, x = axis of the cylinder.
        """
        phi = np.deg2rad(phi_deg)
        n = np.array([0.0, np.cos(phi), np.sin(phi)])
        x = np.array([1.0, 0.0, 0.0])
        R = np.column_stack([x, np.cross(n, x), n])
        return sm.SE3.Rt(R, np.array([s, 0.0, 0.0]) + self.radius * n)

    def distance(self, points: np.ndarray) -> np.ndarray:
        """Signed distance of points from the surface of the module (negative = inside)."""
        points = np.atleast_2d(points)
        dr = np.hypot(points[:, 1], points[:, 2]) - self.radius
        dx = np.abs(points[:, 0]) - self.length / 2
        outside = np.hypot(np.maximum(dr, 0), np.maximum(dx, 0))
        inside = np.minimum(np.maximum(dr, dx), 0)
        return outside + inside
