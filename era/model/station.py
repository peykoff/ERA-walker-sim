import numpy as np
import spatialmath as sm

from era.model.arm import SCALE


def grasp(f):
    """Pose of the free gripper latched on fixture f, facing it."""
    # Half a turn about y, as in EraArm.swap_base: after the swap the base frame is the fixture frame
    
    # REVIEW(cleanup): misleading comment below, pi is the half turn that makes the gripper face
    # the fixture, not an angle of approach. Rewrite or remove it.
    return f * sm.SE3.Ry(np.pi) #angle of approach to the target (radiants)


# REVIEW(cleanup): not used anywhere in the project. Keep it or remove it?
def distance(f1, f2):
    """Distance between two fixtures, in real meters."""
    return np.linalg.norm(f1.t - f2.t) / SCALE


class Module:
    """The cylindrical module of the station: along x, 13 m long, with fixtures on it."""

    def __init__(self, radius=2.1, length=13.0, height=0.6):

        self.radius = radius * SCALE    # radius of the module (2.1 m real)
        self.half_length = length / 2 * SCALE    # from the middle to one end (6.5 m real)
        self.height = height            # height of its axis above the floor of Swift

    def fixture(self, s, angle_deg=0.0):
        """Frame of a fixture s meters along the module, angle_deg around it (0 = top): z points out."""
        on_axis = sm.SE3(s * SCALE, 0, self.height)
        return on_axis * sm.SE3.Rx(np.deg2rad(angle_deg)) * sm.SE3(0, 0, self.radius)

    def place(self, f):
        """(s, angle_deg) of a frame on the module: the inverse of fixture()."""
        s = f.t[0] / SCALE
        angle_deg = np.rad2deg(np.arctan2(-f.t[1], f.t[2] - self.height))
        return s, angle_deg

    def gripper_pose(self, s, angle_deg, height):
        """Pose of the free gripper `height` above the module at (s, angle_deg), facing the module."""
        return self.fixture(s, angle_deg) * sm.SE3(0, 0, height) * sm.SE3.Ry(np.pi)

    def clearance(self, points):
        """Signed distance (Swift units) of the closest point from the module.

        Positive outside, negative inside: the module is a closed cylinder
        (side and both end caps).
        """
        x, y, z = np.atleast_2d(points).T
        dr = np.hypot(y, z - self.height) - self.radius
        dx = np.abs(x) - self.half_length
        outside = np.hypot(np.maximum(dx, 0), np.maximum(dr, 0))
        return float((outside + np.minimum(np.maximum(dx, dr), 0)).min())

    def fixtures(self):
        """Fixtures on the upper half of the module: 5 rings 3 m apart, at -90, -45, 0, 45, 90 deg."""
        fixtures = []
        for s in (-6.0, -3.0, 0.0, 3.0, 6.0):
            for angle_deg in (-90.0, -45.0, 0.0, 45.0, 90.0):
                fixtures.append(self.fixture(s, angle_deg))
        return fixtures
