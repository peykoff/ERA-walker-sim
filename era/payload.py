"""A payload: a box that stands on a fixture and is grasped from its top face."""

import numpy as np
import spatialmath as sm

from .arm import EraArm


class Payload:
    """The payload frame is at the center of the bottom face, with z out of the station
    (when the box stands on a fixture, its frame coincides with the fixture frame)."""

    def __init__(self, pose, size=(1.0, 1.0, 0.8)):
        self.pose = pose        # where it stands (updated when it is placed)
        self.start = pose       # where it stood at the start
        self.size = size        # [m] along x, y, z of its frame
        self.held = False

    @property
    def height(self):
        return self.size[2]

    def grasp_pose(self, pose):
        """Pose of the gripper that holds the payload when the payload is at `pose`."""
        return pose * sm.SE3(0, 0, self.height) * EraArm.FLIP

    def pose_when_held(self, T_gripper):
        """Pose of the payload given the gripper that holds it (inverse of grasp_pose)."""
        return T_gripper * EraArm.FLIP * sm.SE3(0, 0, -self.height)

    def corners(self, pose):
        """World positions of the 8 corners: first the 4 of the bottom face, then the 4 of the top face."""
        hx = self.size[0] / 2
        hy = self.size[1] / 2
        top = self.size[2]
        local = []
        for z in (0.0, top):
            local.append([-hx, -hy, z])
            local.append([hx, -hy, z])
            local.append([hx, hy, z])
            local.append([-hx, hy, z])
        local = np.array(local)
        return (pose.R @ local.T).T + pose.t

    def points(self, pose, n=4):
        """Points on an n x n x n grid inside the box, for the distance from the station."""
        xs = np.linspace(-self.size[0] / 2, self.size[0] / 2, n)
        ys = np.linspace(-self.size[1] / 2, self.size[1] / 2, n)
        zs = np.linspace(0.0, self.size[2], n)
        X, Y, Z = np.meshgrid(xs, ys, zs)
        local = np.vstack([X.ravel(), Y.ravel(), Z.ravel()])
        return (pose.R @ local).T + pose.t
