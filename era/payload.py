"""A payload: a box that stands on a fixture and is grasped from its top face."""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
import spatialmath as sm

from .arm import EraArm


@dataclass
class Payload:
    """The payload frame is at the center of the bottom face, with z out of the station
    (when the box stands on a fixture, its frame coincides with the fixture frame)."""

    pose: sm.SE3                       # where it stands (updated when it is placed)
    size: tuple = (1.0, 1.0, 0.8)      # [m] along x, y, z of its frame
    held: bool = False
    start: sm.SE3 = field(init=False)

    def __post_init__(self) -> None:
        self.start = self.pose

    @property
    def height(self) -> float:
        return self.size[2]

    def grasp_pose(self, pose: sm.SE3) -> sm.SE3:
        """Pose of the gripper that holds the payload when the payload is at `pose`."""
        return pose * sm.SE3(0, 0, self.height) * EraArm.FLIP

    def pose_when_held(self, T_gripper: sm.SE3) -> sm.SE3:
        """Pose of the payload given the gripper that holds it (inverse of grasp_pose)."""
        return T_gripper * EraArm.FLIP * sm.SE3(0, 0, -self.height)

    def corners(self, pose: sm.SE3) -> np.ndarray:
        """World positions of the 8 corners."""
        sx, sy, sz = self.size
        local = np.array([[x, y, z] for z in (0, sz) for x, y in
                          ((-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2))])
        return (pose.R @ local.T).T + pose.t

    def points(self, pose: sm.SE3, n: int = 4) -> np.ndarray:
        """Points on a grid inside the box, for the distance from the station."""
        sx, sy, sz = self.size
        g = [np.linspace(-s / 2, s / 2, n) for s in (sx, sy)] + [np.linspace(0, sz, n)]
        local = np.array(np.meshgrid(*g)).reshape(3, -1)
        return (pose.R @ local).T + pose.t
