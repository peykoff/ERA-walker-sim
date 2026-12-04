from itertools import product

import numpy as np
import spatialmath as sm

from era.model.arm import SCALE, mesh
from era.model.station import grasp

SIZE = np.array([1.0, 1.0, 0.8]) * SCALE
HEIGHT = SIZE[2]
COLORS = [(0.96, 0.62, 0.17, 1), (0.23, 0.59, 0.87, 1), (0.64, 0.41, 0.81, 1)]
POINTS = np.array(list(product((-0.5, 0, 0.5), (-0.5, 0, 0.5), (0, 0.5, 1)))) * SIZE


def cargo_grasp(pose):
    return grasp(pose * sm.SE3.Tz(HEIGHT))


class Payload:
    def __init__(self, pose):
        self.pose = pose
        self.shape = None

    def add(self, env):
        # region 3D meshes (vibe-coded with AI, outside the course)
        # meshes/payload.glb (from v1): a box of SIZE with its frame on the bottom face and a
        # fixture on top, where the gripper takes it
        self.shape = mesh('payload', self.pose)
        # endregion
        env.add(self.shape)

    def move(self, pose):
        self.pose = pose
        if self.shape is not None:
            self.shape.T = pose

    def points(self, pose=None):
        pose = self.pose if pose is None else pose
        return POINTS @ pose.R.T + pose.t
