# region AI-generated, outside the course: cargo box

from itertools import product

import numpy as np
import spatialmath as sm

from era.model.arm import SCALE, mesh
from era.model.station import grasp

SIZE = np.array([1.0, 1.0, 0.8]) * SCALE
HEIGHT = SIZE[2]
COLOR = (0.96, 0.62, 0.17, 1)    # of the box and of its goal pad, in the map and in Swift
POINTS = np.array(list(product((-0.5, 0, 0.5), (-0.5, 0, 0.5), (0, 0.5, 1)))) * SIZE


def cargo_grasp(pose):
    return grasp(pose * sm.SE3.Tz(HEIGHT))


class Payload:
    def __init__(self, pose):
        self.pose = pose
        self.shape = None

    def add(self, env):
        # meshes/payload.glb (from v1): a box of SIZE with its frame on the bottom face and a
        # fixture on top, where the gripper takes it
        self.shape = mesh('payload', self.pose)
        env.add(self.shape)

    def move(self, pose):
        self.pose = pose
        if self.shape is not None:
            self.shape.T = pose

    def points(self, pose=None):
        if pose is None:
            pose = self.pose
        return POINTS @ pose.R.T + pose.t

# endregion
