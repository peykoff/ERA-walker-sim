"""
First test: the arm stands on a fixture of the module and moves its free gripper onto a second
fixture, with resolved-rate control running online in Swift.

    python main.py
"""

import numpy as np
import roboticstoolbox as rtb
import spatialgeometry as sg
import spatialmath as sm
import swift

from era_arm import SCALE, EraArm, mesh

ORANGE = (0.92, 0.41, 0.20, 1.0)

# The module: along x, 13 m long, radius 2.1 m (as in meshes/module.glb), lifted above the floor of Swift
MODULE_RADIUS = 2.1 * SCALE
MODULE_HEIGHT = 0.6


def fixture(s):
    """Frame of a fixture on top of the module, s meters along it: z points out of the module."""
    return sm.SE3(s * SCALE, 0, MODULE_HEIGHT + MODULE_RADIUS)


# region 3D meshes (vibe-coded)
# Lights on the side of the camera (the default ones of Swift light the other side)
center = np.array([0.0, 0.0, MODULE_HEIGHT])
lights = [
    swift.HemisphereLight(sky_color=(0.45, 0.45, 0.45), ground_color=(0.13, 0.13, 0.2)),
    swift.DirectionalLight(position=center + [1.0, 1.2, 1.25], target=center, intensity=1.35),
    swift.DirectionalLight(position=center + [-0.8, 1.2, -0.35], target=center, cast_shadow=False),
]
# endregion

env = swift.Swift()
env.launch(realtime=True, lights=lights)
env.set_camera_pose([0.75, 1.2, 1.45], [0.0, 0.0, 0.9])    # camera position, point it looks at

# region 3D meshes (vibe-coded with AI, outside the course)
# the module
env.add(mesh("module", sm.SE3(0, 0, MODULE_HEIGHT)))
# endregion

# the two fixtures
base_fixture = fixture(-3.0)
target_fixture = fixture(3.0)
for f in (base_fixture, target_fixture):
    env.add(sg.Cylinder(radius=0.3 * SCALE, length=0.05 * SCALE, pose=f, color=ORANGE))

# the arm, standing on the first fixture
arm = EraArm()
arm.base = base_fixture
env.add(arm)
# region 3D meshes (vibe-coded with AI, outside the course)
env.add(arm.base_gripper())
# endregion

# Goal: the free gripper on the second fixture, facing it (its z axis points into the module)
goal = target_fixture * sm.SE3.Rx(np.pi)

# Resolved-rate control, online: at every step read q, compute q_dot, let Swift move the robot
dt = 0.05
gain = 0.5
arrived = False
while not arrived:
    v, arrived = rtb.p_servo(arm.fkine(arm.q), goal, gain=gain, threshold=0.001)
    arm.qd = np.linalg.pinv(arm.jacobe(arm.q)) @ v
    env.step(dt)

print("the free gripper is on the second fixture")
env.hold()
