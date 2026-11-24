import numpy as np
import spatialgeometry as sg
import spatialmath as sm
import swift

from era.model.arm import SCALE, mesh
from era.model.payload import COLORS

ORANGE = (0.92, 0.41, 0.20, 1.0)
GREEN = (0.20, 0.75, 0.35, 1.0)


class Scene:
    """Swift with the module, its fixtures (the goal one in green) and the arm."""

    def __init__(self, module, fixtures, goal_index=None, pads=(), goals=()):
        # region 3D meshes (vibe-coded)
        # Lights on the side of the camera (the default ones of Swift light the other side)
        center = np.array([0.0, 0.0, module.height])
        lights = [
            swift.HemisphereLight(sky_color=(0.45, 0.45, 0.45), ground_color=(0.13, 0.13, 0.2)),
            swift.DirectionalLight(position=center + [1.0, 1.2, 1.25], target=center, intensity=1.35),
            swift.DirectionalLight(position=center + [-0.8, 1.2, -0.35], target=center, cast_shadow=False),
        ]
        # endregion

        self.env = swift.Swift()
        self.env.launch(realtime=True, lights=lights)
        self.env.set_camera_pose([0.75, 1.2, 1.45], [0.0, 0.0, 0.9])    # camera position, point it looks at

        # region 3D meshes (vibe-coded with AI, outside the course)
        self.env.add(mesh("module", sm.SE3(0, 0, module.height)))
        # endregion

        for i in range(len(fixtures)):
            color = ORANGE
            if i == goal_index:
                color = GREEN
            self.env.add(sg.Cylinder(radius=0.3 * SCALE, length=0.05 * SCALE, pose=fixtures[i], color=color))

        for i, pad in enumerate(pads):
            color = COLORS[goals.index(i)] if i in goals else (0.55, 0.56, 0.58, 1.0)
            self.env.add(sg.Cuboid(scale=[0.8 * SCALE, 0.8 * SCALE, 0.035 * SCALE], pose=pad, color=color))

    def add_arm(self, arm):
        """Draw the arm (and the gripper of its base)."""
        self.env.add(arm)
        # region 3D meshes (vibe-coded with AI, outside the course)
        self.env.add(arm.base_gripper())
        # endregion

    def hold(self):
        """Keep the window open."""
        self.env.hold()
