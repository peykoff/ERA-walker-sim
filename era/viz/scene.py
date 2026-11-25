import numpy as np
import spatialgeometry as sg
import spatialmath as sm
import swift

from era.model.arm import MESH_DIR, SCALE, mesh
from era.model.payload import COLORS
from era.model.station import FIXTURE_SIZE

# How far the ISS is drawn from the axis of the module, beside it [m]: the arm reaches about 13 m
# from the axis and the station comes 13 m out from Nauka, so the arm never gets to it
STATION_GAP = 30.0
ORANGE = (0.92, 0.41, 0.20, 1.0)
GREEN = (0.20, 0.75, 0.35, 1.0)


def on_module(module, point):
    """A point given in the frame of the module (Swift units), in the frame of Swift."""
    return module.frame.R @ np.array(point) + module.frame.t


class Scene:
    """Swift with the module, its fixtures (the goal one in green) and the arm."""

    def __init__(self, module, fixtures, goal_index=None, pads=(), goals=()):
        # region 3D meshes (vibe-coded)
        # Lights on the side of the camera (the default ones of Swift light the other side)
        center = module.frame.t
        lights = [
            swift.HemisphereLight(sky_color=(0.45, 0.45, 0.45), ground_color=(0.13, 0.13, 0.2)),
            swift.DirectionalLight(position=on_module(module, [1.0, 1.2, 1.25]), target=center, intensity=1.35),
            swift.DirectionalLight(position=on_module(module, [-0.8, 1.2, -0.35]), target=center,
                                   cast_shadow=False),
        ]
        # endregion

        self.env = swift.Swift()
        self.env.launch(realtime=True, lights=lights)
        # camera position and point it looks at, both relative to the center of the module: in front
        # of it, on the side of its top, a little above its middle (the module stands up)
        self.env.set_camera_pose(center + [1.1, 1.6, 0.25], center + [0.3, 0.0, -0.05])

        # region 3D meshes (vibe-coded with AI, outside the course)
        self.env.add(mesh("module", module.frame))
        # The International Space Station (meshes/iss.glb, made by blender/build_iss_igoal.py from
        # a NASA model), behind the module: its Nauka parallel to the module, STATION_GAP away,
        # so it is turned as the module, with the Earth below and the truss lying across
        if (MESH_DIR / "iss.glb").exists():
            self.env.add(mesh("iss", module.frame * sm.SE3(0, -STATION_GAP * SCALE, 0)))
        # endregion

        for i in range(len(fixtures)):
            color = ORANGE
            if i == goal_index:
                color = GREEN
            self.env.add(sg.Cylinder(radius=FIXTURE_SIZE * SCALE, length=0.05 * SCALE, pose=fixtures[i],
                                     color=color))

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
