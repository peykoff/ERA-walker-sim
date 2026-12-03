import numpy as np
import spatialgeometry as sg
import spatialmath as sm
import swift

from era.model.arm import MESH_DIR, SCALE, mesh
from era.model.nauka import Nauka
from era.model.payload import COLORS
from era.model.station import FIXTURE_SIZE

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

        on_nauka = isinstance(module, Nauka)
        self.env = swift.Swift()
        self.env.launch(realtime=True, lights=lights)
        # camera position and point it looks at, both relative to the center of the module: in front
        # of it, on the side of its top, a little above its middle (the module stands up)
        camera = [0.95, -1.5, -0.15] if on_nauka else [1.1, 1.6, 0.25]
        target = [0.0, 0.0, -0.20] if on_nauka else [0.3, 0.0, -0.05]
        self.env.set_camera_pose(center + camera, center + target)

        # region 3D meshes (vibe-coded with AI, outside the course)
        if on_nauka:
            self.env.add(mesh('iss_nauka', module.frame))
            for i, ((low, high), rotation) in enumerate(zip(module.boxes, module.box_rotations)):
                pose = module.frame * sm.SE3.Rt(rotation, rotation @ ((low + high) / 2))
                color = (0.36, 0.62, 1.0, 0.25) if i < 2 else (0.94, 0.45, 0.18, 0.25)
                self.env.add(sg.Cuboid(scale=high - low, pose=pose, color=color))
        else:
            self.env.add(mesh('module', module.frame))
        # The International Space Station (meshes/iss.glb, made by blender/build_iss_igoal.py from
        # a NASA model) without Nauka, already in the frame of the module: the module is in the
        # place of Nauka, from the nadir port of Zvezda (top) to Prichal (bottom, to the Earth)
        if not on_nauka and (MESH_DIR / 'iss.glb').exists():
            self.env.add(mesh('iss', module.frame))
        # endregion

        radius = 0.16 if on_nauka else FIXTURE_SIZE
        for i in range(len(fixtures)):
            color = ORANGE
            if i == goal_index:
                color = GREEN
            self.env.add(sg.Cylinder(radius=radius * SCALE, length=0.05 * SCALE, pose=fixtures[i],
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
