"""
Replay of a walk in Swift.

The arm, the module, the fixtures and the payload are 3D models made with Blender
(blender/build_meshes.py), one .glb file per rigid body in the folder meshes/. At every frame
each body is moved to its frame, computed with the kinematics of EraArm. If the folder is
missing (or with meshes=False) the arm is drawn as 8 plain cylinders instead.

The scene is drawn small and lifted above the floor: the camera, the lights and the fog of
Swift are made for table-top robots, and at full size (13 m) the view stays empty.
There are two layouts (class Scene): the module alone at 1:10, or the module in its place on
the International Space Station at 1:40 (meshes/iss.glb, made by blender/build_iss.py).
"""

from pathlib import Path

import numpy as np
import spatialgeometry as sg
import spatialmath as sm
import swift

from .walker import PHASES

COLOR_STATION = (0.80, 0.82, 0.85, 1.0)
COLOR_LIMB = (0.95, 0.95, 0.93, 1.0)
COLOR_WRIST = (0.16, 0.47, 0.84, 1.0)
COLOR_FIXTURE = (0.92, 0.41, 0.20, 1.0)
COLOR_PAYLOAD = (0.95, 0.72, 0.20, 1.0)

MESH_DIR = Path(__file__).resolve().parent.parent / "meshes"
# The part used for each of the 8 bodies. The arm is symmetric: the last four bodies are the
# first four parts again, turned by half a turn about y and attached by their other end.
BODY_PARTS = ["gripper", "wrist_roll", "wrist_yaw", "limb", "limb", "wrist_yaw", "wrist_roll", "gripper"]
# Sizes that the module and the payload have in the mesh files (see blender/build_meshes.py)
MESH_STATION = (13.0, 2.1)             # length, radius
MESH_PAYLOAD = (1.0, 1.0, 0.8)


class Scene:
    """How the world (the frame of the module, in meters) is drawn in Swift.

    A world point p is drawn at scale * axes @ p + center. The camera and the two lights are
    given as offsets from the center, in the Swift scene.
    """

    def __init__(self, scale, center, axes=None, camera=((0.75, 1.2, 0.7), (0.0, 0.0, 0.15)),
                 sun=(1.0, 1.2, 1.25), fill=(-0.8, 1.2, -0.35)):
        if axes is None:
            axes = np.eye(3)
        self.scale = scale
        self.center = center    # where the center of the module is drawn
        self.axes = axes        # the world axes, in the Swift scene
        self.camera = camera    # (eye, target)
        self.sun = sun          # light that casts the shadows
        self.fill = fill        # second light, no shadows

    def point(self, p):
        """World position [m] -> position in the Swift scene."""
        return self.scale * self.axes @ np.asarray(p) + self.center

    def pose(self, T=None):
        """World frame (4 x 4, identity if not given) -> pose in the Swift scene."""
        if T is None:
            T = np.eye(4)
        R = self.axes @ T[:3, :3]
        return sm.SE3.Rt(R, self.point(T[:3, 3]), check=False)

    def segment(self, p0, p1):
        """Pose in the Swift scene of a cylinder (axis = local z, centered) that joins p0 and p1."""
        p0 = self.point(p0)
        p1 = self.point(p1)
        z = (p1 - p0) / np.linalg.norm(p1 - p0)
        # x: any direction perpendicular to z
        if abs(z[0]) < 0.9:
            helper = np.array([1.0, 0, 0])
        else:
            helper = np.array([0, 1.0, 0])
        x = np.cross(helper, z)
        x /= np.linalg.norm(x)
        y = np.cross(z, x)
        return sm.SE3.Rt(np.column_stack([x, y, z]), (p0 + p1) / 2)

    def mesh(self, part, T=None, scale=(1.0, 1.0, 1.0)):
        """A part made with Blender, at the world frame T."""
        size = [self.scale * scale[0], self.scale * scale[1], self.scale * scale[2]]
        return sg.Mesh(filename=str(MESH_DIR / f"{part}.glb"), scale=size, pose=self.pose(T))

    def lights(self):
        """Lights on the side of the camera (the default ones of Swift light the -y side)."""
        sky = swift.HemisphereLight(sky_color=(0.45, 0.45, 0.45), ground_color=(0.13, 0.13, 0.2))
        sun = swift.DirectionalLight(position=self.center + self.sun, target=self.center, intensity=1.35)
        fill = swift.DirectionalLight(position=self.center + self.fill, target=self.center, cast_shadow=False)
        return [sky, sun, fill]


# The module alone, lying along x at 1:10. The camera is on the +y side, where the default routes go.
CLOSE_UP = Scene(scale=0.1, center=np.array([0.0, 0.0, 0.75]))

# The module on the station, at 1:40. The Swift axes are: x = port side, y = aft, z = away from
# the Earth. The module hangs from Zvezda towards the Earth (as Nauka does): its x axis points
# down, its z axis (phi = 90) aft, its y axis (phi = 0) starboard. Same numbers as MODULE_AXES in
# blender/build_iss.py. The camera is aft of the module, on the starboard side, a bit below.
# Everything is drawn 12 m above the floor of Swift: the camera does not draw what is farther
# than 10 m, so the floor and the shadows on it disappear and the station floats.
ON_ISS = Scene(scale=0.025, center=np.array([0.0, 0.0, 12.0]),
               axes=np.array([[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]]),
               camera=((-0.3, 0.42, -0.08), (0.0, 0.0, 0.02)), sun=(-1.0, 1.3, 1.0), fill=(0.8, 0.6, -0.9))


class _MeshArm:
    """The arm drawn with the Blender parts: one mesh per rigid body.

    The two limbs of the model lie side by side at the elbow, so the model is not the same
    when it is seen from the other end: after a base swap the bodies are numbered from the
    other gripper, and every part must be turned by half a turn about its own axis to stay
    where it was (`swapped`).
    """

    def __init__(self, scene, arm, q, base):
        self.scene = scene
        self.arm = arm
        # pose of each part in the frame of its body: the first four parts are drawn as they
        # are, the last four are turned and attached by their other end
        self.offsets = []
        for i in range(4):
            self.offsets.append(np.eye(4))
        for length in arm.body_lengths[4:]:
            self.offsets.append((sm.SE3(0, 0, length) * sm.SE3.Ry(np.pi)).A)
        # the same, after a base swap
        self.offsets_swapped = []
        for offset in self.offsets:
            self.offsets_swapped.append(offset @ sm.SE3.Rz(np.pi).A)

        frames = self.frames(q, base)
        self.shapes = []
        for i in range(len(BODY_PARTS)):
            self.shapes.append(scene.mesh(BODY_PARTS[i], frames[i]))

    def frames(self, q, base, swapped=False):
        """World frames of the 8 parts."""
        if swapped:
            offsets = self.offsets_swapped
        else:
            offsets = self.offsets
        body_frames = self.arm.link_frames(q, base)
        frames = []
        for i in range(len(body_frames)):
            frames.append(body_frames[i] @ offsets[i])
        return frames

    def update(self, q, base, swapped=False):
        frames = self.frames(q, base, swapped)
        for i in range(len(self.shapes)):
            self.shapes[i].T = self.scene.pose(frames[i])


class _CylinderArm:
    """The arm drawn without 3D models: one cylinder per straight segment."""

    def __init__(self, scene, arm, q, base):
        self.scene = scene
        self.arm = arm
        sk = arm.skeleton(q, base)
        lengths = np.linalg.norm(np.diff(sk, axis=0), axis=1)
        self.shapes = []
        for i in range(len(lengths)):
            if lengths[i] > 1.0:     # a limb
                radius = 0.12
                color = COLOR_LIMB
            else:                    # a part of a wrist
                radius = 0.16
                color = COLOR_WRIST
            cylinder = sg.Cylinder(radius=scene.scale * radius, length=scene.scale * float(lengths[i]),
                                   pose=scene.segment(sk[i], sk[i + 1]), color=color)
            self.shapes.append(cylinder)

    def update(self, q, base, swapped=False):
        sk = self.arm.skeleton(q, base)
        for i in range(len(self.shapes)):
            self.shapes[i].T = self.scene.segment(sk[i], sk[i + 1])


class SwiftWalkReplay:
    def __init__(self, log, arm, station, payload=None, browser=None, speedup=20.0,
                 headless=False, meshes=True, iss=False):
        self.log = log
        self.arm = arm
        self.station = station
        self.payload = payload
        self.browser = browser
        self.headless = headless
        self.speedup = speedup    # the real arm is slow: play faster than real time
        self.meshes = meshes and (MESH_DIR / "limb.glb").exists()
        self.iss = iss and (MESH_DIR / "iss.glb").exists()   # the station around the module
        if iss and not self.iss:
            print("meshes/iss.glb is missing (see blender/build_iss.py): the module is shown alone")
        if self.iss:
            self.scene = ON_ISS
        else:
            self.scene = CLOSE_UP

    # ------------------------------------------------------------------ what is drawn
    def _station_shape(self):
        st = self.station
        sc = self.scene
        if self.meshes:
            # the mesh has the default size: stretch it to the size of this station
            along = st.length / MESH_STATION[0]
            across = st.radius / MESH_STATION[1]
            return sc.mesh("module", scale=(along, across, across))
        return sg.Cylinder(radius=sc.scale * st.radius, length=sc.scale * st.length,
                           pose=sc.pose(sm.SE3.Ry(np.pi / 2).A), color=COLOR_STATION)

    def _fixture_shape(self, fx):
        sc = self.scene
        if self.meshes:
            return sc.mesh("fixture", fx.A)
        return sg.Cylinder(radius=sc.scale * 0.25, length=sc.scale * 0.06, pose=sc.pose(fx.A), color=COLOR_FIXTURE)

    def _payload_shape(self):
        size = self.payload.size
        frame = self._payload_frame(0)
        if self.meshes:
            stretch = [size[0] / MESH_PAYLOAD[0], size[1] / MESH_PAYLOAD[1], size[2] / MESH_PAYLOAD[2]]
            return self.scene.mesh("payload", frame, scale=stretch)
        s = self.scene.scale
        return sg.Cuboid(scale=[s * size[0], s * size[1], s * size[2]], pose=self.scene.pose(frame),
                         color=COLOR_PAYLOAD)

    def _payload_frame(self, k):
        """World frame of the drawing of the payload (its frame is on the bottom face, a Cuboid is centered)."""
        A = self.log.payload[k].copy()
        if not self.meshes:
            A[:3, 3] += A[:3, 2] * self.payload.height / 2
        return A

    # ------------------------------------------------------------------ replay
    def play(self):
        log = self.log
        arm = self.arm
        scene = self.scene
        env = swift.Swift()
        env.launch(realtime=not self.headless, browser=self.browser, headless=self.headless, lights=scene.lights())
        env.set_camera_pose(scene.center + scene.camera[0], scene.center + scene.camera[1])

        # the station and the fixtures
        if self.iss:
            env.add(scene.mesh("iss"))
        env.add(self._station_shape())
        first_tip = arm.fkine(log.q[0], log.bases[0]) * arm.FLIP
        fixtures = [log.bases[0], first_tip]
        for target in log.targets:
            fixtures.append(target)
        for fx in fixtures:
            env.add(self._fixture_shape(fx))

        # the arm, the payload and a line of text
        if self.meshes:
            drawing = _MeshArm(scene, arm, log.q[0], log.bases[0])
        else:
            drawing = _CylinderArm(scene, arm, log.q[0], log.bases[0])
        for shape in drawing.shapes:
            env.add(shape)
        box = None
        if self.payload is not None:
            box = self._payload_shape()
            env.add(box)
        label = swift.Label("")
        env.add(label)

        # how many times the base was swapped before each action (odd = the arm stands on its other end)
        swaps = [0]
        for kind in log.kinds:
            if kind == "step":
                swaps.append(swaps[-1] + 1)
            else:
                swaps.append(swaps[-1])

        dt = log.t[1] - log.t[0]
        stride = max(1, int(round(self.speedup * 0.05 / dt)))   # samples per frame: about 20 frames per second
        for k in range(0, len(log), stride):
            action = log.step[k]
            swapped = swaps[action] % 2 == 1
            drawing.update(log.q[k], log.bases[action], swapped=swapped)
            if box is not None:
                box.T = scene.pose(self._payload_frame(k))
            label.label = (f"t = {log.t[k]:.0f} s | action {action + 1}/{len(log.bases)} "
                           f"({log.kinds[action]}): {PHASES[log.phase[k]]} | "
                           f"error {1000 * log.err_pos[k]:.2f} mm | clearance {log.clearance[k]:.2f} m")
            env.step(stride * dt / self.speedup)
        if not self.headless:
            env.hold()
