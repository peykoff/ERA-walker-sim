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

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np
import spatialgeometry as sg
import spatialmath as sm
import swift

from .arm import EraArm
from .payload import Payload
from .station import Station
from .walker import PHASES, WalkLog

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


@dataclass
class Scene:
    """How the world (the frame of the module, in meters) is drawn in Swift.

    A world point p is drawn at scale * axes @ p + center. The camera and the two lights are
    given as offsets from the center, in the Swift scene.
    """

    scale: float
    center: np.ndarray                                        # where the center of the module is drawn
    axes: np.ndarray = field(default_factory=lambda: np.eye(3))   # the world axes, in the Swift scene
    camera: Tuple[tuple, tuple] = ((0.75, 1.2, 0.7), (0.0, 0.0, 0.15))   # eye, target
    sun: tuple = (1.0, 1.2, 1.25)                             # light that casts the shadows
    fill: tuple = (-0.8, 1.2, -0.35)                          # second light, no shadows

    def point(self, p: np.ndarray) -> np.ndarray:
        """World position [m] -> position in the Swift scene."""
        return self.scale * self.axes @ np.asarray(p) + self.center

    def pose(self, T: np.ndarray = np.eye(4)) -> sm.SE3:
        """World frame (4 x 4) -> pose in the Swift scene."""
        return sm.SE3.Rt(self.axes @ T[:3, :3], self.point(T[:3, 3]), check=False)

    def segment(self, p0: np.ndarray, p1: np.ndarray) -> sm.SE3:
        """Pose in the Swift scene of a cylinder (axis = local z, centered) that joins p0 and p1."""
        p0, p1 = self.point(p0), self.point(p1)
        z = (p1 - p0) / np.linalg.norm(p1 - p0)
        helper = np.array([1.0, 0, 0]) if abs(z[0]) < 0.9 else np.array([0, 1.0, 0])
        x = np.cross(helper, z)
        x /= np.linalg.norm(x)
        return sm.SE3.Rt(np.column_stack([x, np.cross(z, x), z]), (p0 + p1) / 2)

    def mesh(self, part: str, T: np.ndarray = np.eye(4), scale=(1.0, 1.0, 1.0)) -> sg.Mesh:
        """A part made with Blender, at the world frame T."""
        return sg.Mesh(filename=str(MESH_DIR / f"{part}.glb"), scale=[self.scale * v for v in scale], pose=self.pose(T))

    def lights(self) -> list:
        """Lights on the side of the camera (the default ones of Swift light the -y side)."""
        return [swift.HemisphereLight(sky_color=(0.45, 0.45, 0.45), ground_color=(0.13, 0.13, 0.2)),
                swift.DirectionalLight(position=self.center + self.sun, target=self.center, intensity=1.35),
                swift.DirectionalLight(position=self.center + self.fill, target=self.center, cast_shadow=False)]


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

    def __init__(self, scene: Scene, arm: EraArm, q: np.ndarray, base: sm.SE3) -> None:
        self.scene, self.arm = scene, arm
        other_end = [(sm.SE3(0, 0, length) * sm.SE3.Ry(np.pi)).A for length in arm.body_lengths[4:]]
        self.offsets = {False: [np.eye(4)] * 4 + other_end}
        self.offsets[True] = [offset @ sm.SE3.Rz(np.pi).A for offset in self.offsets[False]]
        self.shapes = [scene.mesh(part, T) for part, T in zip(BODY_PARTS, self.frames(q, base))]

    def frames(self, q: np.ndarray, base: sm.SE3, swapped: bool = False) -> List[np.ndarray]:
        """World frames of the 8 parts."""
        return [T @ offset for T, offset in zip(self.arm.link_frames(q, base), self.offsets[swapped])]

    def update(self, q: np.ndarray, base: sm.SE3, swapped: bool = False) -> None:
        for shape, T in zip(self.shapes, self.frames(q, base, swapped)):
            shape.T = self.scene.pose(T)


class _CylinderArm:
    """The arm drawn without 3D models: one cylinder per straight segment."""

    def __init__(self, scene: Scene, arm: EraArm, q: np.ndarray, base: sm.SE3) -> None:
        self.scene, self.arm = scene, arm
        sk = arm.skeleton(q, base)
        self.shapes = []
        for i, length in enumerate(np.linalg.norm(np.diff(sk, axis=0), axis=1)):
            limb = length > 1.0
            self.shapes.append(sg.Cylinder(radius=scene.scale * (0.12 if limb else 0.16), length=scene.scale * float(length),
                                           pose=scene.segment(sk[i], sk[i + 1]),
                                           color=COLOR_LIMB if limb else COLOR_WRIST))

    def update(self, q: np.ndarray, base: sm.SE3, swapped: bool = False) -> None:
        sk = self.arm.skeleton(q, base)
        for i, shape in enumerate(self.shapes):
            shape.T = self.scene.segment(sk[i], sk[i + 1])


class SwiftWalkReplay:
    def __init__(self, log: WalkLog, arm: EraArm, station: Station, payload: Optional[Payload] = None, browser: Optional[str] = None,
                 speedup: float = 20.0, headless: bool = False, meshes: bool = True, iss: bool = False) -> None:
        self.log, self.arm, self.station, self.payload = log, arm, station, payload
        self.browser = browser
        self.headless = headless
        self.speedup = speedup    # the real arm is slow: play faster than real time
        self.meshes = meshes and (MESH_DIR / "limb.glb").exists()
        self.iss = iss and (MESH_DIR / "iss.glb").exists()   # the station around the module
        if iss and not self.iss:
            print("meshes/iss.glb is missing (see blender/build_iss.py): the module is shown alone")
        self.scene = ON_ISS if self.iss else CLOSE_UP

    # ------------------------------------------------------------------ what is drawn
    def _station_shape(self):
        st, sc = self.station, self.scene
        if self.meshes:
            return sc.mesh("module", scale=(st.length / MESH_STATION[0], st.radius / MESH_STATION[1], st.radius / MESH_STATION[1]))
        return sg.Cylinder(radius=sc.scale * st.radius, length=sc.scale * st.length,
                           pose=sc.pose(sm.SE3.Ry(np.pi / 2).A), color=COLOR_STATION)

    def _fixture_shape(self, fx: sm.SE3):
        sc = self.scene
        if self.meshes:
            return sc.mesh("fixture", fx.A)
        return sg.Cylinder(radius=sc.scale * 0.25, length=sc.scale * 0.06, pose=sc.pose(fx.A), color=COLOR_FIXTURE)

    def _payload_shape(self):
        size = self.payload.size
        if self.meshes:
            return self.scene.mesh("payload", self._payload_frame(0), scale=[v / m for v, m in zip(size, MESH_PAYLOAD)])
        return sg.Cuboid(scale=[self.scene.scale * v for v in size], pose=self.scene.pose(self._payload_frame(0)),
                         color=COLOR_PAYLOAD)

    def _payload_frame(self, k: int) -> np.ndarray:
        """World frame of the drawing of the payload (its frame is on the bottom face, a Cuboid is centered)."""
        A = self.log.payload[k].copy()
        if not self.meshes:
            A[:3, 3] += A[:3, 2] * self.payload.height / 2
        return A

    # ------------------------------------------------------------------ replay
    def play(self) -> None:
        log, arm = self.log, self.arm
        env = swift.Swift()
        scene = self.scene
        env.launch(realtime=not self.headless, browser=self.browser, headless=self.headless, lights=scene.lights())
        env.set_camera_pose(scene.center + scene.camera[0], scene.center + scene.camera[1])

        if self.iss:
            env.add(scene.mesh("iss"))
        env.add(self._station_shape())
        first_tip = arm.fkine(log.q[0], log.bases[0]) * arm.FLIP
        for fx in [log.bases[0], first_tip] + list(log.targets):
            env.add(self._fixture_shape(fx))
        drawing = (_MeshArm if self.meshes else _CylinderArm)(scene, arm, log.q[0], log.bases[0])
        for shape in drawing.shapes:
            env.add(shape)
        box = None
        if self.payload is not None:
            box = self._payload_shape()
            env.add(box)
        label = swift.Label("")
        env.add(label)

        # how many times the base was swapped before each action (odd = the arm stands on its other end)
        swaps = np.concatenate([[0], np.cumsum([kind == "step" for kind in log.kinds])])
        dt = log.t[1] - log.t[0]
        stride = max(1, int(round(self.speedup * 0.05 / dt)))   # about 20 frames per second
        for k in range(0, len(log), stride):
            drawing.update(log.q[k], log.bases[log.step[k]], swapped=bool(swaps[log.step[k]] % 2))
            if box is not None:
                box.T = scene.pose(self._payload_frame(k))
            label.label = (f"t = {log.t[k]:.0f} s | action {log.step[k] + 1}/{len(log.bases)} "
                           f"({log.kinds[log.step[k]]}): {PHASES[log.phase[k]]} | "
                           f"error {1000 * log.err_pos[k]:.2f} mm | clearance {log.clearance[k]:.2f} m")
            env.step(stride * dt / self.speedup)
        if not self.headless:
            env.hold()
