from pathlib import Path

import numpy as np
import roboticstoolbox as rtb
import spatialgeometry as sg
import spatialmath as sm
from roboticstoolbox import ET

SCALE = 0.1


# region 3D meshes (vibe-coded with AI, outside the course)
MESH_DIR = Path(__file__).resolve().parent / "meshes"


def mesh(part, pose):
    """A 3D part of the arm or of the station, drawn at 1:10, placed at `pose`."""
    return sg.Mesh(filename=str(MESH_DIR / f"{part}.glb"), scale=[SCALE, SCALE, SCALE], pose=pose)
# endregion


class EraArm(rtb.Robot):
    def __init__(self):
        a = 0.3 * SCALE    # gripper -> roll joint
        b = 0.5 * SCALE    # roll -> yaw joint
        c = 0.5 * SCALE    # yaw -> pitch joint
        L = 4.3 * SCALE    # pitch -> elbow (one limb)

        ets = (ET.tz(a) * ET.Rz() * ET.tz(b) * ET.Ry() * ET.tz(c) * ET.Rx()
               * ET.tz(L) * ET.Rx() * ET.tz(L)
               * ET.Rx() * ET.tz(c) * ET.Ry() * ET.tz(b) * ET.Rz() * ET.tz(a))
        super().__init__(ets, name="ERA")

        # region 3D meshes (vibe-coded with AI, outside the course)
        # Link i starts at joint i, so it carries the part that goes from joint i to the next
        # joint. The second half of the arm reuses the parts of the first half: turned by half
        # a turn and attached by their other end.
        same = sm.SE3()
        self.links[0].geometry = [mesh("wrist_roll", same)]
        self.links[1].geometry = [mesh("wrist_yaw", same)]
        self.links[2].geometry = [mesh("limb", same)]
        self.links[3].geometry = [mesh("limb", sm.SE3(0, 0, L) * sm.SE3.Ry(np.pi))]
        self.links[4].geometry = [mesh("wrist_yaw", sm.SE3(0, 0, c) * sm.SE3.Ry(np.pi))]
        self.links[5].geometry = [mesh("wrist_roll", sm.SE3(0, 0, b) * sm.SE3.Ry(np.pi))]
        self.links[6].geometry = [mesh("gripper", sm.SE3(0, 0, a) * sm.SE3.Ry(np.pi))]
        # The gripper at the base does not move with any joint: it is drawn apart, on the base
        # (see base_gripper), and moved to the new base at every change of base
        self.base_mesh = None
        # endregion

        # Start posture: the arm stays in the vertical plane along the module (rolls at 90 deg),
        # elbow bent, free gripper about 4 m above the module and facing it (pitches add up to 180 deg)
        self.qr = np.array([np.pi / 2, 0, 0.2, 1.4, np.pi - 1.6, 0, np.pi / 2])
        self.q = self.qr.copy()

    def swap_base(self, fixture):
        """Change of base: the free gripper, latched on `fixture`, becomes the base.

        The arm is the same read from both ends, so the model stays the same: only the joints
        are read from the other end. Reading the chain backwards inverts every joint (angle -q);
        the new chain also starts turned by half a turn about x (Rx(pi)), which changes the sign
        of the rotations about z and y back again. So the rolls (z) and yaws (y) keep their sign,
        the pitches and the elbow (x) change it:
            q_new = [q6, q5, -q4, -q3, -q2, q1, q0]
        The robot does not move: the old base becomes the free gripper.
        """
        q = self.q
        self.q = np.array([q[6], q[5], -q[4], -q[3], -q[2], q[1], q[0]])
        self.qd = np.zeros(self.n)
        self.base = fixture
        # region 3D meshes (vibe-coded with AI, outside the course)
        if self.base_mesh is not None:
            self.base_mesh.T = fixture    # the base gripper is drawn on the new base
        # endregion

    # region 3D meshes (vibe-coded with AI, outside the course)
    def base_gripper(self):
        """The gripper that holds the base fixture, as a 3D part to add to Swift."""
        self.base_mesh = mesh("gripper", self.base)
        return self.base_mesh
    # endregion
