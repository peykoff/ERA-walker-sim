from pathlib import Path

import numpy as np
import roboticstoolbox as rtb
import spatialgeometry as sg
import spatialmath as sm
from roboticstoolbox import ET

SCALE = 0.1 # swift scale

# region AI-generated, outside the course: boxes around the parts of the arm, for the clearance checks
# [m], in the frame of each 3D part: (low corner, high corner)
LINK_BOUNDS = {
    'gripper': (
        ((-.51, -.34, .03), (.26, .34, .17)),
        ((-.57, -.34, .17), (.28, .34, .61)),
    ),
    'wrist_roll': (((-.19, -.19, .30), (.19, .19, .65)),),
    'wrist_yaw': (((-.15, -.18, -.15), (.19, .29, .68)),),
    'limb': (
        ((-.39, -.27, -.19), (0, .21, .75)),
        ((-.37, -.27, .75), (0, .21, 1.85)),
        ((-.60, -.27, 1.85), (0, .21, 3.55)),
        ((-.39, -.27, 3.55), (0, .21, 4.50)),
    ),
    'elbow': (((-.15, -.21, -.21), (.15, .21, .21)),),
}
# the 8 corners of a box, as 0/1 along x, y and z
BOX_CORNERS = np.array([[0, 0, 0], [0, 0, 1], [0, 1, 0], [0, 1, 1], [1, 0, 0], [1, 0, 1], [1, 1, 0], [1, 1, 1]])
# endregion

# Joint limits [deg]: our assumption, the real ones of ERA are not public. The same for the two
# halves of the arm and symmetric about 0, so that they still hold after a change of base
# (swap_base reads the joints from the other end, some with the opposite sign)
ROLL, YAW, PITCH = 270.0, 150.0, 180.0
# The elbow bends one way only: the angle between the two limbs goes from 30 deg (folded) to
# 160 deg (almost straight). q3 = 0 is the straight arm, so q3 = 180 - that angle, from 20 to
# 150 deg. swap_base keeps q3 as it is, so these limits hold after a change of base too. The
# straight arm (the singularity of the elbow) is out of the limits
ELBOW_FOLDED, ELBOW_OPEN = 30.0, 160.0
LOWER_LIMITS = np.radians([-ROLL, -YAW, -PITCH, 180.0 - ELBOW_OPEN, -PITCH, -YAW, -ROLL])
UPPER_LIMITS = np.radians([ROLL, YAW, PITCH, 180.0 - ELBOW_FOLDED, PITCH, YAW, ROLL])


# region AI-generated, outside the course: 3D meshes

MESH_DIR = Path(__file__).resolve().parent.parent.parent / "meshes"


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

        self.a, self.b, self.c, self.L = a, b, c, L

        # Distance from the face of a gripper to its yaw joint, along the axis of the gripper
        self.wrist = a + b

        # Longest distance between the two yaw joints (elbow and pitches straight).
        # Not called `reach`: rtb.Robot already has a read-only property with that name
        self.span = 2 * c + 2 * L

        ets = (ET.tz(a) * ET.Rz() * ET.tz(b) * ET.Ry() * ET.tz(c) * ET.Rx()
               * ET.tz(L) * ET.Rx() * ET.tz(L)
               * ET.Rx() * ET.tz(c) * ET.Ry() * ET.tz(b) * ET.Rz() * ET.tz(a))

        super().__init__(ets, name="ERA")

        # region AI-generated, outside the course: 3D meshes
        
        # Link i starts at joint i, so it carries the part that goes from joint i to the next
        # joint. The second half of the arm reuses the parts of the first half: turned by half
        # a turn and attached by their other end.
        same = sm.SE3()
        self.links[0].geometry = [mesh("wrist_roll", same)]
        self.links[1].geometry = [mesh("wrist_yaw", same)]
        # The elbow is one drum, as on the real arm: it is drawn once, with the first limb. It is
        # round and the same on both sides, so it looks the same whichever limb carries it, also
        # after a change of base
        self.links[2].geometry = [mesh("limb", same), mesh("elbow", sm.SE3(0, 0, L))]
        self.links[3].geometry = [mesh("limb", sm.SE3(0, 0, L) * sm.SE3.Ry(np.pi))]
        self.links[4].geometry = [mesh("wrist_yaw", sm.SE3(0, 0, c) * sm.SE3.Ry(np.pi))]
        self.links[5].geometry = [mesh("wrist_roll", sm.SE3(0, 0, b) * sm.SE3.Ry(np.pi))]
        self.links[6].geometry = [mesh("gripper", sm.SE3(0, 0, a) * sm.SE3.Ry(np.pi))]
        # The gripper at the base does not move with any joint: it is drawn apart, on the base
        # (see base_gripper), and moved to the new base at every change of base
        self.base_mesh = None
        # endregion

        # region AI-generated, outside the course: boxes around the parts of the arm
        # Boxes around the parts of the arm, for the clearance from the module: (frame, part,
        # transform) with frame 0 the base gripper and frame i the end of link i
        parts = [(0, 'gripper', np.eye(4))]
        for i in range(self.n):
            for shape in self.links[i].geometry:
                parts.append((i + 1, Path(shape.filename).stem, shape.T))
        self.box_frames = []
        self.box_points = []
        for frame, part, transform in parts:
            for low, high in LINK_BOUNDS[part]:
                corners = (low + BOX_CORNERS * (np.subtract(high, low))) * SCALE
                self.box_frames.append(frame)
                self.box_points.append(corners @ transform[:3, :3].T + transform[:3, 3])
        self.box_points = np.array(self.box_points)
        # thickness of the arm: farthest corner of a box from the axis of its link (z)
        self.link_radius = float(np.max(np.hypot(self.box_points[:, :, 0], self.box_points[:, :, 1])))
        # endregion

        # Start posture: the arm stays in the vertical plane along the module (rolls at +90 and
        # -90 deg, yaws at 0), elbow bent, free gripper about 4 m above the module and facing it
        # (pitches add up to 180 deg)
        self.qr = np.array([np.pi / 2, 0, 0.2, 1.4, np.pi - 1.6, 0, -np.pi / 2])
        self.q = self.qr.copy()
        self.qlim = np.array([LOWER_LIMITS, UPPER_LIMITS])

    def within_limits(self, q):
        """True if every joint of q is inside its limits."""
        return bool(np.all(q >= self.qlim[0]) and np.all(q <= self.qlim[1]))

    def seeds(self):
        """Start postures for the inverse kinematics: qr and the opposite one."""
        return self.qr, -self.qr

    # region AI-generated, outside the course: inverse-kinematics solutions moved inside the joint limits
    def elbow_up(self, q):
        """The same pose of the free gripper with the elbow bent the positive way (the only one
        within its limits). The arm turned by half a turn about the axis of every link:
        Rz(pi) moved along the chain changes the sign of the yaws (y) and of the pitches and the
        elbow (x), and is absorbed by the two rolls (z)."""
        if q[3] >= 0:
            return q
        return np.array([q[0] + np.pi, -q[1], -q[2], -q[3], -q[4], -q[5], q[6] + np.pi])

    def closest_within_limits(self, q, reference):
        """The same posture as q (elbow bent the positive way), each joint moved by whole turns
        to be as close as possible to `reference` while inside its limits; None if a joint
        cannot be inside them (the elbow out of 20-150 deg)."""
        q = self.elbow_up(q)
        result = np.zeros(self.n)
        for i in range(self.n):
            best = None
            for turns in range(-2, 3):
                angle = q[i] + 2 * np.pi * turns
                inside = self.qlim[0, i] <= angle <= self.qlim[1, i]
                if inside and (best is None or abs(angle - reference[i]) < abs(best - reference[i])):
                    best = angle
            if best is None:
                return None
            result[i] = best
        return result
    # endregion

    def posture(self, goal, seed=None):
        """Joint angles that put the free gripper on `goal` (world frame), or None.

        Numerical inverse kinematics (Levenberg-Marquardt) from `seed` (default: qr). The
        solution is taken inside the joint limits by whole turns of the joints, closest to the
        seed. Different seeds can give different solutions: the arm is redundant (7 joints for
        a 6D pose).
        """
        if seed is None:
            seed = self.qr
        result = self.ikine_LM(self.base.inv() * goal, q0=seed, slimit=5, joint_limits=False, seed=0)
        if not result.success:
            return None
        return self.closest_within_limits(result.q, seed)

    # region AI-generated, outside the course: points and boxes of the arm, for the clearance checks
    def body_points(self, q, trim=0.6 * SCALE):
        """45 points on the axis of the arm in posture q, for the distance from the parked cargo
        (the thickness of the links is `link_radius`).

        The first and last `trim` of the arm are left out: there the grippers touch
        the fixtures by design.
        """
        joints = self.fkine_all(q).t
        arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(joints, axis=0), axis=1))]
        samples = np.linspace(trim, arc[-1] - trim, 45)
        points = np.zeros((45, 3))
        for axis in range(3):
            points[:, axis] = np.interp(samples, arc, joints[:, axis])
        return points

    def body_boxes(self, q):
        """Corners of the boxes around the parts of the arm in posture q (Swift frame)."""
        frames = np.asarray(self.fkine_all(q).A)[self.box_frames]
        return self.box_points @ frames[:, :3, :3].transpose(0, 2, 1) + frames[:, None, :3, 3]
    # endregion

    # region AI-generated, outside the course: change of base (the idea of the project)
    def swap_base(self, fixture):
        """Change of base: the free gripper, latched on `fixture`, becomes the base.

        The arm is the same read from both ends, so the model stays the same: only the joints
        are read from the other end. Reading the chain backwards inverts every joint (angle -q);
        the new chain also starts turned by half a turn about y (Ry(pi)), which changes the sign
        of the rotations about z and x back again. So the rolls (z), the pitches and the elbow (x)
        keep their sign, the yaws (y) change it:
            q_new = [q6, -q5, q4, q3, q2, -q1, q0]
        Half a turn about y, and not about x, because it is the same half turn that maps one half
        of the arm onto the other one (also in the 3D parts), so every part stays the same.
        The robot does not move: the old base becomes the free gripper.
        """
        q = self.q
        self.q = np.array([q[6], -q[5], q[4], q[3], q[2], -q[1], q[0]])
        self.qd = np.zeros(self.n)
        self.base = fixture
        if self.base_mesh is not None:
            self.base_mesh.T = fixture    # the base gripper is drawn on the new base
    # endregion

    # region AI-generated, outside the course: 3D meshes

    def base_gripper(self):
        """The gripper that holds the base fixture, as a 3D part to add to Swift."""
        self.base_mesh = mesh("gripper", self.base)
        return self.base_mesh
    # endregion
