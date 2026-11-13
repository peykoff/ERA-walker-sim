"""
Kinematic model of an ERA-like arm (European Robotic Arm, on the ISS module Nauka).

The arm is symmetric: roll - yaw - pitch | pitch (elbow) | pitch - yaw - roll, with an
identical gripper at both ends. Either end can hold a fixture of the station and act as
the base, so the arm "walks" by swapping its base.

The model is written as a sequence of elementary transforms (ETS, notebooks 3 and 4).
The dimensions are approximate: the real arm is about 11.3 m long with two 4-5 m limbs.

The pose of the base in the world is NOT stored in the toolbox robot: it is passed
explicitly to every method, because it changes at every step of the walk.
"""

import numpy as np
import roboticstoolbox as rtb
import spatialmath as sm
from roboticstoolbox import ET


class EraArm:
    WRIST_A = 0.3    # [m] gripper -> roll joint
    WRIST_B = 0.5    # [m] roll -> yaw joint
    WRIST_C = 0.5    # [m] yaw -> pitch joint
    LIMB = 4.3       # [m] pitch -> elbow
    N_JOINTS = 7
    JOINT_NAMES = ["roll 1", "yaw 1", "pitch 1", "elbow", "pitch 2", "yaw 2", "roll 2"]

    # Two grippers that face each other have opposite z axes: tip frame = fixture frame * FLIP
    FLIP = sm.SE3.Rx(np.pi)

    def __init__(self):
        a = self.WRIST_A
        b = self.WRIST_B
        c = self.WRIST_C
        L = self.LIMB
        self.ets = (ET.tz(a) * ET.Rz() * ET.tz(b) * ET.Ry() * ET.tz(c) * ET.Rx()
                    * ET.tz(L) * ET.Rx() * ET.tz(L)
                    * ET.Rx() * ET.tz(c) * ET.Ry() * ET.tz(b) * ET.Rz() * ET.tz(a))
        self.robot = rtb.Robot(self.ets, name="ERA-like")
        self.length = 2 * (a + b + c + L)

    # ------------------------------------------------------------------ kinematics
    def fkine(self, q, base):
        """Pose of the free gripper in the world frame."""
        return base * self.robot.fkine(q)

    def jacobian(self, q, base):
        """Geometric Jacobian (6 x 7) of the free gripper, expressed in the world frame.

        The toolbox gives it in the base frame: both the linear part (rows 0-2) and the
        angular part (rows 3-5) are rotated into the world frame.
        """
        J = self.robot.jacob0(q)
        R = base.R
        linear = R @ J[:3]
        angular = R @ J[3:]
        return np.vstack([linear, angular])

    def ikine(self, T_world, base, q0):
        """Numerical inverse kinematics (Levenberg-Marquardt, as in the notebooks).

        When a search from q0 fails, the solver restarts from random postures. Its random
        generator is seeded, so the same call always gives the same answer.
        """
        T_in_base = base.inv() * T_world
        return self.robot.ikine_LM(T_in_base, q0=q0, joint_limits=False, seed=0)

    # ------------------------------------------------------------------ walking
    def swap(self, q, base):
        """Swap base and tip: same physical posture, seen from the other end.

        The joints are read in the reverse order. The three pitch joints change sign because
        the new base frame is the old tip frame turned by 180 degrees about x.
        """
        q = np.asarray(q, dtype=float)
        q_new = np.array([q[6], q[5], -q[4], -q[3], -q[2], q[1], q[0]])
        base_new = self.fkine(q, base) * self.FLIP
        return q_new, base_new

    # ------------------------------------------------------------------ geometry
    @property
    def body_lengths(self):
        """Length along z of the 8 rigid bodies, from the base gripper to the free gripper."""
        a = self.WRIST_A
        b = self.WRIST_B
        c = self.WRIST_C
        L = self.LIMB
        return [a, b, c, L, L, c, b, a]

    def link_frames(self, q, base):
        """World frames (8 x 4 x 4) of the 8 rigid bodies.

        Body 0 is the base gripper (its frame is the base). The frame of body i is on joint i,
        after its rotation, with z along the body. Used to draw the 3D model of the arm.
        """
        T = base.A.copy()
        frames = [T.copy()]
        j = 0
        for et in self.ets:
            if et.isjoint:
                T = T @ et.A(q[j])
                j += 1
                frames.append(T.copy())
            else:
                T = T @ et.A()
        return np.array(frames)

    def skeleton(self, q, base):
        """World positions of the 9 points that join the 8 straight segments of the arm."""
        T = base.A.copy()
        points = [T[:3, 3].copy()]
        j = 0
        for et in self.ets:
            if et.isjoint:
                T = T @ et.A(q[j])
                j += 1
            else:
                T = T @ et.A()
                points.append(T[:3, 3].copy())
        return np.array(points)

    def body_points(self, q, base, spacing=0.25, skip_ends=0.6):
        """Points sampled along the arm, every `spacing` meters, without the two grippers
        (the last `skip_ends` meters at each end touch the station by design)."""
        sk = self.skeleton(q, base)
        segment_lengths = np.linalg.norm(np.diff(sk, axis=0), axis=1)
        arc = np.concatenate([[0.0], np.cumsum(segment_lengths)])    # distance from the base along the arm
        s = np.arange(skip_ends, arc[-1] - skip_ends + 1e-9, spacing)
        x = np.interp(s, arc, sk[:, 0])
        y = np.interp(s, arc, sk[:, 1])
        z = np.interp(s, arc, sk[:, 2])
        return np.column_stack([x, y, z])
