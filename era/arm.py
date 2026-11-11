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

from __future__ import annotations

from typing import Tuple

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

    def __init__(self) -> None:
        a, b, c, L = self.WRIST_A, self.WRIST_B, self.WRIST_C, self.LIMB
        self.ets = (ET.tz(a) * ET.Rz() * ET.tz(b) * ET.Ry() * ET.tz(c) * ET.Rx()
                    * ET.tz(L) * ET.Rx() * ET.tz(L)
                    * ET.Rx() * ET.tz(c) * ET.Ry() * ET.tz(b) * ET.Rz() * ET.tz(a))
        self.robot = rtb.Robot(self.ets, name="ERA-like")
        self.length = 2 * (a + b + c + L)

    # ------------------------------------------------------------------ kinematics
    def fkine(self, q: np.ndarray, base: sm.SE3) -> sm.SE3:
        """Pose of the free gripper in the world frame."""
        return base * self.robot.fkine(q)

    def jacobian(self, q: np.ndarray, base: sm.SE3) -> np.ndarray:
        """Geometric Jacobian (6 x 7) of the free gripper, expressed in the world frame."""
        J = self.robot.jacob0(q)
        R = base.R
        return np.vstack([R @ J[:3], R @ J[3:]])

    def ikine(self, T_world: sm.SE3, base: sm.SE3, q0: np.ndarray):
        """Numerical inverse kinematics (Levenberg-Marquardt, as in the notebooks)."""
        return self.robot.ikine_LM(base.inv() * T_world, q0=q0, joint_limits=False)

    # ------------------------------------------------------------------ walking
    def swap(self, q: np.ndarray, base: sm.SE3) -> Tuple[np.ndarray, sm.SE3]:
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
    def body_lengths(self) -> list:
        """Length along z of the 8 rigid bodies, from the base gripper to the free gripper."""
        a, b, c, L = self.WRIST_A, self.WRIST_B, self.WRIST_C, self.LIMB
        return [a, b, c, L, L, c, b, a]

    def link_frames(self, q: np.ndarray, base: sm.SE3) -> np.ndarray:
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

    def skeleton(self, q: np.ndarray, base: sm.SE3) -> np.ndarray:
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

    def body_points(self, q: np.ndarray, base: sm.SE3, spacing: float = 0.25,
                    skip_ends: float = 0.6) -> np.ndarray:
        """Points sampled along the arm, without the two grippers (they touch the station by design)."""
        sk = self.skeleton(q, base)
        seg = np.linalg.norm(np.diff(sk, axis=0), axis=1)
        arc = np.concatenate([[0.0], np.cumsum(seg)])
        s = np.arange(skip_ends, arc[-1] - skip_ends + 1e-9, spacing)
        return np.column_stack([np.interp(s, arc, sk[:, i]) for i in range(3)])
