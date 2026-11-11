"""
Closed-loop resolved-rate control of the pose (position + orientation) of the free gripper.

    q_dot = clip( J# ( ff * v* + lambda * e ) )

- e = [position error, orientation error]. The orientation error is the rotation that brings
  the current orientation onto the desired one, written as axis * angle (in the world frame).
  Latching needs the right orientation, so the task is 6D and J is the full 6 x 7 Jacobian.
- v* is the velocity of the reference (feedforward), ff = 1 or 0.
- J# is the pseudo-inverse, or the damped one J^T (J J^T + sigma^2 I)^-1 near singularities.
- clip() limits the speed of every joint.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np
import spatialmath as sm

from .arm import EraArm


@dataclass
class ControllerParams:
    gain: float = 1.0                    # lambda [1/s]
    feedforward: bool = True             # use the velocity of the reference
    damping: float = 0.0                 # sigma^2 of the damped pseudo-inverse (0 = plain)
    q_dot_limit: Optional[float] = 0.05  # [rad/s] max speed of each joint (None = no limit)


def orientation_error(R_des: np.ndarray, R: np.ndarray) -> np.ndarray:
    """Axis * angle of the rotation R_des R^T (zero when the orientations coincide)."""
    Re = R_des @ R.T
    v = 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])  # axis * sin(angle)
    s = np.linalg.norm(v)
    if s < 1e-9:
        return v
    return v / s * np.arctan2(s, 0.5 * (np.trace(Re) - 1.0))


def pose_error(T_des: sm.SE3, T: sm.SE3) -> np.ndarray:
    return np.concatenate([T_des.t - T.t, orientation_error(T_des.R, T.R)])


class PoseController:
    def __init__(self, arm: EraArm, params: ControllerParams) -> None:
        self.arm = arm
        self.params = params

    def inverse(self, J: np.ndarray) -> np.ndarray:
        sigma2 = self.params.damping
        if sigma2 > 0:
            return J.T @ np.linalg.inv(J @ J.T + sigma2 * np.eye(J.shape[0]))
        return np.linalg.pinv(J)

    def clip(self, q_dot: np.ndarray) -> np.ndarray:
        limit = self.params.q_dot_limit
        return q_dot if limit is None else np.clip(q_dot, -limit, limit)

    def compute_qdot(self, q: np.ndarray, base: sm.SE3, T_des: sm.SE3, v_des: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        """Joint speeds asked by the control law (before the limit), and the Jacobian."""
        p = self.params
        J = self.arm.jacobian(q, base)
        v = p.gain * pose_error(T_des, self.arm.fkine(q, base)) + (v_des if p.feedforward else 0.0)
        return self.inverse(J) @ v, J
