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

from dataclasses import dataclass

import numpy as np


@dataclass
class ControllerParams:
    gain: float = 1.0           # lambda [1/s]
    feedforward: bool = True    # use the velocity of the reference
    damping: float = 0.0        # sigma^2 of the damped pseudo-inverse (0 = plain pseudo-inverse)
    q_dot_limit: float = 0.05   # [rad/s] max speed of each joint (None = no limit)


def orientation_error(R_des, R):
    """Axis * angle of the rotation R_des R^T (zero when the two orientations coincide)."""
    Re = R_des @ R.T
    # the skew-symmetric part of Re is axis * sin(angle)
    axis_sin = 0.5 * np.array([Re[2, 1] - Re[1, 2],
                               Re[0, 2] - Re[2, 0],
                               Re[1, 0] - Re[0, 1]])
    sin_angle = np.linalg.norm(axis_sin)
    if sin_angle < 1e-9:
        return axis_sin
    cos_angle = 0.5 * (np.trace(Re) - 1.0)
    angle = np.arctan2(sin_angle, cos_angle)
    axis = axis_sin / sin_angle
    return axis * angle


def pose_error(T_des, T):
    """6D error [position error, orientation error] between the desired pose and the current one."""
    position_error = T_des.t - T.t
    rotation_error = orientation_error(T_des.R, T.R)
    return np.concatenate([position_error, rotation_error])


class PoseController:
    def __init__(self, arm, params):
        self.arm = arm
        self.params = params

    def inverse(self, J):
        """Pseudo-inverse of J, damped if params.damping > 0."""
        sigma2 = self.params.damping
        if sigma2 > 0:
            n_rows = J.shape[0]
            return J.T @ np.linalg.inv(J @ J.T + sigma2 * np.eye(n_rows))
        return np.linalg.pinv(J)

    def clip(self, q_dot):
        """Limit the speed of every joint."""
        limit = self.params.q_dot_limit
        if limit is None:
            return q_dot
        return np.clip(q_dot, -limit, limit)

    def compute_qdot(self, q, base, T_des, v_des):
        """Joint speeds asked by the control law (before the limit), and the Jacobian."""
        J = self.arm.jacobian(q, base)
        T = self.arm.fkine(q, base)
        e = pose_error(T_des, T)
        if self.params.feedforward:
            v = self.params.gain * e + v_des
        else:
            v = self.params.gain * e
        q_dot = self.inverse(J) @ v
        return q_dot, J
