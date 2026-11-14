"""
Controller that makes the end-effector of a manipulator track a moving target.

The target moves along a known trajectory: at each time t_k we know both its
position x*(t_k) and its velocity x_dot*(t_k). The controller is the
resolved-rate motion control of the notebooks 4 and 6, with an optional
feedforward of the velocity of the target:

    q_dot_k = J^+(q_k) ( x_dot*(t_k) + lambda (x*(t_k) - k(q_k)) )

- without feedforward, only the position error is fed back (as in the notebooks);
- with feedforward, the velocity of the target is applied directly (it is the
  open-loop term nu of the notebook 6), and the feedback corrects what it
  does not anticipate.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple
import numpy as np
import roboticstoolbox as rtb


# Helpers
def damped_pseudoinverse(J: np.ndarray, pinv_damping: float) -> np.ndarray:
    """Damped pseudo-inverse of a position-only Jacobian (notebook 4).
    Computes  J^T (J J^T + sigma^2 I)^{-1} , with sigma^2 = pinv_damping.
    """
    m, _ = J.shape
    return J.T @ np.linalg.inv(J @ J.T + pinv_damping * np.eye(m))

# Controller parameters
@dataclass
class ArmTrackingParams:
    """Tunable parameters of the tracking controller."""

    gain: float = 1.5  # lambda [1/s]
    pinv_damping: float = 0.01  # sigma^2
    q_dot_limit: float = 1.5  # [rad/s]
    feedforward: bool = False  # whether to add the velocity of the target x_dot*


# Controller
class ArmTrackingController:
    """Resolved-rate motion control of the end-effector position, with optional feedforward.

    The controller has no memory: at each step it receives the current
    desired position x* and velocity x_dot* of the target, both expressed in
    the frame of the robot base, and returns the joint velocities.
    """

    def __init__(self, params: ArmTrackingParams) -> None:
        self.params = params

    def clip_qd(self, qd: np.ndarray) -> np.ndarray:
        return np.clip(qd, -self.params.q_dot_limit, self.params.q_dot_limit)

    def compute_qdot(
        self, robot: rtb.ERobot, x_des: np.ndarray, x_dot_des: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray]:
        """Return the joint velocities q_dot and the position error x* - k(q).

        Inputs:
            robot:     the Panda, with its current joint positions q = robot.q [rad]
            x_des:     desired position of the end-effector x*(t_k), i.e. the position of the
                       target (3,) [m], in the frame of the robot base
            x_dot_des: desired velocity of the end-effector x_dot*(t_k), i.e. the velocity of the
                       target (3,) [m/s], in the frame of the robot base
        """
        # IMPLEMENT THE RESOLVED-RATE MOTION CONTROL WITH (OPTIONAL) FEEDFORWARD
        # Hint: start from the resolved-rate motion control of the notebook 4,
        #       q_dot = lambda J^+ (x* - k(q)), using the damped pseudo-inverse above
        #       and the parameters in self.params.
        # Hint: x_des and x_dot_des are expressed in the frame of the robot base, as robot.jacob0(q).
        #       Compute the position of the end-effector in the same frame, with
        #       robot.fkine(q, include_base=False).t
        # Hint: the feedforward term is the velocity of the target x_dot*. Add it only if
        #       self.params.feedforward is True.
        # Hint: do not forget to limit the joint velocities with self.clip_qd().
        q_dot = np.zeros(len(robot.q))
        error = np.zeros(3)

        return q_dot, error
