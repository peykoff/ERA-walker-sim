"""
Controllers of the robots of the cat and mouse game (unicycles).

- Mouse: wanders through random goals inside the arena.
- NaiveCat: drives toward the position of the mouse, as measured now.
- SmartCat: estimates the velocity of the mouse, and drives toward the point
  where the mouse will be when the cat gets there.

All of them use the go-to-point controller of the notebooks 5 and 6:

    v = k_v d,    omega = k_h (theta* - theta)

where d is the distance from the goal and theta* the direction of the goal.
"""

from typing import Optional, Sequence, Tuple

import numpy as np


# Math helpers
def _wrap_angle(angle: float) -> float:
    """Wrap an angle to the [-pi, pi] interval."""
    return float(np.arctan2(np.sin(angle), np.cos(angle)))


# Base controller
class UnicycleController:
    """Shared logic for unicycle controllers using a simple go-to-point law."""

    def __init__(
        self,
        *,
        linear_velocity_gain: float = 0.5,  # k_v
        angular_velocity_gain: float = 1.0,  # k_h
        max_linear_velocity: float = 0.5,
        max_angular_velocity: float = 1.5,
    ) -> None:
        self._k_v = float(linear_velocity_gain)
        self._k_h = float(angular_velocity_gain)
        self._v_max = float(max_linear_velocity)
        self._w_max = float(max_angular_velocity)

    # Properties
    @property
    def max_linear_velocity(self) -> float:
        return self._v_max

    @property
    def max_angular_velocity(self) -> float:
        return self._w_max

    # Configuration set
    def set_max_velocities(self, linear: float, angular: float) -> None:
        self._v_max = float(linear)
        self._w_max = float(angular)

    def set_gains(self, k_v: float, k_h: float) -> None:
        self._k_v = float(k_v)
        self._k_h = float(k_h)

    # Core helpers
    def _clip(self, v: float, omega: float) -> Tuple[float, float]:
        """Clip controller outputs to configured limits."""
        v_c = float(np.clip(v, -self._v_max, self._v_max))
        w_c = float(np.clip(omega, -self._w_max, self._w_max))
        return v_c, w_c

    def go_to_point(self, current_state: Sequence[float], goal_xy: Sequence[float]) -> Tuple[float, float]:
        """
        Drive the unicycle toward a 2D goal using the simple proportional law
        v = k_v d, omega = k_h (theta* - theta).

        Inputs:
            current_state: pose of the unicycle (x, y, theta) [m, m, rad], in the world frame
            goal_xy:       point to reach (x*, y*) [m], in the world frame
        Returns the commands (v, omega): forward velocity [m/s] and angular velocity [rad/s].
        """
        x = float(current_state[0])
        y = float(current_state[1])
        theta = float(current_state[2])

        # Distance and direction of the goal
        delta_x = float(goal_xy[0]) - x
        delta_y = float(goal_xy[1]) - y
        distance = float(np.hypot(delta_x, delta_y))
        theta_goal = float(np.arctan2(delta_y, delta_x))

        # Heading error, wrapped in [-pi, pi]: the robot turns the shortest way
        heading_error = _wrap_angle(theta_goal - theta)

        # Proportional controllers
        v = self._k_v * distance
        omega = self._k_h * heading_error
        return self._clip(v, omega)

    def compute_control(self, state: Sequence[float], *args, **kwargs) -> Tuple[float, float]:  # pragma: no cover
        raise NotImplementedError


# Mouse
class Mouse(UnicycleController):
    """Random walk inside a square arena: the mouse goes to a random goal, then picks a new one."""

    def __init__(
        self,
        *,
        linear_velocity_gain: float = 0.6,
        angular_velocity_gain: float = 2.0,
        max_linear_velocity: float = 0.5,
        max_angular_velocity: float = 1.5,
        world_bounds: Tuple[float, float, float, float] = (-2.0, 2.0, -2.0, 2.0),  # min_x, max_x, min_y, max_y
        goal_tolerance: float = 0.15,  # meters
        seed: Optional[int] = None,  # set an integer to repeat the same random goals
    ) -> None:
        super().__init__(
            linear_velocity_gain=linear_velocity_gain,
            angular_velocity_gain=angular_velocity_gain,
            max_linear_velocity=max_linear_velocity,
            max_angular_velocity=max_angular_velocity,
        )
        self._bounds = world_bounds
        self._goal_tol = float(goal_tolerance)
        self._rng = np.random.default_rng(seed)
        self._goal: Optional[Tuple[float, float]] = None  # (x*, y*)

    def compute_control(self, state: Sequence[float], *_, **__) -> Tuple[float, float]:
        """Go to the current random goal, and pick a new one when it is reached.

        Inputs:
            state: true pose of the mouse (x, y, theta) [m, m, rad], in the world frame
        """
        x = float(state[0])
        y = float(state[1])

        # New goal at the beginning, or when the current one has been reached
        if self._goal is None or np.hypot(self._goal[0] - x, self._goal[1] - y) <= self._goal_tol:
            self._goal = self.sample_goal()

        return self.go_to_point(state, self._goal)

    def sample_goal(self) -> Tuple[float, float]:
        """Sample a random point (x, y) [m] inside the arena, in the world frame."""
        min_x, max_x, min_y, max_y = self._bounds
        x = float(self._rng.uniform(min_x, max_x))
        y = float(self._rng.uniform(min_y, max_y))
        return x, y

    def reset_goal(self) -> None:
        """Forget the current goal so a new one is sampled on the next step."""
        self._goal = None

    def sample_pose(self) -> Tuple[float, float, float]:
        """Sample a random pose (x, y, theta) [m, m, rad] inside the arena, in the world frame
        (used to make the mouse jump after a race)."""
        x, y = self.sample_goal()
        theta = float(self._rng.uniform(-np.pi, np.pi))
        return x, y, theta


# Naive cat
class NaiveCat(UnicycleController):
    """Drive toward the position of the mouse, as measured now."""

    def __init__(
        self,
        *,
        linear_velocity_gain: float = 1.0,
        angular_velocity_gain: float = 3.0,
        max_linear_velocity: float = 0.6,
        max_angular_velocity: float = 2.5,
    ) -> None:
        super().__init__(
            linear_velocity_gain=linear_velocity_gain,
            angular_velocity_gain=angular_velocity_gain,
            max_linear_velocity=max_linear_velocity,
            max_angular_velocity=max_angular_velocity,
        )

    def compute_control(self, state: Sequence[float], mouse_xy: Sequence[float], *_, **__) -> Tuple[float, float]:
        """Go to the measured position of the mouse (x, y).

        Inputs:
            state:    true pose of the cat (x, y, theta) [m, m, rad], in the world frame
            mouse_xy: measured position of the mouse p_k = (x, y) [m], in the world frame
                      (noisy in scenario 3)
        """
        return self.go_to_point(state, mouse_xy)

    def reset(self) -> None:
        """Called after each race, when the mouse jumps to a new pose: nothing to forget."""
        return


# Smart cat
class SmartCat(UnicycleController):
    """Drive toward the point where the mouse is going.

    It estimates the velocity of the mouse from two consecutive measurements of
    its position p, and drives toward the predicted position of the mouse:

        v_hat_k = alpha (p_k - p_{k-1}) / dt + (1 - alpha) v_hat_{k-1}
        p*      = p_k + v_hat_k tau,    with tau = d / v_max

    where d is the distance from the mouse and v_max the maximum velocity of
    the cat: tau is about the time the cat needs to get there.
    alpha = 1 means no filter: v_hat_k = (p_k - p_{k-1}) / dt.
    """

    def __init__(
        self,
        *,
        dt: float,  # sampling time [s]
        velocity_filter_alpha: float = 1.0,  # alpha, in (0, 1]: 1 means no filter
        max_lookahead_time: float = 3.0,  # maximum tau [s]
        # Same as the base class
        linear_velocity_gain: float = 1.0,
        angular_velocity_gain: float = 3.0,
        max_linear_velocity: float = 0.6,
        max_angular_velocity: float = 2.5,
    ) -> None:
        super().__init__(
            linear_velocity_gain=linear_velocity_gain,
            angular_velocity_gain=angular_velocity_gain,
            max_linear_velocity=max_linear_velocity,
            max_angular_velocity=max_angular_velocity,
        )
        self._dt = float(dt)
        self._alpha = float(velocity_filter_alpha)
        self._max_lookahead_time = float(max_lookahead_time)
        self._prev_mouse_xy: Optional[np.ndarray] = None  # p_{k-1}
        self.mouse_velocity = np.zeros(2)  # v_hat_k
        self.aim_point: Optional[np.ndarray] = None  # p*, where the cat is going (shown by the script)

    def estimate_mouse_velocity(self, mouse_xy: Sequence[float]) -> np.ndarray:
        """Update and return the estimated velocity of the mouse v_hat_k (2,) [m/s], in the world frame.

        Inputs:
            mouse_xy: measured position of the mouse p_k = (x, y) [m], in the world frame
                      (noisy in scenario 3)
        """
        p = np.asarray(mouse_xy, dtype=float)[:2]

        if self._prev_mouse_xy is not None:
            # Finite difference of two consecutive measurements...
            v_raw = (p - self._prev_mouse_xy) / self._dt
            # ...filtered (alpha = 1: no filter)
            self.mouse_velocity = self._alpha * v_raw + (1.0 - self._alpha) * self.mouse_velocity

        self._prev_mouse_xy = p
        return self.mouse_velocity

    def predict_mouse_position(self, state: Sequence[float], mouse_xy: Sequence[float]) -> np.ndarray:
        """Where the mouse will be when the cat gets there: p* = p_k + v_hat_k tau (2,) [m], in the world frame.

        Inputs:
            state:    true pose of the cat (x, y, theta) [m, m, rad], in the world frame
            mouse_xy: measured position of the mouse p_k = (x, y) [m], in the world frame
                      (noisy in scenario 3)
        """
        p = np.asarray(mouse_xy, dtype=float)[:2]
        distance = float(np.hypot(p[0] - state[0], p[1] - state[1]))
        tau = min(distance / self.max_linear_velocity, self._max_lookahead_time)
        return p + self.mouse_velocity * tau

    def compute_control(self, state: Sequence[float], mouse_xy: Sequence[float], *_, **__) -> Tuple[float, float]:
        """Estimate the velocity of the mouse, predict where it is going, and go there.

        Inputs:
            state:    true pose of the cat (x, y, theta) [m, m, rad], in the world frame
            mouse_xy: measured position of the mouse p_k = (x, y) [m], in the world frame
                      (noisy in scenario 3)
        """
        self.estimate_mouse_velocity(mouse_xy)
        self.aim_point = self.predict_mouse_position(state, mouse_xy)
        return self.go_to_point(state, self.aim_point)

    def reset(self) -> None:
        """Called after each race: the mouse has jumped to a new pose, so forget the past measurements."""
        self._prev_mouse_xy = None
        self.mouse_velocity = np.zeros(2)
        self.aim_point = None
