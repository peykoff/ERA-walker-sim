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
        # STEP 1 - IMPLEMENT THE GO-TO-POINT CONTROLLER HERE
        # Hint: it is the controller of the notebooks 5 and 6. Wrap the heading error with _wrap_angle(),
        #       and do not forget to limit the commands with self._clip().
        v = 0.1
        omega = 1.0

        return v, omega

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
        # STEP 1 - IMPLEMENT HERE THE WANTED BEHAVIOR
        # Hint: you need to check if you have a goal or you have arrived to the current one (within
        #       self._goal_tol), and pick a new one with self.sample_goal() if needed. Then go there.
        v = 0.1
        omega = 1.0
        return v, omega

    def sample_goal(self) -> Tuple[float, float]:
        """Sample a random point (x, y) [m] inside the arena, in the world frame."""
        # STEP 1 - IMPLEMENT HERE THE RANDOM GOAL SAMPLING
        # Hint: use the bounds of the arena self._bounds and the random generator self._rng
        x = 0.0
        y = 0.0
        return x, y

    def reset_goal(self) -> None:
        """Forget the current goal so a new one is sampled on the next step."""
        self._goal = None

    def sample_pose(self) -> Tuple[float, float, float]:
        """Sample a random pose (x, y, theta) [m, m, rad] inside the arena, in the world frame
        (used to make the mouse jump after a race)."""
        # STEP 1 - IMPLEMENT HERE THE RANDOM POSE SAMPLING
        # Hint: you can use self.sample_goal() to get x and y and only implement theta sampling here
        x = 0.0
        y = 0.0
        theta = 0.0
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
        # STEP 1 - IMPLEMENT HERE THE COMMAND CALCULATION
        # Hint: the go-to-point controller is already in the base class.
        v = 0.0
        omega = 0.0
        return v, omega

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
        # STEP 2 - IMPLEMENT HERE THE ESTIMATE OF THE VELOCITY OF THE MOUSE
        # Hint: use the finite difference v_hat_k = (p_k - p_{k-1}) / dt, with p_{k-1} stored in
        #       self._prev_mouse_xy (None at the first call: then keep the velocity at zero).
        #       Store the result in self.mouse_velocity, and the current position in self._prev_mouse_xy.
        # STEP 4 (OPTIONAL) - FILTER THE ESTIMATE
        # Hint: v_hat_k = alpha (p_k - p_{k-1}) / dt + (1 - alpha) v_hat_{k-1}, with alpha = self._alpha
        return self.mouse_velocity

    def predict_mouse_position(self, state: Sequence[float], mouse_xy: Sequence[float]) -> np.ndarray:
        """Where the mouse will be when the cat gets there: p* = p_k + v_hat_k tau (2,) [m], in the world frame.

        Inputs:
            state:    true pose of the cat (x, y, theta) [m, m, rad], in the world frame
            mouse_xy: measured position of the mouse p_k = (x, y) [m], in the world frame
                      (noisy in scenario 3)
        """
        # STEP 2 - IMPLEMENT HERE THE PREDICTION
        # Hint: tau = d / v_max, with d the distance between the cat and the mouse and v_max the
        #       maximum velocity of the cat (self.max_linear_velocity). Limit tau to self._max_lookahead_time.
        return np.asarray(mouse_xy, dtype=float)[:2]

    def compute_control(self, state: Sequence[float], mouse_xy: Sequence[float], *_, **__) -> Tuple[float, float]:
        """Estimate the velocity of the mouse, predict where it is going, and go there.

        Inputs:
            state:    true pose of the cat (x, y, theta) [m, m, rad], in the world frame
            mouse_xy: measured position of the mouse p_k = (x, y) [m], in the world frame
                      (noisy in scenario 3)
        """
        # STEP 2 - IMPLEMENT HERE THE COMMAND CALCULATION
        # Hint: estimate the velocity, predict the position of the mouse, store it in self.aim_point
        #       (the script shows it as a blue sphere), and go there.
        v = 0.0
        omega = 0.0
        return v, omega

    def reset(self) -> None:
        """Called after each race: the mouse has jumped to a new pose, so forget the past measurements."""
        # STEP 2 - IMPLEMENT HERE THE RESET
        # Hint: what happens to the finite difference (p_k - p_{k-1}) / dt when the mouse jumps?
        return
