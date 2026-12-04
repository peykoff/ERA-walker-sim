import numpy as np
import roboticstoolbox as rtb

from era.model.arm import SCALE
from era.control.monitor import manipulability
from era.control.trajectory import PEAK, smooth, smooth_rate


class Controller:
    """Resolved-rate control of the free gripper, online in Swift.

    Parameters:
        gain         lambda, how fast the error goes to zero [1/s]
        dt           time of one control step [s]
        feedforward  add the speed of the reference (x_dot*) to the feedback
        qd_max       joint speed limit [rad/s]: all joints are slowed by the same factor
        w_damp       manipulability below which the damping starts
        lambda_max   damping at manipulability 0
        null_gain    how fast the null space moves the joints away from their limits [1/s]
        limit_buffer distance from a limit where that starts [rad]
    """
    # The control loops (env.step) are inside the controller, not in the script as in the course.

    def __init__(self, gain=0.5, dt=0.005, feedforward=True, qd_max=0.5, w_damp=0.04, lambda_max=0.05,
                 null_gain=1.0, limit_buffer=np.radians(30)):
        self.gain = gain                # how fast the error goes to zero (1/s)
        self.dt = dt                    # time of one control step (s)
        self.feedforward = feedforward  # also use the speed of the reference
        self.qd_max = qd_max            # joint speed limit (rad/s)
        self.w_damp = w_damp            # damped least squares: below this manipulability the damping starts,
        self.lambda_max = lambda_max    # and this is the damping at manipulability 0
        self.null_gain = null_gain      # null space: joints away from their limits (1/s)
        self.limit_buffer = limit_buffer
        self.monitor = None

    def dls(self, J, v):
        """Joint speeds for the gripper speed v, with the damped least squares inverse of J."""
        damping = 0.0
        # region AI-generated, outside the course: damping only near a singularity, from the manipulability
        w = manipulability(J)
        if w < self.w_damp:                         # near a singularity: damp, the speeds stay small
            damping = self.lambda_max**2 * (1 - (w / self.w_damp)**2)
        # endregion
        return J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), v)

    def limit_speed(self, qd):
        """Slow down all the joints by the same factor if one is faster than qd_max (same direction)."""
        fastest = np.max(np.abs(qd))
        if fastest > self.qd_max:
            qd = qd * (self.qd_max / fastest)
        return qd

    def away_from_limits(self, arm):
        """Preferred joint speeds qd0: zero in the middle of the range, growing (null_gain per
        rad) when a joint is closer than limit_buffer to one of its limits, pointing away from it."""
        qd0 = np.zeros(arm.n)
        for i in range(arm.n):
            to_low = arm.q[i] - arm.qlim[0, i]
            to_high = arm.qlim[1, i] - arm.q[i]
            if to_low < self.limit_buffer:
                qd0[i] = qd0[i] + self.null_gain * (self.limit_buffer - to_low)
            if to_high < self.limit_buffer:
                qd0[i] = qd0[i] - self.null_gain * (self.limit_buffer - to_high)
        return qd0

    def null_space(self, J, qd0):
        """The part of qd0 that does not move the gripper: (I - J+ J) qd0 (use of the redundancy,
        7 joints for a 6D task)."""
        return (np.eye(J.shape[1]) - np.linalg.pinv(J) @ J) @ qd0

    def joint_speeds(self, arm, v):
        """Joint speeds (rad/s) for the gripper speed v, plus the null space motion away from the
        joint limits."""
        J = arm.jacobe(arm.q)
        qd = self.dls(J, v)
        if self.null_gain > 0:
            qd = qd + self.null_space(J, self.away_from_limits(arm))
        return self.limit_speed(qd)

    def move_to(self, env, arm, goal, threshold=0.001, max_time=30.0, observe=None):
        """Go to a fixed goal. True if it arrived, False if max_time ran out."""
        # region AI-generated, outside the course: safety monitor
        if self.monitor is not None:
            self.monitor.begin('latch')
        # endregion
        t = 0.0
        while t < max_time:
            pose = arm.fkine(arm.q)
            v, arrived = rtb.p_servo(pose, goal, gain=self.gain, threshold=threshold)
            # region AI-generated, outside the course: safety monitor
            if self.monitor is not None:
                self.monitor.track(1000 * np.linalg.norm(goal.t - pose.t) / SCALE)
            # endregion
            if arrived:
                arm.qd = np.zeros(arm.n)    # stop the joints on the goal
                return True
            arm.qd = self.joint_speeds(arm, v)
            env.step(self.dt)
            if observe is not None and observe() is False:
                break
            t = t + self.dt
        arm.qd = np.zeros(arm.n)
        return False

    def follow(self, env, arm, phase, observe=None):
        """Track the moving reference of a phase: v = v_ref + gain * error. Returns the max lag (m)."""
        # region AI-generated, outside the course: safety monitor
        if self.monitor is not None:
            self.monitor.begin(phase.name)
        # endregion
        t = 0.0
        worst = 0.0
        while t < phase.duration:
            T_ref = phase.reference(t)
            Te = arm.fkine(arm.q)
            lag = np.linalg.norm(T_ref.t - Te.t) / SCALE
            # region AI-generated, outside the course: safety monitor
            if self.monitor is not None:
                self.monitor.track(1000 * lag)
            # endregion

            # Feedback: gain * error, in the frame of the gripper
            v, _ = rtb.p_servo(Te, T_ref, gain=self.gain)

            if self.feedforward:
                # Speed of the reference (how much it moves in dt, / dt), turned into the gripper frame
                v_ref, _ = rtb.p_servo(T_ref, phase.reference(t + self.dt), gain=1.0 / self.dt)
                R = Te.R.T @ T_ref.R
                v = v + np.concatenate([R @ v_ref[0:3], R @ v_ref[3:6]])

            arm.qd = self.joint_speeds(arm, v)
            env.step(self.dt)
            if observe is not None and observe() is False:
                arm.qd = np.zeros(arm.n)
                return None
            t = t + self.dt
            worst = max(worst, lag)
        return worst

    # region AI-generated, outside the course: transfer in joint space with a quintic profile
    def follow_joints(self, env, arm, goal, observe):
        """Move the joints from arm.q to `goal` along a quintic profile (transfer phase).

        Reference q*(u) = q0 + smooth(u) (goal - q0), plus a proportional correction
        gain * (q* - q). The duration is set so that the fastest joint peaks at qd_max.
        Returns False if observe() stops the motion (contact), True otherwise.
        """
        start = arm.q.copy()
        delta = goal - start
        duration = max(3.0, PEAK * np.max(np.abs(delta)) / self.qd_max)
        steps = int(np.ceil(duration / self.dt))
        if self.monitor is not None:
            self.monitor.begin('transfer')
        for k in range(steps):
            u = k / steps
            reference = start + smooth(u) * delta
            speed = smooth_rate(u) / (steps * self.dt)
            error = reference - arm.q
            if self.monitor is not None:
                self.monitor.track(np.degrees(np.max(np.abs(error))))
            arm.qd = self.limit_speed(speed * delta + self.gain * error)
            env.step(self.dt)
            if observe is not None and observe() is False:
                arm.qd = np.zeros(arm.n)
                return False
        return True
    # endregion
