import numpy as np
import roboticstoolbox as rtb

from era_arm import SCALE
from trajectory import smooth


class Controller:
    """Resolved-rate control of the free gripper, online in Swift."""

    def __init__(self, gain=0.5, dt=0.005, feedforward=True, qd_max=0.5, w_damp=0.04, lambda_max=0.05):
        self.gain = gain                # how fast the error goes to zero (1/s)
        self.dt = dt                    # time of one control step (s)
        self.feedforward = feedforward  # also use the speed of the reference
        self.qd_max = qd_max            # joint speed limit (rad/s)
        self.w_damp = w_damp            # damped least squares: below this manipulability the damping starts,
        self.lambda_max = lambda_max    # and this is the damping at manipulability 0

    def dls(self, J, v):
        """Joint speeds for the gripper speed v, with the damped least squares inverse of J."""
        w = np.sqrt(abs(np.linalg.det(J @ J.T)))    # manipulability
        damping = 0.0
        if w < self.w_damp:                         # near a singularity: damp, the speeds stay small
            damping = self.lambda_max**2 * (1 - (w / self.w_damp)**2)
        return J.T @ np.linalg.solve(J @ J.T + damping * np.eye(6), v)

    def limit_speed(self, qd):
        """Slow down all the joints by the same factor if one is faster than qd_max (same direction)."""
        fastest = np.max(np.abs(qd))
        if fastest > self.qd_max:
            qd = qd * (self.qd_max / fastest)
        return qd

    def joint_speeds(self, arm, v):
        """Joint speeds (rad/s) for the gripper speed v."""
        return self.limit_speed(self.dls(arm.jacobe(arm.q), v))

    def move_to(self, env, arm, goal, threshold=0.001, max_time=30.0, observe=None):
        """Go to a fixed goal. True if it arrived, False if max_time ran out."""
        t = 0.0
        while t < max_time:
            v, arrived = rtb.p_servo(arm.fkine(arm.q), goal, gain=self.gain, threshold=threshold)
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
        t = 0.0
        worst = 0.0
        while t < phase.duration:
            T_ref = phase.reference(t)
            Te = arm.fkine(arm.q)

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
            worst = max(worst, np.linalg.norm(T_ref.t - Te.t) / SCALE)
        return worst

    def follow_joints(self, env, arm, goal, observe):
        start = arm.q.copy()
        delta = goal - start
        duration = max(3.0, 1.875 * np.max(np.abs(delta)) / self.qd_max)
        steps = int(np.ceil(duration / self.dt))
        for k in range(steps):
            u = k / steps
            reference = start + smooth(u) * delta
            speed = 30 * u**2 * (1 - u)**2 / (steps * self.dt)
            arm.qd = self.limit_speed(speed * delta + self.gain * (reference - arm.q))
            env.step(self.dt)
            if observe() is False:
                arm.qd = np.zeros(arm.n)
                return False
        return True
