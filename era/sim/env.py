"""Environment that replaces Swift in the experiments.

Same interface used by the code (add, step(dt), sim_time, close): step(dt) moves every robot
by q = q + qd * dt, as Swift does, without opening a window, so that many runs are fast.
With `noise` > 0 the joints do not move exactly as commanded (notebook 6_RobotControl):
q = q + qd * dt + w, with w ~ N(0, noise^2) rad on every joint at every step.
"""

import numpy as np
import roboticstoolbox as rtb


class Env:
    def __init__(self, noise=0.0, seed=0):
        self.robots = []
        self.sim_time = 0.0
        self.noise = noise
        self.rng = np.random.default_rng(seed)

    def add(self, item):
        """Robots are moved at every step; anything else (shapes, labels) is only drawn by Swift."""
        if isinstance(item, rtb.Robot):
            self.robots.append(item)

    def step(self, dt):
        for robot in self.robots:
            q = robot.q + robot.qd * dt
            if self.noise > 0:
                q = q + self.rng.normal(0.0, self.noise, robot.n)
            robot.q = q
        self.sim_time = self.sim_time + dt

    def close(self):
        pass
