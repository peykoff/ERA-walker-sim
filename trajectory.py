import numpy as np

from era_arm import SCALE


def smooth(tau):
    """Quintic time scaling from 0 to 1: zero speed and acceleration at both ends."""
    return 10 * tau**3 - 15 * tau**4 + 6 * tau**5


class Phase:
    """A reference moving from `start` to `end`, both (s, angle_deg, height) on the module."""

    def __init__(self, name, module, start, end, speed=0.5, min_duration=3.0):
        self.name = name
        self.module = module
        self.start = start
        self.end = end
        self.duration = max(min_duration, self.length() / speed)    # speed in real m/s

    def pose(self, u):
        """Pose at u (0 = start, 1 = end): s, angle and height change together."""
        values = []
        for k in range(3):
            values.append(self.start[k] + u * (self.end[k] - self.start[k]))
        return self.module.gripper_pose(values[0], values[1], values[2])

    def length(self):
        """Length of the path in real meters (sum of 20 short pieces)."""
        total = 0.0
        for k in range(20):
            total = total + np.linalg.norm(self.pose((k + 1) / 20).t - self.pose(k / 20).t)
        return total / SCALE

    def reference(self, t):
        """Pose of the reference at time t."""
        tau = min(max(t / self.duration, 0.0), 1.0)
        return self.pose(smooth(tau))
