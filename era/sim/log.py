"""Log of a run: the Controller, plus a time series saved at every control step.

LoggedController behaves exactly as Controller; in the Cartesian phases (follow, move_to) it
also writes, after every step: time, name of the phase, distance of the gripper from its
reference (real mm), largest joint speed asked before the speed limit, manipulability.
"""

# region AI-generated, outside the course: log of the runs for the experiments

import numpy as np

from era.control.controller import Controller
from era.control.monitor import manipulability
from era.model.arm import SCALE

FIELDS = ('t', 'phase', 'error_mm', 'qd_asked', 'manipulability')


class LoggedController(Controller):
    def __init__(self, **params):
        super().__init__(**params)
        self.log = {}
        for field in FIELDS:
            self.log[field] = []
        self.qd_asked = 0.0
        self.manipulability = 0.0

    def dls(self, J, v):
        qd = super().dls(J, v)
        self.qd_asked = float(np.max(np.abs(qd)))
        self.manipulability = manipulability(J)
        return qd

    def logged(self, env, arm, name, reference, observe):
        """An observe() that also writes one row; reference(t) is the pose the gripper should
        have t seconds after the start of the phase."""
        start = env.sim_time

        def observe_and_log():
            self.log['t'].append(env.sim_time)
            self.log['phase'].append(name)
            target = reference(env.sim_time - start).t
            self.log['error_mm'].append(1000 * np.linalg.norm(target - arm.fkine(arm.q).t) / SCALE)
            self.log['qd_asked'].append(self.qd_asked)
            self.log['manipulability'].append(self.manipulability)
            if observe is not None:
                return observe()
            return True

        return observe_and_log

    def follow(self, env, arm, phase, observe=None):
        return super().follow(env, arm, phase, self.logged(env, arm, phase.name, phase.reference, observe))

    def move_to(self, env, arm, goal, threshold=0.001, max_time=30.0, observe=None):
        def still(t):
            return goal

        return super().move_to(env, arm, goal, threshold, max_time, self.logged(env, arm, 'latch', still, observe))

    def array(self, field, phase=None):
        """One field of the log as an array, only the rows of `phase` if given."""
        values = []
        for value, name in zip(self.log[field], self.log['phase']):
            if phase is None or name == phase:
                values.append(value)
        return np.array(values)

# endregion
