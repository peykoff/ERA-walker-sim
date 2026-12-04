# region AI-generated, outside the course: safety monitor (manipulability, clearance, joint margins, error of each phase)

from dataclasses import dataclass

import numpy as np

from era.model.arm import SCALE


def manipulability(J):
    """Yoshikawa manipulability sqrt(det(J J^T)): 0 at a singularity."""
    return float(np.sqrt(abs(np.linalg.det(J @ J.T))))


@dataclass
class PhaseError:
    """Error of the free gripper during one phase: at its start, at its end and the largest."""
    name: str
    initial: float
    final: float
    peak: float


class SafetyMonitor:
    """Checked at every control step: distance of the arm from the module, manipulability,
    margin from the joint limits; and the error of every phase (lift, transfer, approach, latch)."""

    def __init__(self, arm):
        self.min_joint_margin = np.inf
        self.min_manipulability = np.inf
        self.min_hull_gap = np.inf
        self.samples = 0
        self.recoveries = 0    # higher waypoints taken when no transfer posture was clear
        self.phase = None
        self.current = None
        self.errors = []

    def begin(self, phase):
        self.phase = phase
        self.current = None

    def track(self, error):
        if self.current is None:
            self.current = PhaseError(self.phase, error, error, error)
            self.errors.append(self.current)
        self.current.final = error
        self.current.peak = max(self.current.peak, error)

    def sample(self, arm, hull_gap):
        self.samples = self.samples + 1
        self.min_hull_gap = min(self.min_hull_gap, hull_gap)
        self.min_manipulability = min(self.min_manipulability, manipulability(arm.jacobe(arm.q)))
        to_low = np.min(arm.q - arm.qlim[0])
        to_high = np.min(arm.qlim[1] - arm.q)
        self.min_joint_margin = min(self.min_joint_margin, to_low, to_high)

    def latch_errors(self):
        """Position error at the end of every latch [mm]."""
        finals = []
        for error in self.errors:
            if error.name == 'latch':
                finals.append(error.final)
        return finals

    def summary(self):
        text = (f'Min hull gap {1000 * self.min_hull_gap / SCALE:.1f} mm'
                f' | min manipulability {self.min_manipulability:.2e}'
                f' | joint margin {np.degrees(self.min_joint_margin):.2f} deg'
                f' | {self.recoveries} higher waypoints | {self.samples} samples')
        latches = self.latch_errors()
        if latches:
            text = text + f' | max latch error {max(latches):.3f} mm'
        return text

# endregion
