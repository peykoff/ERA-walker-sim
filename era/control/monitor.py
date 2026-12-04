from dataclasses import dataclass

import numpy as np

from era.model.arm import SCALE


def manipulability(J):
    return float(np.sqrt(abs(np.linalg.det(J @ J.T))))


@dataclass
class PhaseError:
    name: str
    initial: float
    final: float
    peak: float


class SafetyMonitor:
    def __init__(self, arm):
        self.limits = [(link.jindex, *link.qlim) for link in arm.links
                       if link.isjoint and link.qlim is not None and np.isfinite(link.qlim).any()]
        self.min_joint_margin = np.inf if self.limits else None
        self.min_manipulability = np.inf
        self.min_hull_gap = np.inf
        self.samples = 0
        self.recoveries = 0    # higher waypoints taken when no transfer posture was clear
        self.phase, self.current = None, None
        self.errors = []

    def begin(self, phase):
        self.phase, self.current = phase, None

    def track(self, error):
        if self.current is None:
            self.current = PhaseError(self.phase, error, error, error)
            self.errors.append(self.current)
        self.current.final = error
        self.current.peak = max(self.current.peak, error)

    def sample(self, arm, hull_gap):
        self.samples += 1
        self.min_hull_gap = min(self.min_hull_gap, hull_gap)
        self.min_manipulability = min(self.min_manipulability, manipulability(arm.jacobe(arm.q)))
        if self.limits:
            margin = min(min(arm.q[j] - low, high - arm.q[j]) for j, low, high in self.limits)
            self.min_joint_margin = min(self.min_joint_margin, margin)

    def summary(self):
        margin = 'n/a' if self.min_joint_margin is None else f'{np.degrees(self.min_joint_margin):.2f} deg'
        text = (f'Min hull gap {1000 * self.min_hull_gap / SCALE:.1f} mm'
                f' | min manipulability {self.min_manipulability:.2e}'
                f' | joint margin {margin} | {self.recoveries} higher waypoints | {self.samples} samples')
        latches = [error for error in self.errors if error.name == 'latch']
        if latches:
            first = max(error.initial for error in latches)
            last = max(error.final for error in latches)
            text += f' | max latch position error {first:.3f} -> {last:.3f} mm'
        return text
