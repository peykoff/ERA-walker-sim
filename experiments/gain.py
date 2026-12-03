"""E1. Gain: error and stability of the loop for different gains lambda and time steps dt.

1. Lag. The gripper lifts 0.5 m along a quintic reference (10 s, peak speed v = 9.4 cm/s).
   Feedback only, the error settles where lambda * e = speed of the reference: the largest
   lag is about v / lambda. With the feedforward it is almost zero for every gain.
2. Stability. A still reference 10 mm away: in discrete time e[k+1] = (1 - lambda dt) e[k],
   so the error goes to zero only if lambda dt < 2.
Joint speed limit off, so that only the gain matters.
"""

import numpy as np
import matplotlib.pyplot as plt

from era.control.trajectory import PEAK, Phase
from era.model.arm import SCALE
from era.sim.log import LoggedController
from experiments import row, save, stand, where

GAINS = (0.5, 1, 2, 5, 10, 20, 50)
RATIOS = (0.3, 1.5, 1.9, 2.1)    # lambda * dt
LIFT = 0.5                       # [m]
DURATION = 10.0                  # [s]
OFFSET = 10.0                    # [mm] still reference, away from the gripper
SAMPLES = 40                     # steps of the stability test


def largest_lag(gain, feedforward):
    controller = LoggedController(gain=gain, feedforward=feedforward, qd_max=np.inf)
    env, walker = stand(controller)
    s, angle, height = where(walker)
    lift = Phase('lift', walker.module, (s, angle, height), (s, angle, height + LIFT * SCALE),
                 speed=LIFT / DURATION, min_duration=DURATION)
    controller.follow(env, walker.arm, lift)
    return controller.array('error_mm').max()


def decay(ratio):
    controller = LoggedController(gain=ratio / 0.005, dt=0.005, qd_max=np.inf)
    env, walker = stand(controller)
    s, angle, height = where(walker)
    still = (s, angle, height + OFFSET / 1000 * SCALE)
    hold = Phase('hold', walker.module, still, still, min_duration=SAMPLES * controller.dt)
    controller.follow(env, walker.arm, hold)
    return controller.array('error_mm')


def run():
    lines = []
    speed = PEAK * LIFT / DURATION
    lines.append(f'== E1. Gain: largest error during a lift of {LIFT} m in {DURATION:g} s [mm]'
                 f' (peak speed {100 * speed:.1f} cm/s, dt = 5 ms, no speed limit)')
    predicted, feedback, both = [], [], []
    for gain in GAINS:
        predicted.append(1000 * speed / gain)
        feedback.append(largest_lag(gain, False))
        both.append(largest_lag(gain, True))
    lines.append('lambda [1/s]            ' + row(GAINS, '>9g'))
    lines.append('predicted v/lambda      ' + row(predicted, '>9.2f'))
    lines.append('feedback only           ' + row(feedback, '>9.2f'))
    lines.append('feedback + feedforward  ' + row(both, '>9.3f'))

    lines.append(f'\nstability: still reference {OFFSET:g} mm away, error after {SAMPLES} steps'
                 f' (predicted {OFFSET:g} * |1 - lambda dt|^k)')
    errors = []
    for ratio in RATIOS:
        error = decay(ratio)
        errors.append(error)
        expected = OFFSET * abs(1 - ratio) ** len(error)
        lines.append(f'  lambda dt = {ratio:3.1f} (lambda = {ratio / 0.005:5.0f}):'
                     f'  measured {error[-1]:10.4g} mm   predicted {expected:10.4g} mm')

    fig, (left, right) = plt.subplots(1, 2, figsize=(11, 4))
    lam = np.geomspace(GAINS[0], GAINS[-1], 100)
    left.loglog(GAINS, feedback, 'o-', label='feedback only')
    left.loglog(GAINS, np.maximum(both, 1e-4), 's-', label='feedback + feedforward')
    left.loglog(lam, 1000 * speed / lam, 'k--', lw=1, label='predicted v/λ')
    left.set_xlabel('gain λ [1/s]')
    left.set_ylabel('largest error during the lift [mm]')
    left.set_title('Lag behind a moving reference')
    left.legend()
    for ratio, error in zip(RATIOS, errors):
        k = np.arange(1, len(error) + 1)
        dots = right.semilogy(k, error, 'o', ms=3, label=f'λ·dt = {ratio}')[0]
        right.semilogy(k, OFFSET * abs(1 - ratio) ** k, color=dots.get_color(), lw=1)
    right.set_xlabel('step k (dt = 5 ms)')
    right.set_ylabel('error [mm]')
    right.set_title('Still reference: dots = simulation, lines = 10·|1 − λ·dt|^k', fontsize=10)
    right.legend()
    save(fig, 'gain')
    return lines
