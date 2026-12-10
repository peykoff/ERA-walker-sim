"""E2. Noise on the joints: open loop vs closed loop.

The joints do not move exactly as commanded (notebook 6_RobotControl): q = q + qd dt + w,
w ~ N(0, SIGMA^2) on every joint at every step. The free gripper moves 3 m along the module
while rising 0.5 m (about 30 s).
- Open loop (lambda = 0, feedforward only): the plan is applied without looking at the error,
  the noise adds up like a random walk: error about SIGMA ||J|| sqrt(k) after k steps.
- Closed loop (lambda = 1): the feedback takes the noise away at every step, the error stays
  about SIGMA ||J|| / sqrt(lambda dt (2 - lambda dt)).
||J|| is the Frobenius norm of the position rows of the Jacobian, in real meters.
"""

import numpy as np
import matplotlib.pyplot as plt

from era.control.trajectory import Phase
from era.model.arm import SCALE
from era.sim.log import LoggedController
from experiments import row, save, stand, where

SIGMA = 1e-4      # [rad] noise on every joint at every step (dt = 5 ms)
SEEDS = 5
ALONG = 3.0       # [m]
RISE = 0.5        # [m]
SPEED = 0.1       # [m/s]


def noisy_move(gain, seed):
    controller = LoggedController(gain=gain)
    env, walker = stand(controller, noise=SIGMA, seed=seed)
    arm = walker.arm
    jacobian_norm = np.linalg.norm(arm.jacob0(arm.q)[:3]) / SCALE
    s, angle, height = where(walker)
    move = Phase('move', walker.module, (s, angle, height), (s + ALONG, angle, height + RISE * SCALE),
                 speed=SPEED)
    controller.follow(env, arm, move)
    return controller, jacobian_norm


def run():
    lines = [f'== E2. Noise on the joints, std {SIGMA:g} rad every 5 ms; the gripper moves {ALONG:g} m'
             f' along the module and {RISE:g} m up, {SEEDS} runs each']
    fig, ax = plt.subplots(figsize=(10, 4))
    for name, gain in (('open loop (λ = 0)', 0.0), ('closed loop (λ = 1)', 1.0)):
        finals, rms, curves = [], [], []
        for seed in range(SEEDS):
            controller, jacobian_norm = noisy_move(gain, seed)
            error = controller.array('error_mm')
            finals.append(error[-1])
            rms.append(np.sqrt(np.mean(error ** 2)))
            curves.append(error)
        steps = len(curves[0])
        if gain == 0:
            predicted = f'final ~ {1000 * SIGMA * jacobian_norm * np.sqrt(steps):.1f} mm'
        else:
            ratio = gain * controller.dt
            predicted = f'RMS ~ {1000 * SIGMA * jacobian_norm / np.sqrt(ratio * (2 - ratio)):.1f} mm'
        lines.append(f'{name:22s} RMS {np.mean(rms):7.2f} mm   final error of each run:'
                     + row(finals, '>7.1f') + f' mm   (predicted {predicted}, ||J|| = {jacobian_norm:.1f} m)')
        t = controller.array('t') - controller.array('t')[0]
        stack = np.array(curves)
        mean, spread = stack.mean(axis=0), stack.std(axis=0)
        band = ax.plot(t, mean, lw=1.5, label=name)[0]
        ax.fill_between(t, mean - spread, mean + spread, color=band.get_color(), alpha=0.25, lw=0)
    ax.set_xlabel('time [s]')
    ax.set_ylabel('distance from the reference [mm]')
    ax.set_title(f'Noisy joints (σ = {SIGMA:g} rad per step): mean ± std of {SEEDS} runs')
    ax.legend(loc='upper left')
    save(fig, 'noise')
    return lines
