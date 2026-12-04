"""E2. Feedforward: lag during the motion and error at the latch, with and without it.

One step of the walk with the gain of the missions (lambda = 1): the free gripper goes from
fixture FREE to fixture TARGET (lift, transfer in joint space, approach, latch).
Feedback only, the gripper is always behind the moving reference of the lift and of the
approach, and the latch (move_to, 1 mm) has to make up for it at the end. With the
feedforward the feedback only corrects what is left.
"""

import numpy as np
import matplotlib.pyplot as plt

from era.model.station import grasp
from era.sim.log import LoggedController
from experiments import save, stand

TARGET = (0.0, 0.0)    # fixture at s = 0 m, on top
GAIN = 1.0


def one_step(feedforward):
    controller = LoggedController(gain=GAIN, feedforward=feedforward)
    env, walker = stand(controller)
    start = env.sim_time
    latched = walker.reach(grasp(walker.module.fixture(*TARGET)))
    return controller, latched, env.sim_time - start, walker.errors


def run():
    lines = [f'== E2. Feedforward: one step (s = -3 m -> 0 m), lambda = {GAIN:g} 1/s, dt = 5 ms']
    lines.append(f"{'':24s}{'lag lift':>11}{'lag approach':>15}{'latch time':>12}{'at latch':>11}{'step time':>11}")
    runs = {}
    for name, feedforward in (('feedback only', False), ('feedback + feedforward', True)):
        controller, latched, duration, errors = one_step(feedforward)
        runs[name] = controller
        latch_time = len(controller.array('t', 'latch')) * controller.dt
        at_latch = 'failed'
        if latched:
            at_latch = f'{1000 * errors[-1]:.3f}mm'    # walker.errors are in real meters
        lines.append(f"{name:24s}{controller.array('error_mm', 'lift').max():>9.2f}mm"
                     f"{controller.array('error_mm', 'approach').max():>13.2f}mm"
                     f"{latch_time:>11.2f}s{at_latch:>11}{duration:>10.1f}s")

    fig, ax = plt.subplots(figsize=(11, 3.8))
    for name, controller in runs.items():
        ax.semilogy(controller.array('t'), np.maximum(controller.array('error_mm'), 1e-6), '.', ms=2, label=name)
    phases = runs['feedback only']
    for phase in ('lift', 'approach', 'latch'):
        t = phases.array('t', phase)
        ax.axvspan(t[0], t[-1], color='0.93', lw=0, zorder=0)
        ax.text(t.mean(), 3e2, phase, ha='center', fontsize=9, color='0.4')
    ax.set_ylim(1e-6, 1e3)
    ax.set_xlabel('time [s] (the transfer, in joint space, is the gap between lift and approach)')
    ax.set_ylabel('distance from the reference [mm]')
    ax.set_title(f'One step with λ = {GAIN:g}: the feedforward removes the lag of the moving references')
    ax.legend(loc='lower right', markerscale=6)
    save(fig, 'feedforward')
    return lines
