"""E3. Singularities: pseudo-inverse vs damped pseudo-inverse, stretching the arm.

The free gripper lifts 0.5 m from fixture FREE (s = -3 m), then follows a straight line along
the module, 0.5 m above it, away from the base (s = -6 m), up to s = END: past the reach of
the arm. The elbow opens until the arm is straight, a singularity (manipulability -> 0).
- Pseudo-inverse: the joint speeds asked grow like 1 / (smallest singular value of J).
- Fixed damping sigma^2: the speeds stay bounded, but only s^2 / (s^2 + sigma^2) of the
  speed is realized, also far from the singularity: a larger error everywhere.
- Ours (Controller default): damping only where the manipulability is below a threshold.
The joint speed limit is on (0.5 rad/s), as in the walk: the speeds asked are logged before it.
"""

import numpy as np
import matplotlib.pyplot as plt

from era.control.trajectory import Phase
from era.model.arm import SCALE
from era.sim.log import LoggedController
from experiments import save, stand, where

LIFT = 0.5     # [m]
END = 6.0      # [m] end of the line along the module
SPEED = 0.1    # [m/s] average speed along the line
FAR = 2.0      # [m] "far from the singularity": reference before s = FAR

# name -> parameters of the Controller. w_damp = inf: the damping lambda_max^2 is always on
STRATEGIES = {
    'pseudo-inverse': {'lambda_max': 0.0},
    'damped, σ² = 1e-4': {'lambda_max': 0.01, 'w_damp': np.inf},
    'damped, σ² = 1e-3': {'lambda_max': np.sqrt(1e-3), 'w_damp': np.inf},
    'damped, σ² = 1e-2': {'lambda_max': 0.1, 'w_damp': np.inf},
    'ours: damped only near it': {},
}


def stretch(params):
    # null space off: this experiment isolates the damping (the elbow limit would stop the real
    # arm before it is straight)
    controller = LoggedController(gain=1.0, null_gain=0.0, **params)
    env, walker = stand(controller)
    s, angle, height = where(walker)
    up = (s, angle, height + LIFT * SCALE)
    controller.follow(env, walker.arm, Phase('lift', walker.module, (s, angle, height), up))
    start = env.sim_time
    line = Phase('line', walker.module, up, (END, angle, up[2]), speed=SPEED)
    controller.follow(env, walker.arm, line)
    # where the reference is along the module, at every logged step of the line
    along = []
    for t in controller.array('t', 'line'):
        along.append(walker.module.place(line.reference(t - start))[0])
    return controller, np.array(along)


def run():
    lines = [f'== E3. Damping: line along the module from s = -3 to {END:g} m, 0.5 m above it,'
             f' base at s = -6 m (joint speed limit 0.5 rad/s)']
    lines.append(f"{'':28s}{'min manip.':>11}{'max |qd| asked':>17}{f'max err s<{FAR:g}':>14}{'max err':>11}")
    fig, axes = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    for name, params in STRATEGIES.items():
        controller, along = stretch(params)
        error = controller.array('error_mm', 'line')
        asked = controller.array('qd_asked', 'line')
        manipulability = controller.array('manipulability', 'line')
        lines.append(f'{name:28s}{manipulability.min():>11.2e}{asked.max():>12.3f}rad/s'
                     f'{error[along < FAR].max():>12.3f}mm{error.max():>9.0f}mm')
        axes[0].semilogy(along, np.maximum(error, 1e-4), lw=1.5, label=name)
        axes[1].semilogy(along, asked, lw=1.5)
        axes[2].semilogy(along, manipulability, lw=1.5)
    axes[1].axhline(0.5, color='r', lw=1, ls='--')
    axes[1].text(-2.5, 0.6, 'joint speed limit', color='r', fontsize=8)
    axes[0].set_ylabel('error [mm]')
    axes[0].set_title('Stretching the arm until it is straight')
    axes[0].legend(fontsize=8, loc='upper left')
    axes[1].set_ylabel('max |q̇| asked [rad/s]')
    axes[2].set_ylabel('manipulability')
    axes[2].set_xlabel('position of the reference along the module, s [m]')
    save(fig, 'damping')
    return lines
