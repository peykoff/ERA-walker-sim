"""Experiments: comparisons of two strategies, see experiments/README.md.

What they share: the arm standing on the module, in the environment without Swift.
"""

from pathlib import Path

import matplotlib

matplotlib.use('Agg')
import matplotlib.pyplot as plt

from era.control.controller import Controller
from era.model.arm import EraArm
from era.model.station import Module, grasp
from era.sim.env import Env
from era.task.walker import Walker

RESULTS = Path(__file__).resolve().parent.parent / 'results'
# fixtures on top of the module (angle 0): base at s = -6 m, free gripper at s = -3 m
BASE_S, FREE_S = -6.0, -3.0


def stand(controller, noise=0.0, seed=0):
    """Environment and walker: base on fixture BASE_S, free gripper latched on fixture FREE_S."""
    env = Env(noise, seed)
    module = Module()
    base = module.fixture(BASE_S, 0.0)
    free = module.fixture(FREE_S, 0.0)
    walker = Walker(env, EraArm(), module, controller)
    if not walker.stand_on(base, free):
        raise RuntimeError('the arm cannot stand on the start fixtures')
    env.add(walker.arm)
    # the inverse kinematics leaves the gripper a few mm off the fixture: latch it exactly first,
    # with a plain controller (not logged), so that every experiment starts with no error
    noise, env.noise = env.noise, 0.0
    Controller(gain=5.0).move_to(env, walker.arm, grasp(free), threshold=1e-9, max_time=5.0)
    env.noise = noise
    return env, walker


def where(walker):
    """(s, angle, height) of the free gripper on the module, as a Phase wants it."""
    return walker.surface_pose(walker.arm.fkine(walker.arm.q))


def row(values, spec):
    """Numbers one after the other, for the tables: row([1, 2], '>5.1f') -> '  1.0  2.0'."""
    text = ''
    for value in values:
        text = text + format(value, spec)
    return text


def save(fig, name):
    """Save a figure in results/<name>/<name>.png."""
    folder = RESULTS / name
    folder.mkdir(parents=True, exist_ok=True)
    fig.savefig(folder / f'{name}.png', dpi=150, bbox_inches='tight')
    plt.close(fig)
