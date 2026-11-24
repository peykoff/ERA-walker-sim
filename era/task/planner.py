from collections import deque
from dataclasses import dataclass

import numpy as np

from era.model.arm import EraArm, SCALE
from era.model.payload import cargo_grasp
from era.model.station import Module, grasp


@dataclass(frozen=True)
class State:
    base: int
    tip: tuple
    cargo: tuple = ()


@dataclass
class Route:
    states: tuple
    actions: tuple


def bfs(start, finished, neighbors):
    queue = deque([start])
    previous = {start: None}
    while queue:
        state = queue.popleft()
        if finished(state):
            states, actions = [state], []
            while state != start:
                state, action = previous[state]
                states.append(state)
                actions.append(action)
            return Route(tuple(reversed(states)), tuple(reversed(actions)))
        for target, action in neighbors(state):
            if target not in previous:
                previous[target] = state, action
                queue.append(target)
    return None


class Planner:
    def __init__(self, fixtures, module=None, arm=None, pads=()):
        self.fixtures, self.pads = tuple(fixtures), tuple(pads)
        self.module = Module() if module is None else module
        self.arm = EraArm() if arm is None else arm
        self.pad_sockets = tuple(
            next((i for i, f in enumerate(self.fixtures) if np.allclose(f.t, pad.t)), None)
            for pad in self.pads)
        self.steps = {}
        self.reach = {}
        base = self.arm.base
        try:
            for i, socket in enumerate(self.fixtures):
                self.arm.base = socket
                self.steps[i] = tuple(j for j, f in enumerate(self.fixtures) if j != i and self.reachable(grasp(f)))
                self.reach[i] = tuple(j for j, p in enumerate(self.pads)
                                      if self.pad_sockets[j] != i and self.reachable(cargo_grasp(p)))
        finally:
            self.arm.base = base

    def reachable(self, goal):
        base = self.arm.base
        wrist = 0.8 * SCALE
        a = base.t + wrist * base.R[:, 2]
        b = goal.t - wrist * goal.R[:, 2]
        if np.linalg.norm(a - b) > 9.6 * SCALE + 1e-9:
            return False
        for seed in (self.arm.qr, -self.arm.qr):
            q = self.arm.posture(goal, seed)
            if q is not None and self.module.clearance(self.arm.body_points(q)) > 0:
                return True
        return False

    def path(self, start, goal):
        result = bfs(start, lambda socket: socket == goal,
                     lambda socket: ((target, target) for target in self.steps[socket]))
        return list(result.states) if result is not None else None

    def route(self, start, goal):
        path = self.path(start, goal)
        return [self.fixtures[i] for i in path] if path is not None else None

    def neighbors(self, state):
        base, cargo = state.base, state.cargo
        reachable = self.reach[base]
        if None in cargo:
            held = cargo.index(None)
            for pad in reachable:
                if pad not in cargo:
                    placed = cargo[:held] + (pad,) + cargo[held + 1:]
                    yield State(base, ('pad', pad), placed), ('place', held, pad)
        else:
            for i, pad in enumerate(cargo):
                if pad in reachable:
                    picked = cargo[:i] + (None,) + cargo[i + 1:]
                    yield State(base, ('pad', pad), picked), ('pick', i)
            occupied = {self.pad_sockets[pad] for pad in cargo}
            for socket in self.steps[base]:
                if socket not in occupied:
                    yield State(socket, ('socket', base), cargo), ('step', socket)
