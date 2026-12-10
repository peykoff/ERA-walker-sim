from collections import deque
from dataclasses import dataclass

import numpy as np

from era.model.arm import EraArm
from era.model.payload import cargo_grasp
from era.model.station import grasp


HELD = 'held'    # where the box is while the free gripper holds it


@dataclass(frozen=True)
class State:
    base: int
    tip: tuple
    box: object = None    # the pad of the cargo box, HELD, or None if there is no box (a walk)


@dataclass
class Route:
    states: tuple
    actions: tuple


def bfs(start, finished, neighbors):
    """Breadth-first search from `start` to the first state where finished(state) is True.
    neighbors(state) gives (next state, action) pairs. Returns the Route, or None."""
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
    """Graph of the fixtures (sockets) and of the cargo pads: what the arm reaches from where.

    steps[i]: the sockets the free gripper reaches, standing on socket i, without touching the
    module; reach[i]: the pads it reaches from socket i. Both with inverse kinematics.
    """

    def __init__(self, fixtures, module, pads=()):
        self.fixtures = tuple(fixtures)
        self.pads = tuple(pads)
        self.module = module
        self.arm = EraArm()
        # the socket a pad is on, if any (a box there blocks that socket)
        self.pad_sockets = []
        for pad in self.pads:
            on = None
            for i in range(len(self.fixtures)):
                if np.allclose(self.fixtures[i].t, pad.t):
                    on = i
            self.pad_sockets.append(on)
        self.steps = {}
        self.reach = {}
        for i in range(len(self.fixtures)):
            self.arm.base = self.fixtures[i]
            targets = []
            for j in range(len(self.fixtures)):
                if j != i and self.reachable(grasp(self.fixtures[j])):
                    targets.append(j)
            self.steps[i] = tuple(targets)
            pads = []
            for j in range(len(self.pads)):
                if self.pad_sockets[j] != i and self.reachable(cargo_grasp(self.pads[j])):
                    pads.append(j)
            self.reach[i] = tuple(pads)

    def reachable(self, goal):
        """True if the free gripper reaches `goal` from the current base without touching the
        module. First a quick test: the two yaw joints (a wrist from each gripper face) must be
        closer than the span of the arm."""
        base = self.arm.base
        a = base.t + self.arm.wrist * base.R[:, 2]
        b = goal.t - self.arm.wrist * goal.R[:, 2]
        if np.linalg.norm(a - b) > self.arm.span + 1e-9:
            return False
        for seed in self.arm.seeds():
            q = self.arm.posture(goal, seed)
            if q is not None and self.module.arm_clearance(self.arm, q) > 0:
                return True
        return False

    def path(self, start, goal):
        """Sockets of the shortest walk from socket start to socket goal, or None."""
        def arrived(socket):
            return socket == goal

        def next_sockets(socket):
            moves = []
            for target in self.steps[socket]:
                moves.append((target, target))
            return moves

        result = bfs(start, arrived, next_sockets)
        if result is None:
            return None
        return list(result.states)

    def neighbors(self, state):
        """(next state, action) pairs from `state`: place the held box on a reachable pad, or
        pick the box if its pad is reachable, or step to a reachable socket not blocked by the box.
        The arm cannot step while it holds the box: the free gripper must latch on the socket."""
        base = state.base
        reachable = self.reach[base]
        moves = []
        if state.box == HELD:
            for pad in reachable:
                moves.append((State(base, ('pad', pad), pad), ('place', pad)))
            return moves
        blocked = None    # the socket under the box, if its pad is on one
        if state.box is not None:
            if state.box in reachable:
                moves.append((State(base, ('pad', state.box), HELD), ('pick',)))
            blocked = self.pad_sockets[state.box]
        for socket in self.steps[base]:
            if socket != blocked:
                moves.append((State(socket, ('socket', base), state.box), ('step', socket)))
        return moves
