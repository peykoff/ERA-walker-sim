from dataclasses import dataclass

import swift

from era.control.controller import Controller
from era.control.monitor import SafetyMonitor
from era.model.arm import EraArm
from era.model.payload import Payload
from era.task.planner import bfs
from era.task.walker import Walker


@dataclass
class Result:
    time: float               # simulated time of the mission [s]
    monitor: SafetyMonitor    # clearance, manipulability, joint margins, latch errors


def valid_start(graph, start, goal):
    """True if the start state and the goal make sense: the arm on two different sockets, and
    either no box and no goal (a walk) or the box and its goal on real pads, the box not on a
    socket of the arm."""
    kind, tip = start.tip
    if kind != 'socket' or start.base == tip:
        return False
    if start.base not in graph.steps or tip not in graph.steps:
        return False
    if start.box is None:
        return goal is None
    pads = range(len(graph.pads))
    if start.box not in pads or goal not in pads:
        return False
    return graph.pad_sockets[start.box] not in (start.base, tip)


def make_walker(env, graph, start):
    """The walker of the start state, with the box on its pad; None if the arm cannot stand on its
    two sockets."""
    walker = Walker(env, EraArm(), graph.module, Controller(gain=1.0))
    if start.box is not None:
        walker.box = Payload(graph.pads[start.box])
    if walker.stand_on(graph.fixtures[start.base], graph.fixtures[start.tip[1]]):
        return walker
    return None


def plan_mission(graph, start, goal=None, destination=None):
    """Plan a route (BFS) and check it in a simulation without a window. If an action fails,
    that transition is blocked and BFS searches again. Returns (route, Result) or None.

    With `destination` the mission is a walk to that socket, otherwise the box to the pad `goal`."""
    if not valid_start(graph, start, goal):
        return None
    if destination is not None and destination not in graph.steps:
        return None
    blocked = set()

    def finished(state):
        if destination is not None:
            return state.base == destination
        return state.box == goal

    def neighbors(state):
        moves = []
        for target, action in graph.neighbors(state):
            if (state, target) not in blocked:
                moves.append((target, action))
        return moves

    route = bfs(start, finished, neighbors)
    while route is not None:
        env = swift.Swift()
        env.launch(headless=True, realtime=False)
        try:
            walker = make_walker(env, graph, start)
            if walker is None:
                return None
            env.add(walker.arm)
            failed = False
            for k in range(len(route.actions)):
                if not walker.perform(route.actions[k], graph):
                    blocked.add((route.states[k], route.states[k + 1]))
                    failed = True
                    break
            if not failed:
                return route, Result(env.sim_time, walker.monitor)
        finally:
            env.close()
        route = bfs(start, finished, neighbors)
    return None


def play_mission(scene, graph, route):
    walker = make_walker(scene.env, graph, route.states[0])
    if walker is None:
        scene.env.close()
        return False
    scene.add_arm(walker.arm)
    if walker.box is not None:
        walker.box.add(scene.env)
    label = swift.Label('')
    scene.env.add(label)
    for i, action in enumerate(route.actions, 1):
        label.label = f'{i}/{len(route.actions)} · {action[0]}'
        if not walker.perform(action, graph):
            scene.env.close()
            return False
    label.label = 'Mission complete'
    scene.hold()
    return True
