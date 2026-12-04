# region AI-generated, outside the course: missions: plan, check in a headless simulation, play in Swift

from dataclasses import dataclass

import swift

from era.control.controller import Controller
from era.control.monitor import SafetyMonitor
from era.model.arm import EraArm
from era.model.payload import COLORS, Payload
from era.task.planner import bfs
from era.task.walker import Walker


@dataclass
class Result:
    time: float               # simulated time of the mission [s]
    monitor: SafetyMonitor    # clearance, manipulability, joint margins, latch errors


def valid_start(graph, start, goals):
    """True if the start state and the goals make sense: the arm on two different sockets, as
    many goals as boxes, every pad a real one and used once, no box on the sockets of the arm."""
    kind, tip = start.tip
    if kind != 'socket' or start.base == tip:
        return False
    if start.base not in graph.steps or tip not in graph.steps:
        return False
    if len(start.cargo) != len(goals) or len(goals) > len(COLORS):
        return False
    pads = start.cargo + goals
    for pad in pads:
        if pad not in range(len(graph.pads)):
            return False
    if len(set(start.cargo)) != len(start.cargo) or len(set(goals)) != len(goals):
        return False
    for pad in start.cargo:
        if graph.pad_sockets[pad] in (start.base, tip):
            return False
    return True


def make_walker(env, graph, start):
    """The walker of the start state, with its boxes on their pads; None if the boxes overlap
    or the arm cannot stand on its two sockets."""
    walker = Walker(env, EraArm(), graph.module, Controller(gain=1.0))
    for pad in start.cargo:
        walker.cargo.append(Payload(graph.pads[pad]))
    for i in range(len(walker.cargo)):
        walker.set_obstacles(i)
        if walker.box_gap(walker.cargo[i].points()) < -walker.latch_threshold:
            return None
    if walker.stand_on(graph.fixtures[start.base], graph.fixtures[start.tip[1]]):
        return walker
    return None


def plan_mission(graph, start, goals=(), destination=None):
    """Plan a route (BFS) and check it in a simulation without a window. If an action fails,
    that transition is blocked and BFS searches again. Returns (route, Result) or None.

    With `destination` the mission is a walk to that socket, otherwise the boxes to `goals`."""
    if not valid_start(graph, start, goals):
        return None
    if destination is not None and destination not in graph.steps:
        return None
    blocked = set()

    def finished(state):
        if destination is not None:
            return state.base == destination
        return state.cargo == goals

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
    for box in walker.cargo:
        box.add(scene.env)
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

# endregion
