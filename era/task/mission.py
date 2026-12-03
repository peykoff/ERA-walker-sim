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
    time: float
    latch_mm: float
    monitor: SafetyMonitor


def valid_start(graph, start, goals):
    kind, tip = start.tip
    if kind != 'socket' or start.base == tip or {start.base, tip} - graph.steps.keys():
        return False
    if (len(start.cargo) != len(goals) or len(goals) > len(COLORS)
            or any(p not in range(len(graph.pads)) for p in start.cargo + goals)):
        return False
    if len(set(start.cargo)) != len(start.cargo) or len(set(goals)) != len(goals):
        return False
    return {start.base, tip}.isdisjoint(graph.pad_sockets[p] for p in start.cargo)


def make_walker(env, graph, start):
    arm = EraArm()
    walker = Walker(env, arm, graph.module, Controller(gain=1.0))
    walker.cargo = [Payload(graph.pads[p]) for p in start.cargo]
    for i, box in enumerate(walker.cargo):
        walker.set_obstacles(i)
        points = box.points()
        if min(walker.box_gap(points), graph.module.obstacle_clearance(points)) < -walker.latch_threshold:
            return None
    if walker.stand_on(graph.fixtures[start.base], graph.fixtures[start.tip[1]]):
        return walker
    return None


def plan_mission(graph, start, goals=(), destination=None):
    if not valid_start(graph, start, goals) or (destination is not None and destination not in graph.steps):
        return None
    blocked = set()

    def finished(state):
        return state.base == destination if destination is not None else state.cargo == goals

    def neighbors(state):
        return ((target, action) for target, action in graph.neighbors(state) if (state, target) not in blocked)

    while route := bfs(start, finished, neighbors):
        env = swift.Swift()
        env.launch(headless=True, realtime=False)
        try:
            walker = make_walker(env, graph, start)
            if walker is None:
                return None
            env.add(walker.arm)
            for action, a, b in zip(route.actions, route.states, route.states[1:]):
                if not walker.perform(action, graph):
                    blocked.add((a, b))
                    break
            else:
                return route, Result(env.sim_time, 1000 * max(walker.errors, default=0), walker.monitor)
        finally:
            env.close()
    return None


def play_mission(scene, graph, route):
    walker = make_walker(scene.env, graph, route.states[0])
    if walker is None:
        scene.env.close()
        return False
    scene.add_arm(walker.arm)
    for box, color in zip(walker.cargo, COLORS):
        box.add(scene.env, color)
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
