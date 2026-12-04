"""Missions on the module: the graph of fixtures and pads, missions read from a JSON file
or drawn at random, and the route written as text."""

from contextlib import suppress
import json
from math import inf

from era.model.arm import SCALE
from era.task.mission import plan_mission
from era.task.planner import Planner, State
from era.model.station import Module

CARGO_SEED = 1    # same random fixtures every time, so that a mission file always gives the same case
PADS = ((5.5, -45), (-6, -45), (-2.5, -45), (0.5, -45), (3.5, -45), (-3, 45))


def coordinates(s, angle):
    return round(s, 6), round((angle + 180) % 360 - 180, 6)


def make_graph(layout, module=None):
    module = Module() if module is None else module
    points = (*layout.get('pads', PADS), *(p for pair in layout.get('cargo', ()) for p in pair))
    pads = dict.fromkeys(coordinates(*p) for p in points)
    sockets = layout.get('sockets')
    fixtures = module.fixtures(seed=CARGO_SEED) if sockets is None else [module.fixture(*coordinates(*p)) for p in sockets]
    return Planner(fixtures, module, pads=[module.fixture(*p) for p in pads])


def manual_setup(graph, layout):
    sockets = [coordinates(*graph.module.place(f)) for f in graph.fixtures]
    pads = [coordinates(*graph.module.place(p)) for p in graph.pads]

    def index(points, p):
        key = coordinates(*p)
        return points.index(key) if key in points else -1

    if 'start' in layout:
        base, tip = (index(sockets, p) for p in layout['start'])
    else:
        # the first fixture, with the free gripper on the first one it can reach
        base, tip = 0, -1
        if graph.steps.get(0):
            tip = graph.steps[0][0]
    starts, goals = zip(*layout['cargo'])
    start = State(base, ('socket', tip), tuple(index(pads, p) for p in starts))
    return start, tuple(index(pads, p) for p in goals)


def random_mission(graph, rng):
    choices = []
    for base, targets in graph.steps.items():
        for tip in targets:
            free = [i for i, socket in enumerate(graph.pad_sockets) if socket not in (base, tip)]
            if len(free) >= 2:
                choices.append((base, tip, free))
    if not choices:
        return None
    for _ in range(24):
        # one cargo box: a start pad and a goal pad
        base, tip, free = rng.choice(choices)
        positions = rng.sample(free, 2)
        start = State(base, ('socket', tip), (positions[0],))
        goals = (positions[1],)
        if mission := plan_mission(graph, start, goals):
            return goals, *mission
    return None


def point_text(point):
    return ','.join(f'{value:g}' for value in coordinates(*point))


def route_text(graph, route):
    tokens = []
    for kind, item, *pads in route.actions:
        if kind == 'step':
            tokens.append(point_text(graph.module.place(graph.fixtures[item])))
        elif kind == 'pick':
            tokens.append(f'pick:{item + 1}')
        else:
            tokens.append(f'place:{item + 1}:{point_text(graph.module.place(graph.pads[pads[0]]))}')
    return ' '.join(tokens)


def read_layout(path, module=None):
    layout = None
    with suppress(OSError, UnicodeError, json.JSONDecodeError):
        layout = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(layout, dict):
        return None
    module = Module() if module is None else module
    limit = module.half_length / SCALE
    start, cargo = layout.get('start', ()), layout.get('cargo')
    if not isinstance(cargo, list) or len(cargo) != 1:
        return None
    groups = (start, layout.get('sockets', ()), layout.get('pads', ()), *cargo)
    if any(not isinstance(group, (list, tuple)) for group in groups):
        return None
    if ('start' in layout and len(start) != 2) or any(len(pair) != 2 for pair in cargo):
        return None
    for group in groups:
        for p in group:
            if not isinstance(p, (list, tuple)) or len(p) != 2:
                return None
            s, angle = p
            if type(s) not in (int, float) or type(angle) not in (int, float):
                return None
            if not (-limit <= s <= limit and -inf < angle < inf):
                return None
    return layout
