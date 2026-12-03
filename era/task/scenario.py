"""Missions on the module: the graph of fixtures and pads, missions read from a JSON file
or drawn at random, and the route written as text."""

from contextlib import suppress
import json
from math import inf

from era.model.arm import SCALE
from era.model.nauka import Nauka, PADS as NAUKA_PADS
from era.task.mission import plan_mission
from era.task.planner import Planner, State
from era.model.station import Module

START = ((-6, 0), (-3, 0))
PADS = ((5.5, -45), (-6, -45), (-2.5, -45), (0.5, -45), (3.5, -45), (-3, 45))


def coordinates(s, angle):
    return round(s, 6), round((angle + 180) % 360 - 180, 6)


def make_graph(layout, module=None):
    module = Module() if module is None else module
    pads = NAUKA_PADS if isinstance(module, Nauka) else PADS
    points = (*layout.get('pads', pads), *(p for pair in layout.get('cargo', ()) for p in pair))
    pads = dict.fromkeys(coordinates(*p) for p in points)
    sockets = layout.get('sockets')
    fixtures = module.fixtures() if sockets is None else [module.fixture(*coordinates(*p)) for p in sockets]
    cargo_pad = module.cargo_pad if isinstance(module, Nauka) else module.fixture
    return Planner(fixtures, module, pads=[cargo_pad(*p) for p in pads])


def manual_setup(graph, layout):
    sockets = [coordinates(*graph.module.place(f)) for f in graph.fixtures]
    pads = [coordinates(*graph.module.place(p)) for p in graph.pads]

    def index(points, p):
        key = coordinates(*p)
        return points.index(key) if key in points else -1

    default_start = sockets[:2] if isinstance(graph.module, Nauka) and len(sockets) >= 2 else START
    base, tip = (index(sockets, p) for p in layout.get('start', default_start))
    starts, goals = zip(*layout['cargo'])
    start = State(base, ('socket', tip), tuple(index(pads, p) for p in starts))
    return start, tuple(index(pads, p) for p in goals)


def random_mission(graph, rng):
    choices = []
    for base, targets in graph.steps.items():
        for tip in targets:
            free = [i for i, socket in enumerate(graph.pad_sockets) if socket not in (base, tip)]
            choices.extend((base, tip, free, n) for n in (2, 3) if len(free) >= 2 * n)
    if not choices:
        return None
    for _ in range(24):
        base, tip, free, n = rng.choice(choices)
        positions = rng.sample(free, 2 * n)
        start = State(base, ('socket', tip), tuple(positions[:n]))
        goals = tuple(positions[n:])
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
    if not isinstance(cargo, list) or len(cargo) not in (2, 3):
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
