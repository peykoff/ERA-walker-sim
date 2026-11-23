import argparse
from contextlib import suppress
import json
from math import inf
from pathlib import Path
from random import Random

from mission import plan_mission
from planner import Planner, State
from station import Module

START = ((-6, 0), (-3, 0))
PADS = ((5.5, -45), (-6, -45), (-2.5, -45), (0.5, -45), (3.5, -45), (-3, 45))


def coordinates(s, angle):
    return round(s, 6), round((angle + 180) % 360 - 180, 6)


def make_graph(layout):
    module = Module()
    points = (*layout.get('pads', PADS), *(p for pair in layout.get('cargo', ()) for p in pair))
    pads = dict.fromkeys(coordinates(*p) for p in points)
    sockets = layout.get('sockets')
    fixtures = module.fixtures() if sockets is None else [module.fixture(*coordinates(*p)) for p in sockets]
    return Planner(fixtures, module, pads=[module.fixture(*p) for p in pads])


def manual_setup(graph, layout):
    sockets = [coordinates(*graph.module.place(f)) for f in graph.fixtures]
    pads = [coordinates(*graph.module.place(p)) for p in graph.pads]

    def index(points, p):
        key = coordinates(*p)
        return points.index(key) if key in points else -1

    base, tip = (index(sockets, p) for p in layout.get('start', START))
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


def read_args(parser):
    with suppress(argparse.ArgumentError):
        return parser.parse_args()
    return None


def read_layout(path):
    layout = None
    with suppress(OSError, UnicodeError, json.JSONDecodeError):
        layout = json.loads(path.read_text(encoding='utf-8'))
    if not isinstance(layout, dict):
        return None
    start, cargo = layout.get('start', START), layout.get('cargo')
    if not isinstance(cargo, list) or len(cargo) not in (2, 3):
        return None
    groups = (start, layout.get('sockets', ()), layout.get('pads', ()), *cargo)
    if any(not isinstance(group, (list, tuple)) for group in groups):
        return None
    if len(start) != 2 or any(len(pair) != 2 for pair in cargo):
        return None
    for group in groups:
        for p in group:
            if not isinstance(p, (list, tuple)) or len(p) != 2:
                return None
            s, angle = p
            if type(s) not in (int, float) or type(angle) not in (int, float):
                return None
            if not (-6.5 <= s <= 6.5 and -inf < angle < inf):
                return None
    return layout


def main():
    parser = argparse.ArgumentParser(description='Route cargo on the module', exit_on_error=False)
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--random', action='store_true', help='route two or three random cargo boxes')
    modes.add_argument('--manual', type=Path, metavar='MISSION.json', help='load cargo positions and goals')
    args = read_args(parser)
    if args is None:
        return False
    layout = {} if args.random else read_layout(args.manual)
    if layout is None:
        return False

    graph = make_graph(layout)
    if args.random:
        planned = random_mission(graph, Random())
    else:
        start, goals = manual_setup(graph, layout)
        mission = plan_mission(graph, start, goals)
        planned = (goals, *mission) if mission else None
    if planned is None:
        return False

    goals, route, stats = planned
    print('Route', route_text(graph, route))
    print(f'Delivered {len(goals)}/{len(goals)} | {len(route.actions)} actions | {stats.time:.1f} s')
    from routing_plot import save_map

    save_map(graph, route, goals, 0, Path('results/routing.png'))
    return True


if __name__ == '__main__':
    raise SystemExit(0 if main() else 1)
