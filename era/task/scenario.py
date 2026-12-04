"""Cargo missions on the module: the graph of fixtures and pads, a mission drawn at random
(the same seed gives the same mission), and the route written as text."""

# region AI-generated, outside the course: cargo missions at random

from era.task.mission import plan_mission
from era.task.planner import Planner, State

CARGO_SEED = 1    # the fixtures of the cargo missions: always the same, only the box changes
PADS = ((5.5, -45), (-6, -45), (-2.5, -45), (0.5, -45), (3.5, -45), (-3, 45))


def coordinates(s, angle):
    """(s, angle) rounded, with the angle in [-180, 180): the same point always gives the same pair."""
    return round(s, 6), round((angle + 180) % 360 - 180, 6)


def make_graph(module):
    """Planner with the random fixtures of CARGO_SEED (always the same) and the pads PADS."""
    pads = []
    for s, angle in PADS:
        pads.append(module.fixture(s, angle))
    return Planner(module.fixtures(seed=CARGO_SEED), module, pads=pads)


def random_mission(graph, rng):
    """A box from a random pad to another, with the arm on two random sockets next to each other.
    Up to 24 tries. Returns (goals, route, result) or None."""
    choices = []
    for base, targets in graph.steps.items():
        for tip in targets:
            free = []
            for i in range(len(graph.pads)):
                if graph.pad_sockets[i] not in (base, tip):
                    free.append(i)
            if len(free) >= 2:
                choices.append((base, tip, free))
    if not choices:
        return None
    for attempt in range(24):
        base, tip, free = rng.choice(choices)
        start_pad, goal_pad = rng.sample(free, 2)
        goals = (goal_pad,)
        mission = plan_mission(graph, State(base, ('socket', tip), (start_pad,)), goals)
        if mission is not None:
            return goals, mission[0], mission[1]
    return None


def point_text(module, frame):
    s, angle = module.place(frame)
    s, angle = coordinates(s, angle)
    return f'{s:g},{angle:g}'


def route_text(graph, route):
    """The route as text: the socket of every step, 'pick:box' and 'place:box:pad'."""
    tokens = []
    for action in route.actions:
        kind = action[0]
        if kind == 'step':
            tokens.append(point_text(graph.module, graph.fixtures[action[1]]))
        elif kind == 'pick':
            tokens.append(f'pick:{action[1] + 1}')
        else:
            tokens.append(f'place:{action[1] + 1}:{point_text(graph.module, graph.pads[action[2]])}')
    return ' '.join(tokens)

# endregion
