"""ERA walker: demo of the walking arm.

    python main.py walk  [--start I] [--tip J] [--goal K] [--nauka | --scattered [--seed N]] [--headless]
    python main.py cargo (--random | --manual MISSION.json) [--nauka]
"""

import argparse
from contextlib import suppress
from pathlib import Path
from random import Random

from era.model.nauka import Nauka
from era.task.mission import plan_mission, play_mission
from era.task.planner import Planner, State
from era.task.scenario import make_graph, manual_setup, random_mission, read_layout, route_text
from era.model.station import Module


def read_args(parser):
    """Parsed arguments, or None if they are wrong (the parser does not exit)."""
    with suppress(argparse.ArgumentError):
        return parser.parse_args()
    return None


def walk(args):
    """Walk from fixture args.start to fixture args.goal, then show it in Swift."""
    # the arm walks on the plain module (a cylinder 13 m long and 4.2 m wide), drawn on the ISS
    # in the place of Nauka
    module = Nauka() if args.nauka else Module()
    if args.scattered:
        # fixtures at random all around the module, also how many.
        # Without --seed a new one each time, printed to see the same case again
        if args.seed is None:
            args.seed = Random().randrange(1000)
        fixtures = module.scattered_fixtures(seed=args.seed)
        print(f'{len(fixtures)} fixtures (seed {args.seed})')
    else:
        # the rings of fixtures of the module
        fixtures = module.fixtures()
    # by default from the first fixture (one end of the module) to the last one (the other end)
    if args.start is None:
        args.start = 0
    if args.goal is None:
        args.goal = len(fixtures) - 1
    graph = Planner(fixtures, module)
    if args.start not in graph.steps or args.goal not in graph.steps:
        return False
    path = graph.path(args.start, args.goal)
    if path is None:
        print(f'no path from fixture {args.start} to fixture {args.goal}')
        return False
    # where the free gripper is latched at the start: the given one, or else the first that works,
    # beginning with the next fixture on the path (never the goal, or there is nothing to walk)
    if args.tip is not None:
        tips = [args.tip]
    else:
        tips = []
        for j in path[1:2] + list(graph.steps[args.start]):
            if j not in tips and j != args.goal:
                tips.append(j)
    mission = None
    for tip in tips:
        mission = plan_mission(graph, State(args.start, ('socket', tip)), destination=args.goal)
        if mission is not None:
            break
    if mission is None:
        print('no path that the arm can follow without touching the module')
        return False
    route, stats = mission
    print('path', [state.base for state in route.states])
    print(f'{len(route.actions)} steps | {stats.time:.1f} s | max latch error {stats.latch_mm:.3f} mm')
    print(stats.monitor.summary())
    if not args.headless:
        from era.viz.scene import Scene

        return play_mission(Scene(module, graph.fixtures, args.goal), graph, route)
    return True


def cargo(args):
    """Move two or three cargo boxes to their goals, save the map in results/routing.png."""
    module = Nauka() if args.nauka else Module()
    layout = {} if args.random else read_layout(args.manual, module)
    if layout is None:
        return False

    graph = make_graph(layout, module)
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
    print(stats.monitor.summary())
    from era.viz.plots import save_map

    name = 'nauka-routing.png' if args.nauka else 'routing.png'
    save_map(graph, route, goals, 0, Path('results') / name)
    return True


def main():
    parser = argparse.ArgumentParser(description='ERA walker', exit_on_error=False)
    commands = parser.add_subparsers(dest='command', required=True)

    walk_parser = commands.add_parser('walk', help='walk between two fixtures', exit_on_error=False)
    walk_parser.add_argument('--start', type=int, help='fixture of the base (index)')
    walk_parser.add_argument('--tip', type=int, help='fixture of the free gripper at the start (index)')
    walk_parser.add_argument('--goal', type=int, help='fixture to reach (index)')
    walk_layouts = walk_parser.add_mutually_exclusive_group()
    walk_layouts.add_argument('--scattered', action='store_true', help='fixtures at random all around the module')
    walk_layouts.add_argument('--nauka', action='store_true', help='use the four fixture estimates on Nauka')
    walk_parser.add_argument('--seed', type=int, help='seed of the scattered fixtures (random if not given)')
    walk_parser.add_argument('--headless', action='store_true', help='plan and check only, no Swift')

    cargo_parser = commands.add_parser('cargo', help='move two or three cargo boxes', exit_on_error=False)
    modes = cargo_parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--random', action='store_true', help='route two or three random cargo boxes')
    modes.add_argument('--manual', type=Path, metavar='MISSION.json', help='load cargo positions and goals')
    cargo_parser.add_argument('--nauka', action='store_true', help='use the Nauka layout')

    args = read_args(parser)
    if args is None:
        return False
    return walk(args) if args.command == 'walk' else cargo(args)


if __name__ == '__main__':
    raise SystemExit(0 if main() else 1)
