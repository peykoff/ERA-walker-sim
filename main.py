"""ERA walker: demo of the walking arm.

    python main.py walk  [--start I] [--tip J] [--goal K] [--headless]
    python main.py cargo (--random | --manual MISSION.json)
"""

import argparse
from contextlib import suppress
from pathlib import Path
from random import Random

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
    module = Module()
    graph = Planner(module.fixtures(), module)
    if args.start not in graph.steps or args.goal not in graph.steps:
        return False
    path = graph.path(args.start, args.goal)
    if path is None:
        return False
    tip = args.tip if args.tip is not None else next(iter(path[1:] or graph.steps[args.start]), None)
    mission = plan_mission(graph, State(args.start, ('socket', tip)), destination=args.goal)
    if mission is None:
        return False
    route, stats = mission
    print('path', [state.base for state in route.states])
    print(f'{len(route.actions)} steps | {stats.time:.1f} s | max latch error {stats.latch_mm:.3f} mm')
    if not args.headless:
        from era.viz.scene import Scene

        return play_mission(Scene(module, graph.fixtures, args.goal), graph, route)
    return True


def cargo(args):
    """Move two or three cargo boxes to their goals, save the map in results/routing.png."""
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
    from era.viz.plots import save_map

    save_map(graph, route, goals, 0, Path('results/routing.png'))
    return True


def main():
    parser = argparse.ArgumentParser(description='ERA walker', exit_on_error=False)
    commands = parser.add_subparsers(dest='command', required=True)

    walk_parser = commands.add_parser('walk', help='walk between two fixtures', exit_on_error=False)
    walk_parser.add_argument('--start', type=int, default=2, help='fixture of the base (index)')
    walk_parser.add_argument('--tip', type=int, help='fixture of the free gripper at the start (index)')
    walk_parser.add_argument('--goal', type=int, default=20, help='fixture to reach (index)')
    walk_parser.add_argument('--headless', action='store_true', help='plan and check only, no Swift')

    cargo_parser = commands.add_parser('cargo', help='move two or three cargo boxes', exit_on_error=False)
    modes = cargo_parser.add_mutually_exclusive_group(required=True)
    modes.add_argument('--random', action='store_true', help='route two or three random cargo boxes')
    modes.add_argument('--manual', type=Path, metavar='MISSION.json', help='load cargo positions and goals')

    args = read_args(parser)
    if args is None:
        return False
    return walk(args) if args.command == 'walk' else cargo(args)


if __name__ == '__main__':
    raise SystemExit(0 if main() else 1)
