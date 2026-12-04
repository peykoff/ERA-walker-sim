"""ERA walker: demo of the walking arm.

    python main.py walk  [--seed N] [--headless]
    python main.py cargo [--seed N] [--headless]
"""

# region AI-generated, outside the course: command line and set-up of the walk and cargo missions

import argparse
from contextlib import suppress
from pathlib import Path
from random import Random

from era.task.mission import plan_mission, play_mission
from era.task.planner import Planner, State
from era.task.scenario import make_graph, random_mission, route_text
from era.model.station import Module


def read_args(parser):
    """Parsed arguments, or None if they are wrong (the parser does not exit)."""
    with suppress(argparse.ArgumentError):
        return parser.parse_args()
    return None


def walk(args):
    """Walk from the first fixture (one end of the module) to the last one (the other end),
    then show it in Swift."""
    # the plain module (a cylinder 13 m long and 4.2 m wide), drawn on the ISS in the place of
    # Nauka, with fixtures at random all around it, also how many. Without --seed new cases until
    # one has a path, its seed printed to see the same case again
    module = Module()
    seeds = [args.seed]
    if args.seed is None:
        rng = Random()
        seeds = []
        for attempt in range(20):
            seeds.append(rng.randrange(1000))
    for seed in seeds:
        fixtures = module.fixtures(seed=seed)
        start = 0
        goal = len(fixtures) - 1
        graph = Planner(fixtures, module)
        path = graph.path(start, goal)
        if path is not None:
            break
    print(f'{len(fixtures)} fixtures (seed {seed})')
    if path is None:
        print(f'no path from fixture {start} to fixture {goal}')
        return False
    # where the free gripper is latched at the start: the first that works, beginning with the
    # next fixture on the path (never the goal, or there is nothing to walk)
    tips = []
    for j in path[1:2] + list(graph.steps[start]):
        if j not in tips and j != goal:
            tips.append(j)
    mission = None
    for tip in tips:
        mission = plan_mission(graph, State(start, ('socket', tip)), destination=goal)
        if mission is not None:
            break
    if mission is None:
        print('no path that the arm can follow without touching the module')
        return False
    route, stats = mission
    bases = []
    for state in route.states:
        bases.append(state.base)
    print('path', bases)
    print(f'{len(route.actions)} steps | {stats.time:.1f} s')
    print(stats.monitor.summary())
    if not args.headless:
        from era.viz.scene import Scene

        return play_mission(Scene(module, graph.fixtures, goal), graph, route)
    return True


def cargo(args):
    """Move a cargo box from a random pad to another, save the map in results/routing.png,
    then show it in Swift. Without --seed a new case each time, its seed printed to see it again."""
    seed = args.seed
    if seed is None:
        seed = Random().randrange(1000)
    graph = make_graph(Module())
    planned = random_mission(graph, Random(seed))
    print(f'cargo mission (seed {seed})')
    if planned is None:
        print('no mission that the arm can do')
        return False
    goals, route, stats = planned

    print('Route', route_text(graph, route))
    print(f'Delivered {len(goals)}/{len(goals)} | {len(route.actions)} actions | {stats.time:.1f} s')
    print(stats.monitor.summary())
    from era.viz.plots import save_map

    save_map(graph, route, goals, 0, Path('results/routing.png'))
    if not args.headless:
        from era.viz.scene import Scene

        scene = Scene(graph.module, graph.fixtures, pads=graph.pads, goals=goals)
        return play_mission(scene, graph, route)
    return True


def main():
    parser = argparse.ArgumentParser(description='ERA walker', exit_on_error=False)
    commands = parser.add_subparsers(dest='command', required=True)

    walk_parser = commands.add_parser('walk', help='walk from one end of the module to the other',
                                      exit_on_error=False)
    walk_parser.add_argument('--seed', type=int, help='seed of the random fixtures (random if not given)')
    walk_parser.add_argument('--headless', action='store_true', help='plan and check only, no Swift')

    cargo_parser = commands.add_parser('cargo', help='move a cargo box from a pad to another', exit_on_error=False)
    cargo_parser.add_argument('--seed', type=int, help='seed of the mission (random if not given)')
    cargo_parser.add_argument('--headless', action='store_true', help='plan and save the map only, no Swift')

    args = read_args(parser)
    if args is None:
        return False
    if args.command == 'walk':
        return walk(args)
    return cargo(args)


if __name__ == '__main__':
    if not main():
        raise SystemExit(1)

# endregion
