import argparse

from mission import plan_mission, play_mission
from planner import Planner, State
from routing import read_args
from station import Module


def main():
    parser = argparse.ArgumentParser(description='Walk between module sockets', exit_on_error=False)
    parser.add_argument('--start', type=int, default=2)
    parser.add_argument('--tip', type=int)
    parser.add_argument('--goal', type=int, default=20)
    parser.add_argument('--headless', action='store_true')
    args = read_args(parser)
    if args is None:
        return False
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
        from scene import Scene

        return play_mission(Scene(module, graph.fixtures, args.goal), graph, route)
    return True


if __name__ == '__main__':
    raise SystemExit(0 if main() else 1)
