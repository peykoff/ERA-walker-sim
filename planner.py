import numpy as np

from station import distance


class Planner:                                                                                #to be replaced by artems alg
    """Chooses the fixtures of the walk: the shortest route on the graph of the fixtures."""

    def __init__(self, fixtures, max_step=3.7):
        self.fixtures = fixtures
        self.max_step = max_step        # longest step between two fixtures that the walk can use (m)

    def path(self, start, goal):
        """Dijkstra from fixture `start` to fixture `goal`: list of fixture indices, None if no path."""
        n = len(self.fixtures)
        dist = [np.inf] * n             # shortest known distance from start
        previous = [None] * n           # the fixture it was reached from
        done = [False] * n
        dist[start] = 0.0

        while True:
            # the closest fixture not done yet
            current = None
            for i in range(n):
                if not done[i] and dist[i] < np.inf:
                    if current is None or dist[i] < dist[current]:
                        current = i
            if current is None:
                return None             # nothing left to reach: no path
            if current == goal:
                break
            done[current] = True

            # update its neighbours
            for other in range(n):
                d = distance(self.fixtures[current], self.fixtures[other])
                if not done[other] and other != current and d <= self.max_step:
                    if dist[current] + d < dist[other]:
                        dist[other] = dist[current] + d
                        previous[other] = current

        path = []
        node = goal
        while node is not None:
            path.insert(0, node)
            node = previous[node]
        return path

    def route(self, start, goal):
        """The fixtures (frames) of the path from `start` to `goal`, in order."""
        route = []
        for i in self.path(start, goal):
            route.append(self.fixtures[i])
        return route
