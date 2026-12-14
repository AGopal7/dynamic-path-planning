import heapq
import math
import time


INF = math.inf


def manhattan(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


class DStarLite:
    """
    D* Lite for a four-connected grid with unit movement costs.

    The planner keeps g and rhs values between replanning calls so
    information from the previous search can be reused after obstacles
    are discovered.
    """

    def __init__(self, grid, start, goal):
        self.grid = grid
        self.start = start
        self.goal = goal

        self.last_start = start
        self.km = 0.0

        self.g = {}
        self.rhs = {}

        self.rhs[goal] = 0.0

        self.open_heap = []
        self.open_entries = {}

        self.counter = 0

        self.nodes_expanded = 0
        self.last_search_expanded = 0

        self._push(goal, self.calculate_key(goal))

    def _g(self, node):
        return self.g.get(node, INF)

    def _rhs(self, node):
        return self.rhs.get(node, INF)

    def calculate_key(self, node):
        best = min(self._g(node), self._rhs(node))

        return (
            best + manhattan(self.start, node) + self.km,
            best,
        )

    def _push(self, node, key):
        self.counter += 1

        entry = (key[0], key[1], self.counter, node)

        self.open_entries[node] = entry
        heapq.heappush(self.open_heap, entry)

    def _remove(self, node):
        self.open_entries.pop(node, None)

    def _top_key(self):
        while self.open_heap:
            entry = self.open_heap[0]
            node = entry[3]

            if self.open_entries.get(node) == entry:
                return (entry[0], entry[1])

            heapq.heappop(self.open_heap)

        return (INF, INF)

    def _pop(self):
        while self.open_heap:
            entry = heapq.heappop(self.open_heap)
            node = entry[3]

            if self.open_entries.get(node) == entry:
                del self.open_entries[node]
                return (entry[0], entry[1]), node

        return (INF, INF), None

    def predecessors(self, node):
        """
        On this undirected four-connected grid, predecessors and
        successors are the same traversable neighboring cells.
        """
        return self.grid.neighbors(node)

    def successors(self, node):
        return self.grid.neighbors(node)

    def update_vertex(self, node):
        if node != self.goal:
            neighbors = self.successors(node)

            if not neighbors:
                self.rhs[node] = INF
            else:
                self.rhs[node] = min(
                    1.0 + self._g(neighbor)
                    for neighbor in neighbors
                )

        self._remove(node)

        if self._g(node) != self._rhs(node):
            self._push(node, self.calculate_key(node))

    def compute_shortest_path(self):
        expanded_this_search = 0

        while (
            self._top_key() < self.calculate_key(self.start)
            or self._rhs(self.start) != self._g(self.start)
        ):
            old_key, node = self._pop()

            if node is None:
                break

            new_key = self.calculate_key(node)

            if old_key < new_key:
                self._push(node, new_key)

            elif self._g(node) > self._rhs(node):
                self.g[node] = self._rhs(node)

                expanded_this_search += 1
                self.nodes_expanded += 1

                for predecessor in self.predecessors(node):
                    self.update_vertex(predecessor)

            else:
                self.g[node] = INF

                expanded_this_search += 1
                self.nodes_expanded += 1

                affected = self.predecessors(node)
                affected.append(node)

                for predecessor in affected:
                    self.update_vertex(predecessor)

        self.last_search_expanded = expanded_this_search

    def get_path(self):
        if self._g(self.start) == INF:
            return []

        path = [self.start]
        current = self.start
        visited = {current}

        max_steps = self.grid.width * self.grid.height

        for _ in range(max_steps):
            if current == self.goal:
                return path

            neighbors = self.successors(current)

            if not neighbors:
                return []

            next_node = min(
                neighbors,
                key=lambda node: (
                    1.0 + self._g(node),
                    manhattan(node, self.goal),
                    node,
                ),
            )

            if self._g(next_node) == INF:
                return []

            if next_node in visited:
                return []

            path.append(next_node)
            visited.add(next_node)
            current = next_node

        return []

    def plan(self):
        start_time = time.perf_counter()

        self.compute_shortest_path()
        path = self.get_path()

        planning_time = time.perf_counter() - start_time

        return {
            "path": path,
            "path_cost": len(path) - 1 if path else None,
            "nodes_expanded": self.last_search_expanded,
            "planning_time": planning_time,
            "success": bool(path),
        }

    def add_obstacle(self, position):
        """
        Notify D* Lite that a new blocked cell has been discovered.
        """
        if position == self.start or position == self.goal:
            return

        if position in self.grid.obstacles:
            return

        old_neighbors = self.grid.neighbors(position)

        self.grid.add_obstacle(position)

        affected = set(old_neighbors)

        row, col = position

        candidates = [
            (row - 1, col),
            (row + 1, col),
            (row, col - 1),
            (row, col + 1),
        ]

        for node in candidates:
            if self.grid.in_bounds(node) and self.grid.passable(node):
                affected.add(node)

        self.g[position] = INF
        self.rhs[position] = INF
        self._remove(position)

        for node in affected:
            self.update_vertex(node)

    def move_start(self, new_start):
        """
        Move the agent and preserve the existing D* Lite search state.
        """
        self.km += manhattan(self.last_start, new_start)

        self.start = new_start
        self.last_start = new_start

    def replan(self):
        """
        Reuse existing D* Lite state after movement/environment changes.
        """
        return self.plan()