import heapq
import time

from astar import manhattan_distance, reconstruct_path


def weighted_astar(grid, start, goal, weight=1.5):
    """
    Find a path using Weighted A*.

    f(n) = g(n) + weight * h(n)
    """
    if weight < 1.0:
        raise ValueError("Weight must be at least 1.0")

    start_time = time.perf_counter()

    frontier = []
    counter = 0

    initial_priority = weight * manhattan_distance(start, goal)

    heapq.heappush(
        frontier,
        (initial_priority, counter, start),
    )

    came_from = {}
    g_cost = {start: 0}

    nodes_expanded = 0

    while frontier:
        _, _, current = heapq.heappop(frontier)

        nodes_expanded += 1

        if current == goal:
            path = reconstruct_path(came_from, start, goal)

            planning_time = time.perf_counter() - start_time

            return {
                "path": path,
                "path_cost": len(path) - 1,
                "nodes_expanded": nodes_expanded,
                "planning_time": planning_time,
                "success": True,
                "weight": weight,
            }

        for neighbor in grid.neighbors(current):
            new_cost = g_cost[current] + 1

            if neighbor not in g_cost or new_cost < g_cost[neighbor]:
                g_cost[neighbor] = new_cost
                came_from[neighbor] = current

                priority = (
                    new_cost
                    + weight * manhattan_distance(neighbor, goal)
                )

                counter += 1

                heapq.heappush(
                    frontier,
                    (priority, counter, neighbor),
                )

    planning_time = time.perf_counter() - start_time

    return {
        "path": [],
        "path_cost": None,
        "nodes_expanded": nodes_expanded,
        "planning_time": planning_time,
        "success": False,
        "weight": weight,
    }