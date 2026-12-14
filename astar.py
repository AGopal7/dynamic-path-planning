import heapq
import time


def manhattan_distance(a, b):
    """Return Manhattan distance between two grid positions."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def reconstruct_path(came_from, start, goal):
    """Reconstruct the path from start to goal."""
    current = goal
    path = [current]

    while current != start:
        current = came_from[current]
        path.append(current)

    path.reverse()
    return path


def astar(grid, start, goal):
    """
    Find a path from start to goal using A*.

    Returns a dictionary containing:
        path
        path_cost
        nodes_expanded
        planning_time
        success
    """
    start_time = time.perf_counter()

    frontier = []
    counter = 0

    heapq.heappush(
        frontier,
        (manhattan_distance(start, goal), counter, start),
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
            }

        for neighbor in grid.neighbors(current):
            new_cost = g_cost[current] + 1

            if neighbor not in g_cost or new_cost < g_cost[neighbor]:
                g_cost[neighbor] = new_cost
                came_from[neighbor] = current

                priority = (
                    new_cost
                    + manhattan_distance(neighbor, goal)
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
    }