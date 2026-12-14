import copy
import random
import time

from astar import astar
from weighted_astar import weighted_astar
from dstar_lite import DStarLite


def generate_change_schedule(
    base_grid,
    start,
    goal,
    number_of_changes=2,
    seed=42,
):
    """
    Generate one deterministic environmental-change schedule.

    The exact same schedule is used for A*, Weighted A*,
    and D* Lite.
    """
    if number_of_changes <= 0:
        return []

    reference_grid = copy.deepcopy(base_grid)
    reference_result = astar(reference_grid, start, goal)

    if not reference_result["success"]:
        return []

    reference_path = reference_result["path"]

    # Exclude start, nearby start cell, and goal.
    candidate_cells = reference_path[2:-1]

    if not candidate_cells:
        return []

    rng = random.Random(seed)

    number_to_select = min(
        number_of_changes,
        len(candidate_cells),
    )

    selected_indices = sorted(
        rng.sample(
            range(len(candidate_cells)),
            number_to_select,
        )
    )

    schedule = []

    for event_number, candidate_index in enumerate(selected_indices):
        obstacle = candidate_cells[candidate_index]

        # Changes happen after 1, 3, 5, ... moves.
        reveal_step = 1 + (2 * event_number)

        schedule.append(
            {
                "reveal_step": reveal_step,
                "obstacle": obstacle,
            }
        )

    return schedule


def make_result(
    algorithm,
    weight,
    success,
    traveled_path,
    initial_nodes_expanded,
    replanning_nodes_expanded,
    initial_planning_time,
    replanning_time,
    replans,
    changes,
    revealed_obstacles,
):
    """Build a standardized experiment result."""

    return {
        "algorithm": algorithm,
        "weight": weight,
        "success": success,
        "path_cost": (
            len(traveled_path) - 1
            if success
            else None
        ),
        "nodes_expanded": (
            initial_nodes_expanded
            + replanning_nodes_expanded
        ),
        "initial_nodes_expanded": initial_nodes_expanded,
        "replanning_nodes_expanded": replanning_nodes_expanded,
        "initial_planning_time": initial_planning_time,
        "replanning_time": replanning_time,
        "replans": replans,
        "changes": changes,
        "revealed_obstacles": revealed_obstacles,
        "traveled_path": traveled_path,
    }


def run_repeated_search(
    grid,
    start,
    goal,
    change_schedule,
    algorithm="astar",
    weight=1.5,
):
    """
    Run repeated A* or Weighted A*.

    The algorithm plans once, follows the route, and performs
    a new search only when a revealed obstacle blocks the
    remaining route.
    """

    def run_search(position):
        if algorithm == "astar":
            return astar(grid, position, goal)

        if algorithm == "weighted_astar":
            return weighted_astar(
                grid,
                position,
                goal,
                weight=weight,
            )

        raise ValueError("Unknown search algorithm")

    # Initial planning.
    initial = run_search(start)

    initial_nodes_expanded = initial["nodes_expanded"]
    initial_planning_time = initial["planning_time"]

    replanning_nodes_expanded = 0
    replanning_time = 0.0
    replans = 0

    changes_revealed = 0
    revealed_obstacles = []

    current = start
    traveled_path = [current]

    moves_completed = 0
    event_index = 0

    if not initial["success"]:
        return make_result(
            algorithm=algorithm,
            weight=(
                weight
                if algorithm == "weighted_astar"
                else None
            ),
            success=False,
            traveled_path=traveled_path,
            initial_nodes_expanded=initial_nodes_expanded,
            replanning_nodes_expanded=0,
            initial_planning_time=initial_planning_time,
            replanning_time=0.0,
            replans=0,
            changes=0,
            revealed_obstacles=[],
        )

    current_path = initial["path"]

    while current != goal:

        # Reveal scheduled environment changes.
        while (
            event_index < len(change_schedule)
            and change_schedule[event_index]["reveal_step"]
            <= moves_completed
        ):
            obstacle = change_schedule[event_index]["obstacle"]

            if (
                obstacle != current
                and obstacle != goal
                and obstacle not in grid.obstacles
            ):
                grid.add_obstacle(obstacle)
                revealed_obstacles.append(obstacle)
                changes_revealed += 1

            event_index += 1

        # Check whether the remaining route became invalid.
        route_blocked = any(
            cell in grid.obstacles
            for cell in current_path[1:]
        )

        if route_blocked:
            replan = run_search(current)

            replans += 1
            replanning_nodes_expanded += replan["nodes_expanded"]
            replanning_time += replan["planning_time"]

            if not replan["success"]:
                return make_result(
                    algorithm=algorithm,
                    weight=(
                        weight
                        if algorithm == "weighted_astar"
                        else None
                    ),
                    success=False,
                    traveled_path=traveled_path,
                    initial_nodes_expanded=initial_nodes_expanded,
                    replanning_nodes_expanded=(
                        replanning_nodes_expanded
                    ),
                    initial_planning_time=initial_planning_time,
                    replanning_time=replanning_time,
                    replans=replans,
                    changes=changes_revealed,
                    revealed_obstacles=revealed_obstacles,
                )

            current_path = replan["path"]

        if len(current_path) < 2:
            break

        next_position = current_path[1]

        if next_position in grid.obstacles:
            break

        current = next_position
        traveled_path.append(current)

        moves_completed += 1

        # Continue following the existing planned route.
        current_path = current_path[1:]

    return make_result(
        algorithm=algorithm,
        weight=(
            weight
            if algorithm == "weighted_astar"
            else None
        ),
        success=current == goal,
        traveled_path=traveled_path,
        initial_nodes_expanded=initial_nodes_expanded,
        replanning_nodes_expanded=replanning_nodes_expanded,
        initial_planning_time=initial_planning_time,
        replanning_time=replanning_time,
        replans=replans,
        changes=changes_revealed,
        revealed_obstacles=revealed_obstacles,
    )


def run_dstar_lite(
    grid,
    start,
    goal,
    change_schedule,
):
    """
    Run D* Lite using the same environmental changes while
    preserving incremental search information.
    """

    planner = DStarLite(grid, start, goal)

    initial = planner.plan()

    initial_nodes_expanded = initial["nodes_expanded"]
    initial_planning_time = initial["planning_time"]

    replanning_nodes_expanded = 0
    replanning_time = 0.0
    replans = 0

    changes_revealed = 0
    revealed_obstacles = []

    current = start
    traveled_path = [current]

    moves_completed = 0
    event_index = 0

    if not initial["success"]:
        return make_result(
            algorithm="dstar_lite",
            weight=None,
            success=False,
            traveled_path=traveled_path,
            initial_nodes_expanded=initial_nodes_expanded,
            replanning_nodes_expanded=0,
            initial_planning_time=initial_planning_time,
            replanning_time=0.0,
            replans=0,
            changes=0,
            revealed_obstacles=[],
        )

    current_path = initial["path"]

    while current != goal:

        environment_changed = False

        # Apply the exact same scheduled changes.
        while (
            event_index < len(change_schedule)
            and change_schedule[event_index]["reveal_step"]
            <= moves_completed
        ):
            obstacle = change_schedule[event_index]["obstacle"]

            if (
                obstacle != current
                and obstacle != goal
                and obstacle not in grid.obstacles
            ):
                planner.add_obstacle(obstacle)

                revealed_obstacles.append(obstacle)
                changes_revealed += 1
                environment_changed = True

            event_index += 1

        if environment_changed:
            start_time = time.perf_counter()

            replan = planner.replan()

            elapsed = time.perf_counter() - start_time

            replans += 1

            replanning_nodes_expanded += replan[
                "nodes_expanded"
            ]

            replanning_time += elapsed

            if not replan["success"]:
                return make_result(
                    algorithm="dstar_lite",
                    weight=None,
                    success=False,
                    traveled_path=traveled_path,
                    initial_nodes_expanded=initial_nodes_expanded,
                    replanning_nodes_expanded=(
                        replanning_nodes_expanded
                    ),
                    initial_planning_time=initial_planning_time,
                    replanning_time=replanning_time,
                    replans=replans,
                    changes=changes_revealed,
                    revealed_obstacles=revealed_obstacles,
                )

            current_path = replan["path"]

        if len(current_path) < 2:
            break

        next_position = current_path[1]

        if next_position in grid.obstacles:
            break

        current = next_position
        traveled_path.append(current)

        moves_completed += 1

        planner.move_start(current)

        # Update the start while preserving D* Lite state.
        movement_start_time = time.perf_counter()
        movement_update = planner.replan()
        movement_elapsed = time.perf_counter() - movement_start_time

        replanning_time += movement_elapsed
        replanning_nodes_expanded += movement_update[
            "nodes_expanded"
        ]

        if not movement_update["success"]:
            break

        current_path = movement_update["path"]

    return make_result(
        algorithm="dstar_lite",
        weight=None,
        success=current == goal,
        traveled_path=traveled_path,
        initial_nodes_expanded=initial_nodes_expanded,
        replanning_nodes_expanded=replanning_nodes_expanded,
        initial_planning_time=initial_planning_time,
        replanning_time=replanning_time,
        replans=replans,
        changes=changes_revealed,
        revealed_obstacles=revealed_obstacles,
    )


def compare_algorithms(
    base_grid,
    start,
    goal,
    number_of_changes=2,
    seed=42,
    weight=1.5,
):
    """
    Compare A*, Weighted A*, and D* Lite on identical copies
    of the same environment with one shared change schedule.
    """

    change_schedule = generate_change_schedule(
        base_grid=base_grid,
        start=start,
        goal=goal,
        number_of_changes=number_of_changes,
        seed=seed,
    )

    astar_grid = copy.deepcopy(base_grid)
    weighted_grid = copy.deepcopy(base_grid)
    dstar_grid = copy.deepcopy(base_grid)

    astar_result = run_repeated_search(
        grid=astar_grid,
        start=start,
        goal=goal,
        change_schedule=change_schedule,
        algorithm="astar",
    )

    weighted_result = run_repeated_search(
        grid=weighted_grid,
        start=start,
        goal=goal,
        change_schedule=change_schedule,
        algorithm="weighted_astar",
        weight=weight,
    )

    dstar_result = run_dstar_lite(
        grid=dstar_grid,
        start=start,
        goal=goal,
        change_schedule=change_schedule,
    )

    return [
        astar_result,
        weighted_result,
        dstar_result,
    ]