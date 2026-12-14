import csv
import os

from grid import Grid
from astar import astar
from simulation import compare_algorithms


def create_valid_grid(size, density, seed):
    """
    Create a reproducible grid that has a valid initial
    route from the top-left corner to the bottom-right corner.
    """
    start = (0, 0)
    goal = (size - 1, size - 1)

    grid = Grid(size, size)

    grid.generate_random_obstacles(
        density=density,
        start=start,
        goal=goal,
        seed=seed,
    )

    result = astar(grid, start, goal)

    if not result["success"]:
        return None

    return grid


def run_experiments(
    grid_sizes,
    obstacle_densities,
    change_counts,
    seeds,
    weights,
    output_file,
):
    """
    Run experiments across many generated environments.
    """

    rows = []

    total_scenarios = (
        len(grid_sizes)
        * len(obstacle_densities)
        * len(change_counts)
        * len(seeds)
    )

    scenario_number = 0

    for size in grid_sizes:

        for density in obstacle_densities:

            for changes in change_counts:

                for seed in seeds:

                    scenario_number += 1

                    print(
                        f"Scenario {scenario_number}/"
                        f"{total_scenarios}: "
                        f"size={size}, "
                        f"density={density}, "
                        f"changes={changes}, "
                        f"seed={seed}"
                    )

                    grid = create_valid_grid(
                        size=size,
                        density=density,
                        seed=seed,
                    )

                    if grid is None:
                        print("  Skipped: no initial path")
                        continue

                    start = (0, 0)
                    goal = (size - 1, size - 1)

                    # A* and D* Lite only need to run once
                    # for each base scenario.
                    base_results = compare_algorithms(
                        base_grid=grid,
                        start=start,
                        goal=goal,
                        number_of_changes=changes,
                        seed=seed,
                        weight=1.5,
                    )

                    # Keep A* and D* Lite from the base run.
                    selected_results = [
                        base_results[0],
                        base_results[2],
                    ]

                    # Run Weighted A* separately for each weight.
                    for weight in weights:

                        weighted_results = compare_algorithms(
                            base_grid=grid,
                            start=start,
                            goal=goal,
                            number_of_changes=changes,
                            seed=seed,
                            weight=weight,
                        )

                        weighted_result = weighted_results[1]

                        selected_results.append(
                            weighted_result
                        )

                    for result in selected_results:

                        row = {
                            "grid_size": size,
                            "obstacle_density": density,
                            "changes_requested": changes,
                            "seed": seed,
                            "algorithm": result["algorithm"],
                            "weight": result["weight"],
                            "success": result["success"],
                            "path_cost": result["path_cost"],
                            "nodes_expanded": (
                                result["nodes_expanded"]
                            ),
                            "initial_nodes_expanded": (
                                result[
                                    "initial_nodes_expanded"
                                ]
                            ),
                            "replanning_nodes_expanded": (
                                result[
                                    "replanning_nodes_expanded"
                                ]
                            ),
                            "initial_planning_time": (
                                result[
                                    "initial_planning_time"
                                ]
                            ),
                            "replanning_time": (
                                result["replanning_time"]
                            ),
                            "replans": result["replans"],
                            "changes_observed": (
                                result["changes"]
                            ),
                        }

                        rows.append(row)

    os.makedirs(
        os.path.dirname(output_file),
        exist_ok=True,
    )

    fieldnames = [
        "grid_size",
        "obstacle_density",
        "changes_requested",
        "seed",
        "algorithm",
        "weight",
        "success",
        "path_cost",
        "nodes_expanded",
        "initial_nodes_expanded",
        "replanning_nodes_expanded",
        "initial_planning_time",
        "replanning_time",
        "replans",
        "changes_observed",
    ]

    with open(
        output_file,
        "w",
        newline="",
        encoding="utf-8",
    ) as csvfile:

        writer = csv.DictWriter(
            csvfile,
            fieldnames=fieldnames,
        )

        writer.writeheader()
        writer.writerows(rows)

    print()
    print("Experiments complete.")
    print(f"Rows saved: {len(rows)}")
    print(f"Output: {output_file}")

if __name__ == "__main__":

    # MEDIUM-SCALE TEST BATCH
    # This checks multiple grid sizes, densities,
    # change frequencies, seeds, and Weighted A* weights
    # before the final full experiment.

    grid_sizes = [
        20,
        50,
    ]

    obstacle_densities = [
        0.10,
        0.20,
    ]

    change_counts = [
        0,
        2,
        5,
    ]

    seeds = [
        1,
        2,
        3,
        4,
        5,
    ]

    weights = [
        1.25,
        1.5,
        2.0,
    ]

    run_experiments(
        grid_sizes=grid_sizes,
        obstacle_densities=obstacle_densities,
        change_counts=change_counts,
        seeds=seeds,
        weights=weights,
        output_file="results/medium_results.csv",
    )
