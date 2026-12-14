# Dynamic Path Planning for an Autonomous Delivery Agent

**Author:** Athulya Gopal

## Project Overview

This project investigates dynamic path planning for an autonomous delivery agent operating in a changing two-dimensional grid environment.

The objective is to compare three search algorithms:

1. A*
2. Weighted A*
3. D* Lite

The project evaluates path quality, search effort, and replanning performance when obstacles are introduced during navigation.

## Research Question

How do A*, Weighted A*, and D* Lite compare in terms of path quality, search effort, and replanning efficiency when an autonomous delivery agent encounters environmental changes?

## Algorithms

### A*

A* uses the evaluation function:

f(n) = g(n) + h(n)

It uses Manhattan distance as the heuristic and performs a new search when an obstacle blocks its current route.

### Weighted A*

Weighted A* uses:

f(n) = g(n) + w * h(n)

where w > 1.

The experiments evaluate weights of 1.25, 1.5, and 2.0 to investigate the trade-off between search effort and path quality.

### D* Lite

D* Lite is an incremental heuristic search algorithm.

It maintains search information between planning operations and updates its route when environmental changes are discovered.

## Environment

The environment is represented as a two-dimensional grid.

- Movement is allowed in four directions.
- Each movement has a cost of 1.
- Obstacles block traversal.
- The start is the top-left cell.
- The goal is the bottom-right cell.
- Random seeds provide reproducible grid generation.

## Experimental Setup

The experiments use:

- Grid sizes: 20×20 and 50×50
- Obstacle densities: 10% and 20%
- Environmental changes requested: 0, 2, and 5
- Random seeds: 1 through 5
- Weighted A* weights: 1.25, 1.5, and 2.0

The experiment runner skips generated grids that do not have a valid initial route.

The updated experiment batch produced 270 recorded results across 54 valid scenarios.

## Evaluation Metrics

The following metrics are recorded:

- Path cost
- Nodes expanded
- Initial planning time
- Replanning time
- Number of replanning events
- Number of observed environmental changes
- Success rate

## Main Results

The updated experiment batch produced the following average path costs:

| Algorithm | Average Path Cost |
|---|---:|
| A* | 71.33 |
| D* Lite | 71.33 |
| Weighted A* (1.25) | 73.22 |
| Weighted A* (1.5) | 75.22 |
| Weighted A* (2.0) | 77.19 |

Average total node expansions:

| Algorithm | Average Nodes Expanded |
|---|---:|
| A* | 2777.87 |
| D* Lite | 1046.96 |
| Weighted A* (1.25) | 313.52 |
| Weighted A* (1.5) | 257.22 |
| Weighted A* (2.0) | 238.94 |

The results indicate that increasing the Weighted A* heuristic weight reduces search effort but generally increases path cost.

D* Lite demonstrates relatively stable node-expansion counts as environmental changes increase.

## Installation

Install the required dependency:

    python -m pip install -r requirements.txt

## Running Experiments

From the project root:

    python experiments.py

The experiment runner writes its default output to:

    results/medium_results.csv

Final Report Dataset
The final report uses results/updated_results.csv, which contains
270 algorithm runs across 54 valid initial scenarios.

The command python experiments.py currently writes to
results/medium_results.csv. The included updated_results.csv
is the dataset used to calculate the results reported in the paper.
Exact reproduction of the final dataset has not yet been verified.

## Generating Graphs

Run:

    python analysis.py

This generates four figures:

- figures/average_path_cost.png
- figures/average_nodes_expanded.png
- figures/average_replanning_nodes.png
- figures/average_replanning_time.png

## Running Tests

Run:

    python -m unittest discover -s tests -v

"The current automated test suite contains seven tests covering basic pathfinding, obstacle avoidance, D Lite replanning, consecutive obstacle changes, agent movement, and Weighted A weight validation. All seven tests passed."**

## Limitations

1. Generated grids without an initial valid path are excluded from the experiments.
2. The experiments use only four-directional movement with uniform movement costs.
3. The evaluated grid sizes are limited to 20×20 and 50×50.
4. The results are based on five random seeds per configuration.
5. D* Lite performs movement-related updates that repeated A* and Weighted A* do not perform.
6. The recorded D* Lite replanning time includes movement-related maintenance, so runtime comparisons are not strictly equivalent.
7. The reported success rate applies only to the evaluated scenarios.

## Conclusion

The experiments demonstrate trade-offs between path quality, search effort, and replanning performance.

A* and D* Lite achieved identical average path costs in the evaluated scenarios.

Weighted A* reduced search effort and recorded lower planning times but produced longer paths as the heuristic weight increased.

D* Lite substantially reduced replanning node expansions compared with repeated A*, although its measured runtime included additional maintenance overhead.

These findings illustrate that the most suitable path-planning strategy depends on whether the application prioritizes shortest paths, search effort, or execution time.

## References

1. Koenig, S., and Likhachev, M. (2002). D* Lite. Proceedings of AAAI.
2. Pohl, I. (1970). Heuristic Search Viewed as Path Finding in a Graph. Artificial Intelligence.