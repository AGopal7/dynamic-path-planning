import csv
from collections import defaultdict
from statistics import mean
from pathlib import Path

import matplotlib.pyplot as plt


ROOT = Path(__file__).resolve().parent
RESULTS_FILE = ROOT / "results" / "updated_results.csv"
FIGURES_DIR = ROOT / "figures"

FIGURES_DIR.mkdir(exist_ok=True)

with RESULTS_FILE.open(newline="") as f:
    rows = list(csv.DictReader(f))

groups = defaultdict(list)

for row in rows:
    algorithm = row["algorithm"]

    if algorithm == "weighted_astar":
        name = "Weighted A* (" + row["weight"] + ")"
    elif algorithm == "astar":
        name = "A*"
    else:
        name = "D* Lite"

    groups[name].append(row)


order = [
    "A*",
    "D* Lite",
    "Weighted A* (1.25)",
    "Weighted A* (1.5)",
    "Weighted A* (2.0)",
]


def create_graph(column, title, filename):
    values = [
        mean(float(row[column]) for row in groups[name])
        for name in order
    ]

    plt.figure(figsize=(10, 5))
    bars = plt.bar(order, values)

    plt.title(title)
    plt.ylabel(title)
    plt.xticks(rotation=20, ha="right")

    for bar, value in zip(bars, values):
        plt.text(
            bar.get_x() + bar.get_width() / 2,
            bar.get_height(),
            "{:.1f}".format(value),
            ha="center",
            va="bottom",
        )

    plt.tight_layout()
    output_path = FIGURES_DIR / filename
    plt.savefig(output_path, dpi=300)
    plt.close()

    print("Created:", output_path)


create_graph(
    "path_cost",
    "Average Path Cost",
    "average_path_cost.png",
)

create_graph(
    "nodes_expanded",
    "Average Nodes Expanded",
    "average_nodes_expanded.png",
)

print("PASS: Both graphs generated successfully.")

# Dynamic replanning analysis
dynamic_groups = defaultdict(list)

for row in rows:
    if int(row["changes_requested"]) == 0:
        continue

    algorithm = row["algorithm"]

    if algorithm == "weighted_astar":
        name = "Weighted A* (" + row["weight"] + ")"
    elif algorithm == "astar":
        name = "A*"
    else:
        name = "D* Lite"

    dynamic_groups[name].append(row)


def create_dynamic_graph(column, title, filename, multiplier=1):
    values = [
        mean(
            float(row[column]) * multiplier
            for row in dynamic_groups[name]
        )
        for name in order
    ]

    plt.figure(figsize=(10, 5))
    bars = plt.bar(order, values)

    plt.title(title)
    plt.ylabel(title)
    plt.xticks(rotation=20, ha="right")

    for bar, value in zip(bars, values):
        plt.text(
            bar.get_x() + bar.get_width() / 2,
            bar.get_height(),
            "{:.2f}".format(value),
            ha="center",
            va="bottom",
        )

    plt.tight_layout()
    output_path = FIGURES_DIR / filename
    plt.savefig(output_path, dpi=300)
    plt.close()

    print("Created:", output_path)


create_dynamic_graph(
    "replanning_nodes_expanded",
    "Average Replanning Nodes Expanded",
    "average_replanning_nodes.png",
)

create_dynamic_graph(
    "replanning_time",
    "Average Replanning Time (ms)",
    "average_replanning_time.png",
    multiplier=1000,
)

print("PASS: Dynamic replanning graphs generated successfully.")