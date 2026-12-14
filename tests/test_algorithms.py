import unittest
import sys
from pathlib import Path

# Allow imports from the project root.
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from grid import Grid
from astar import astar
from weighted_astar import weighted_astar
from dstar_lite import DStarLite


class TestPathPlanning(unittest.TestCase):

    def setUp(self):
        self.grid = Grid(5, 5)
        self.start = (0, 0)
        self.goal = (4, 4)

    def check_valid_path(self, path, grid):
        self.assertTrue(path)
        self.assertEqual(path[0], self.start)
        self.assertEqual(path[-1], self.goal)

        for position in path:
            self.assertTrue(grid.in_bounds(position))
            self.assertTrue(grid.passable(position))

        for a, b in zip(path, path[1:]):
            distance = (
                abs(a[0] - b[0])
                + abs(a[1] - b[1])
            )
            self.assertEqual(distance, 1)

    def test_astar_basic(self):
        result = astar(self.grid, self.start, self.goal)

        self.assertTrue(result["success"])
        self.assertEqual(result["path_cost"], 8)
        self.check_valid_path(result["path"], self.grid)

    def test_weighted_astar_basic(self):
        result = weighted_astar(
            self.grid,
            self.start,
            self.goal,
            weight=1.5,
        )

        self.assertTrue(result["success"])
        self.assertEqual(result["path_cost"], 8)
        self.check_valid_path(result["path"], self.grid)

    def test_dstar_lite_basic(self):
        planner = DStarLite(
            self.grid,
            self.start,
            self.goal,
        )

        result = planner.plan()

        self.assertTrue(result["success"])
        self.assertEqual(result["path_cost"], 8)
        self.check_valid_path(result["path"], self.grid)

    def test_obstacle_avoidance(self):
        self.grid.add_obstacle((0, 1))
        self.grid.add_obstacle((1, 1))

        result = astar(self.grid, self.start, self.goal)

        self.assertTrue(result["success"])
        self.check_valid_path(result["path"], self.grid)

    def test_dstar_replanning(self):
        planner = DStarLite(
            self.grid,
            self.start,
            self.goal,
        )

        initial = planner.plan()
        self.assertTrue(initial["success"])

        blocked_cell = initial["path"][2]
        planner.add_obstacle(blocked_cell)

        updated = planner.replan()

        self.assertTrue(updated["success"])
        self.assertNotIn(blocked_cell, updated["path"])
        self.check_valid_path(updated["path"], self.grid)

    def test_weight_validation(self):
        with self.assertRaises(ValueError):
            weighted_astar(
                self.grid,
                self.start,
                self.goal,
                weight=0.5,
            )


if __name__ == "__main__":
    unittest.main()
    