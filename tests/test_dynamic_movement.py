import unittest
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from grid import Grid
from astar import astar
from dstar_lite import DStarLite


class TestDynamicMovement(unittest.TestCase):

    def test_multiple_obstacles_and_movement(self):
        grid = Grid(10, 10)
        start = (0, 0)
        goal = (9, 9)

        planner = DStarLite(grid, start, goal)

        initial = planner.plan()
        self.assertTrue(initial["success"])

        current = initial["path"][1]
        planner.move_start(current)

        for change in range(2):
            before = planner.plan()
            self.assertTrue(before["success"])

            blocked = before["path"][2]
            planner.add_obstacle(blocked)

            updated = planner.replan()
            expected = astar(grid, current, goal)

            print(
                "Change:", change + 1,
                "| Blocked:", blocked,
                "| D* Lite cost:", updated["path_cost"],
                "| A* cost:", expected["path_cost"],
            )

            self.assertEqual(
                updated["success"],
                expected["success"],
            )
            self.assertEqual(
                updated["path_cost"],
                expected["path_cost"],
            )
            self.assertNotIn(blocked, updated["path"])

            current = updated["path"][1]
            planner.move_start(current)


if __name__ == "__main__":
    unittest.main()
    