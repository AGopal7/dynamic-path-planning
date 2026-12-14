import random


class Grid:
    """
    2D grid environment for path-planning experiments.

    Cells are represented as (row, column) tuples.
    Movement is allowed in four directions:
    up, down, left, and right.
    """

    def __init__(self, width, height):
        self.width = width
        self.height = height
        self.obstacles = set()

    def in_bounds(self, position):
        """Return True if position is inside the grid."""
        row, col = position
        return 0 <= row < self.height and 0 <= col < self.width

    def passable(self, position):
        """Return True if position is not an obstacle."""
        return position not in self.obstacles

    def neighbors(self, position):
        """Return valid four-directional neighbors."""
        row, col = position

        candidates = [
            (row - 1, col),
            (row + 1, col),
            (row, col - 1),
            (row, col + 1),
        ]

        return [
            position
            for position in candidates
            if self.in_bounds(position) and self.passable(position)
        ]

    def add_obstacle(self, position):
        """Add one obstacle to the grid."""
        if self.in_bounds(position):
            self.obstacles.add(position)

    def remove_obstacle(self, position):
        """Remove an obstacle if it exists."""
        self.obstacles.discard(position)

    def generate_random_obstacles(
        self,
        density,
        start=None,
        goal=None,
        seed=None,
    ):
        """
        Generate reproducible random obstacles.

        density:
            Fraction of grid cells that should be obstacles.

        start and goal:
            Protected positions that cannot become obstacles.

        seed:
            Random seed used to reproduce the same environment.
        """
        rng = random.Random(seed)

        protected = {start, goal}
        protected.discard(None)

        available_cells = [
            (row, col)
            for row in range(self.height)
            for col in range(self.width)
            if (row, col) not in protected
        ]

        number_of_obstacles = int(
            self.width * self.height * density
        )

        number_of_obstacles = min(
            number_of_obstacles,
            len(available_cells),
        )

        self.obstacles = set(
            rng.sample(available_cells, number_of_obstacles)
        )

    def obstacle_count(self):
        """Return the number of obstacles."""
        return len(self.obstacles)
