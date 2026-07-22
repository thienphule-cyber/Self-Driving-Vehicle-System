# grid_map.py
# Discretizes the continuous World (circle/rectangle obstacles + bounds)
# into a uniform occupancy grid, used by Dijkstra and A* (which operate on
# graphs, not continuous space). RRT does NOT use this - it samples and
# collision-checks directly against the World's continuous geometry.

import math
from typing import List, Tuple, Iterator

from core.world import World, Obstacle
from core.config import GRID_CELL_SIZE, PLANNING_SAFETY_MARGIN

# 8-connected neighbor offsets: (dx, dy) in grid cell units
NEIGHBOR_OFFSETS = [
    (1, 0), (-1, 0), (0, 1), (0, -1),
    (1, 1), (1, -1), (-1, 1), (-1, -1),
]


class GridMap:
    def __init__(self, world: World, cell_size: float = GRID_CELL_SIZE) -> None:
        self.world = world
        self.cell_size = cell_size
        self.bounds = world.bounds

        self.width_cells = int(math.ceil((self.bounds["max_x"] - self.bounds["min_x"]) / cell_size))
        self.height_cells = int(math.ceil((self.bounds["max_y"] - self.bounds["min_y"]) / cell_size))

        self._occupancy = self._build_occupancy_grid()

    def _build_occupancy_grid(self) -> List[List[bool]]:
        """
        Precomputes which grid cells are occupied (True = blocked) by
        checking each cell center against every obstacle, inflated by
        PLANNING_SAFETY_MARGIN to leave clearance for the vehicle's body.
        """
        grid = [[False for _ in range(self.height_cells)] for _ in range(self.width_cells)]

        for col in range(self.width_cells):
            for row in range(self.height_cells):
                world_x, world_y = self.grid_to_world((col, row))
                if self._is_point_in_any_obstacle(world_x, world_y):
                    grid[col][row] = True

        return grid

    def _is_point_in_any_obstacle(self, x: float, y: float) -> bool:
        for obstacle in self.world.obstacles:
            if self._point_intersects_obstacle(x, y, obstacle):
                return True
        return False

    def _point_intersects_obstacle(self, x: float, y: float, obstacle: Obstacle) -> bool:
        if obstacle.type == "circle":
            distance = math.hypot(x - obstacle.x, y - obstacle.y)
            return distance <= obstacle.radius + PLANNING_SAFETY_MARGIN
        elif obstacle.type == "rectangle":
            half_w = obstacle.width / 2 + PLANNING_SAFETY_MARGIN
            half_h = obstacle.height / 2 + PLANNING_SAFETY_MARGIN
            return (
                obstacle.x - half_w <= x <= obstacle.x + half_w
                and obstacle.y - half_h <= y <= obstacle.y + half_h
            )
        return False

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        col = int((x - self.bounds["min_x"]) / self.cell_size)
        row = int((y - self.bounds["min_y"]) / self.cell_size)
        return col, row

    def grid_to_world(self, cell: Tuple[int, int]) -> Tuple[float, float]:
        col, row = cell
        x = self.bounds["min_x"] + (col + 0.5) * self.cell_size
        y = self.bounds["min_y"] + (row + 0.5) * self.cell_size
        return x, y

    def is_within_bounds(self, cell: Tuple[int, int]) -> bool:
        col, row = cell
        return 0 <= col < self.width_cells and 0 <= row < self.height_cells

    def is_free(self, cell: Tuple[int, int]) -> bool:
        if not self.is_within_bounds(cell):
            return False
        col, row = cell
        return not self._occupancy[col][row]

    def neighbors(self, cell: Tuple[int, int]) -> Iterator[Tuple[Tuple[int, int], float]]:
        """
        Yields (neighbor_cell, step_cost) pairs for all free, in-bounds
        8-connected neighbors. Diagonal moves cost sqrt(2) times as much
        as orthogonal moves, matching true Euclidean distance.
        """
        col, row = cell
        for dx, dy in NEIGHBOR_OFFSETS:
            neighbor = (col + dx, row + dy)
            if self.is_within_bounds(neighbor) and self.is_free(neighbor):
                step_cost = math.sqrt(2) if dx != 0 and dy != 0 else 1.0
                yield neighbor, step_cost

    def nearest_free_cell(self, x: float, y: float) -> Tuple[int, int]:
        """
        Returns the grid cell for the given world coordinates, or the
        occupancy status. Callers (e.g. the API layer) should check
        is_free() themselves if start/goal validity matters.
        """
        return self.world_to_grid(x, y)