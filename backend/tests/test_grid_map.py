# test_grid_map.py
# Unit tests for the grid discretization (core/planning/grid_map.py).
# Verifies world<->grid coordinate conversion, occupancy computation from
# obstacles, and neighbor generation.

import pytest

from core.planning.grid_map import GridMap
from core.world import World, Obstacle


@pytest.fixture
def empty_world():
    world = World()
    world.obstacles = []
    world.bounds = {"min_x": -5.0, "max_x": 5.0, "min_y": -5.0, "max_y": 5.0}
    return world


class TestCoordinateConversion:
    def test_world_to_grid_and_back_round_trips_near_original(self, empty_world):
        grid_map = GridMap(empty_world, cell_size=0.5)

        cell = grid_map.world_to_grid(1.2, -2.3)
        recovered_x, recovered_y = grid_map.grid_to_world(cell)

        # Round trip won't be exact (cell center vs original point), but
        # should be within one cell size.
        assert abs(recovered_x - 1.2) <= 0.5
        assert abs(recovered_y - (-2.3)) <= 0.5

    def test_origin_maps_to_a_valid_cell(self, empty_world):
        grid_map = GridMap(empty_world, cell_size=0.5)

        cell = grid_map.world_to_grid(0.0, 0.0)
        assert grid_map.is_within_bounds(cell)


class TestBounds:
    def test_grid_dimensions_match_world_bounds(self, empty_world):
        grid_map = GridMap(empty_world, cell_size=1.0)

        # World is 10x10 meters, cell size 1.0 -> 10x10 grid
        assert grid_map.width_cells == 10
        assert grid_map.height_cells == 10

    def test_cell_outside_grid_is_not_within_bounds(self, empty_world):
        grid_map = GridMap(empty_world, cell_size=0.5)

        assert grid_map.is_within_bounds((-1, 0)) is False
        assert grid_map.is_within_bounds((grid_map.width_cells, 0)) is False


class TestOccupancy:
    def test_free_grid_has_no_occupied_cells(self, empty_world):
        grid_map = GridMap(empty_world, cell_size=0.5)

        for col in range(grid_map.width_cells):
            for row in range(grid_map.height_cells):
                assert grid_map.is_free((col, row))

    def test_circle_obstacle_blocks_cells_near_its_center(self, empty_world):
        empty_world.obstacles = [Obstacle(type="circle", x=0.0, y=0.0, radius=0.5)]
        grid_map = GridMap(empty_world, cell_size=0.2)

        center_cell = grid_map.world_to_grid(0.0, 0.0)
        assert grid_map.is_free(center_cell) is False

    def test_circle_obstacle_does_not_block_far_cells(self, empty_world):
        empty_world.obstacles = [Obstacle(type="circle", x=0.0, y=0.0, radius=0.3)]
        grid_map = GridMap(empty_world, cell_size=0.2)

        far_cell = grid_map.world_to_grid(4.0, 4.0)
        assert grid_map.is_free(far_cell) is True

    def test_rectangle_obstacle_blocks_cells_inside_it(self, empty_world):
        empty_world.obstacles = [
            Obstacle(type="rectangle", x=1.0, y=1.0, width=1.0, height=1.0)
        ]
        grid_map = GridMap(empty_world, cell_size=0.2)

        inside_cell = grid_map.world_to_grid(1.0, 1.0)
        assert grid_map.is_free(inside_cell) is False

    def test_safety_margin_expands_blocked_area(self, empty_world):
        # A cell just outside the raw obstacle radius should still be
        # blocked due to PLANNING_SAFETY_MARGIN inflation.
        empty_world.obstacles = [Obstacle(type="circle", x=0.0, y=0.0, radius=0.1)]
        grid_map = GridMap(empty_world, cell_size=0.05)

        # Slightly beyond the raw radius (0.1) but within radius + margin
        near_edge_cell = grid_map.world_to_grid(0.15, 0.0)
        assert grid_map.is_free(near_edge_cell) is False


class TestNeighbors:
    def test_free_cell_has_up_to_eight_neighbors_in_open_space(self, empty_world):
        grid_map = GridMap(empty_world, cell_size=0.5)

        center_cell = grid_map.world_to_grid(0.0, 0.0)
        neighbors = list(grid_map.neighbors(center_cell))

        assert len(neighbors) == 8

    def test_occupied_neighbor_is_excluded(self, empty_world):
        empty_world.obstacles = [Obstacle(type="circle", x=0.5, y=0.0, radius=0.4)]
        grid_map = GridMap(empty_world, cell_size=0.5)

        center_cell = grid_map.world_to_grid(0.0, 0.0)
        neighbor_cells = [cell for cell, _ in grid_map.neighbors(center_cell)]

        blocked_cell = grid_map.world_to_grid(0.5, 0.0)
        assert blocked_cell not in neighbor_cells

    def test_diagonal_neighbor_cost_is_larger_than_orthogonal(self, empty_world):
        grid_map = GridMap(empty_world, cell_size=0.5)

        center_cell = grid_map.world_to_grid(0.0, 0.0)
        col, row = center_cell

        costs = {cell: cost for cell, cost in grid_map.neighbors(center_cell)}

        orthogonal_cost = costs.get((col + 1, row))
        diagonal_cost = costs.get((col + 1, row + 1))

        assert orthogonal_cost == pytest.approx(1.0)
        assert diagonal_cost == pytest.approx(1.4142, abs=1e-3)

    def test_edge_cell_has_fewer_neighbors(self, empty_world):
        grid_map = GridMap(empty_world, cell_size=0.5)

        corner_cell = (0, 0)  # Bottom-left corner of the grid
        neighbors = list(grid_map.neighbors(corner_cell))

        assert len(neighbors) == 3  # Only right, up, and up-right are in bounds