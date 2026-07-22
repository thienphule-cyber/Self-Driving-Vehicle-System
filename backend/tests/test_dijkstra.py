# test_dijkstra.py
# Unit tests for Dijkstra's algorithm (core/planning/dijkstra.py).

import pytest

from core.planning import dijkstra
from core.planning.grid_map import GridMap
from core.world import World, Obstacle


@pytest.fixture
def open_world():
    world = World()
    world.obstacles = []
    world.bounds = {"min_x": -5.0, "max_x": 5.0, "min_y": -5.0, "max_y": 5.0}
    return world


class TestBasicPlanning:
    def test_finds_a_path_in_open_space(self, open_world):
        grid_map = GridMap(open_world, cell_size=0.5)

        result = dijkstra.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.success is True
        assert result.algorithm == "dijkstra"
        assert len(result.path) >= 2

    def test_path_starts_near_start_and_ends_near_goal(self, open_world):
        grid_map = GridMap(open_world, cell_size=0.5)

        result = dijkstra.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        first_point = result.path[0]
        last_point = result.path[-1]

        assert first_point[0] == pytest.approx(-3.0, abs=0.5)
        assert last_point[0] == pytest.approx(3.0, abs=0.5)

    def test_reports_positive_planning_time(self, open_world):
        grid_map = GridMap(open_world, cell_size=0.5)

        result = dijkstra.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.planning_time_seconds >= 0.0

    def test_explores_at_least_one_node(self, open_world):
        grid_map = GridMap(open_world, cell_size=0.5)

        result = dijkstra.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.nodes_explored > 0

    def test_path_length_is_positive_for_nontrivial_path(self, open_world):
        grid_map = GridMap(open_world, cell_size=0.5)

        result = dijkstra.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.path_length_meters > 0.0


class TestUnreachableGoal:
    def test_fails_when_start_is_inside_an_obstacle(self, open_world):
        open_world.obstacles = [Obstacle(type="circle", x=0.0, y=0.0, radius=1.0)]
        grid_map = GridMap(open_world, cell_size=0.5)

        result = dijkstra.plan(grid_map, start=(0.0, 0.0), goal=(3.0, 0.0))

        assert result.success is False

    def test_fails_when_goal_is_inside_an_obstacle(self, open_world):
        open_world.obstacles = [Obstacle(type="circle", x=3.0, y=0.0, radius=1.0)]
        grid_map = GridMap(open_world, cell_size=0.5)

        result = dijkstra.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.success is False

    def test_fails_when_goal_is_fully_enclosed(self, open_world):
        # Surround the goal completely with obstacles so no path can reach it.
        open_world.obstacles = [
            Obstacle(type="rectangle", x=3.0, y=0.0, width=3.0, height=3.0),
        ]
        # Approximate an enclosure by making the obstacle large enough to
        # cover the goal's immediate surroundings within grid resolution.
        grid_map = GridMap(open_world, cell_size=0.5)

        result = dijkstra.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.success is False


class TestSameStartAndGoal:
    def test_start_equal_to_goal_returns_trivial_path(self, open_world):
        grid_map = GridMap(open_world, cell_size=0.5)

        result = dijkstra.plan(grid_map, start=(0.0, 0.0), goal=(0.0, 0.0))

        assert result.success is True
        assert len(result.path) >= 1


class TestObstacleAvoidance:
    def test_path_avoids_a_blocking_obstacle(self, open_world):
        # Obstacle directly between start and goal
        open_world.obstacles = [Obstacle(type="circle", x=0.0, y=0.0, radius=1.0)]
        grid_map = GridMap(open_world, cell_size=0.3)

        result = dijkstra.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.success is True
        # Path should route around the obstacle, not through its center
        for x, y in result.path:
            distance_from_obstacle_center = (x ** 2 + y ** 2) ** 0.5
            assert distance_from_obstacle_center >= 1.0