# test_a_star.py
# Unit tests for A* (core/planning/a_star.py).
# Since A* and Dijkstra share the same grid and both guarantee shortest
# paths on a uniform grid with a consistent heuristic, several tests
# mirror test_dijkstra.py, plus tests specifically comparing the two.

import pytest

from core.planning import a_star, dijkstra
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

        result = a_star.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.success is True
        assert result.algorithm == "a_star"
        assert len(result.path) >= 2

    def test_path_starts_near_start_and_ends_near_goal(self, open_world):
        grid_map = GridMap(open_world, cell_size=0.5)

        result = a_star.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.path[0][0] == pytest.approx(-3.0, abs=0.5)
        assert result.path[-1][0] == pytest.approx(3.0, abs=0.5)


class TestUnreachableGoal:
    def test_fails_when_start_is_inside_an_obstacle(self, open_world):
        open_world.obstacles = [Obstacle(type="circle", x=0.0, y=0.0, radius=1.0)]
        grid_map = GridMap(open_world, cell_size=0.5)

        result = a_star.plan(grid_map, start=(0.0, 0.0), goal=(3.0, 0.0))

        assert result.success is False

    def test_fails_when_goal_is_inside_an_obstacle(self, open_world):
        open_world.obstacles = [Obstacle(type="circle", x=3.0, y=0.0, radius=1.0)]
        grid_map = GridMap(open_world, cell_size=0.5)

        result = a_star.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.success is False


class TestSameStartAndGoal:
    def test_start_equal_to_goal_returns_trivial_path(self, open_world):
        grid_map = GridMap(open_world, cell_size=0.5)

        result = a_star.plan(grid_map, start=(0.0, 0.0), goal=(0.0, 0.0))

        assert result.success is True
        assert len(result.path) >= 1


class TestObstacleAvoidance:
    def test_path_avoids_a_blocking_obstacle(self, open_world):
        open_world.obstacles = [Obstacle(type="circle", x=0.0, y=0.0, radius=1.0)]
        grid_map = GridMap(open_world, cell_size=0.3)

        result = a_star.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.success is True
        for x, y in result.path:
            distance_from_obstacle_center = (x ** 2 + y ** 2) ** 0.5
            assert distance_from_obstacle_center >= 1.0


class TestComparisonWithDijkstra:
    def test_a_star_and_dijkstra_find_paths_of_equal_length(self, open_world):
        # On a uniform grid with a consistent heuristic, A* and Dijkstra
        # must both find the shortest path - their path lengths should
        # match even if node exploration differs.
        open_world.obstacles = [Obstacle(type="circle", x=0.0, y=0.0, radius=1.0)]
        grid_map = GridMap(open_world, cell_size=0.3)

        dijkstra_result = dijkstra.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))
        a_star_result = a_star.plan(grid_map, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert dijkstra_result.success and a_star_result.success
        assert a_star_result.path_length_meters == pytest.approx(
            dijkstra_result.path_length_meters, abs=0.05
        )

    def test_a_star_explores_no_more_nodes_than_dijkstra(self, open_world):
        # A*'s heuristic should guide it toward the goal, meaning it should
        # never need to explore more nodes than Dijkstra's unguided search.
        open_world.obstacles = [Obstacle(type="circle", x=0.0, y=0.0, radius=1.0)]
        grid_map = GridMap(open_world, cell_size=0.3)

        dijkstra_result = dijkstra.plan(grid_map, start=(-4.0, -4.0), goal=(4.0, 4.0))
        a_star_result = a_star.plan(grid_map, start=(-4.0, -4.0), goal=(4.0, 4.0))

        assert a_star_result.nodes_explored <= dijkstra_result.nodes_explored