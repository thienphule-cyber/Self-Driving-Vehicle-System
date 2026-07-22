# test_rrt.py
# Unit tests for RRT (core/planning/rrt.py).
# RRT is a randomized algorithm, so tests use a fixed random seed where
# exact reproducibility matters, and otherwise assert on general
# properties (success, validity) rather than exact paths.

import random
import pytest

from core.planning import rrt
from core.world import World, Obstacle


@pytest.fixture
def open_world():
    world = World()
    world.obstacles = []
    world.bounds = {"min_x": -5.0, "max_x": 5.0, "min_y": -5.0, "max_y": 5.0}
    return world


class TestBasicPlanning:
    def test_finds_a_path_in_open_space(self, open_world):
        random.seed(1)
        result = rrt.plan(open_world, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.success is True
        assert result.algorithm == "rrt"
        assert len(result.path) >= 2

    def test_path_starts_at_start_and_ends_near_goal(self, open_world):
        random.seed(1)
        result = rrt.plan(open_world, start=(-3.0, 0.0), goal=(3.0, 0.0), goal_tolerance=0.25)

        first_point = result.path[0]
        last_point = result.path[-1]

        assert first_point[0] == pytest.approx(-3.0)
        assert first_point[1] == pytest.approx(0.0)

        distance_to_goal = ((last_point[0] - 3.0) ** 2 + (last_point[1] - 0.0) ** 2) ** 0.5
        assert distance_to_goal <= 0.25

    def test_reports_positive_planning_time(self, open_world):
        random.seed(1)
        result = rrt.plan(open_world, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.planning_time_seconds >= 0.0

    def test_path_length_is_positive(self, open_world):
        random.seed(1)
        result = rrt.plan(open_world, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.path_length_meters > 0.0


class TestUnreachableOrInvalidGoal:
    def test_fails_when_start_is_inside_an_obstacle(self, open_world):
        open_world.obstacles = [Obstacle(type="circle", x=0.0, y=0.0, radius=1.0)]
        random.seed(1)

        result = rrt.plan(open_world, start=(0.0, 0.0), goal=(3.0, 0.0))

        assert result.success is False

    def test_fails_when_goal_is_inside_an_obstacle(self, open_world):
        open_world.obstacles = [Obstacle(type="circle", x=3.0, y=0.0, radius=1.0)]
        random.seed(1)

        result = rrt.plan(open_world, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result.success is False

    def test_fails_gracefully_with_very_few_iterations(self, open_world):
        random.seed(1)
        result = rrt.plan(open_world, start=(-4.0, -4.0), goal=(4.0, 4.0), max_iterations=2)

        # With only 2 iterations, reaching a distant goal is extremely
        # unlikely - the planner should report failure, not crash.
        assert result.success is False
        assert result.path == []


class TestObstacleAvoidance:
    def test_path_does_not_cross_through_obstacle_center(self, open_world):
        open_world.obstacles = [Obstacle(type="circle", x=0.0, y=0.0, radius=1.0)]
        random.seed(2)

        result = rrt.plan(open_world, start=(-3.0, 0.0), goal=(3.0, 0.0), max_iterations=10000)

        assert result.success is True
        for x, y in result.path:
            distance_from_obstacle_center = (x ** 2 + y ** 2) ** 0.5
            assert distance_from_obstacle_center >= 0.9  # Allow small tolerance near margin edge


class TestReproducibility:
    def test_same_seed_produces_same_result(self, open_world):
        random.seed(42)
        result_1 = rrt.plan(open_world, start=(-3.0, 0.0), goal=(3.0, 0.0))

        random.seed(42)
        result_2 = rrt.plan(open_world, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result_1.path == result_2.path

    def test_different_seeds_can_produce_different_results(self, open_world):
        # Not a strict guarantee for every seed pair, but overwhelmingly
        # likely for a randomized sampling algorithm across many nodes.
        random.seed(1)
        result_1 = rrt.plan(open_world, start=(-3.0, 0.0), goal=(3.0, 0.0))

        random.seed(999)
        result_2 = rrt.plan(open_world, start=(-3.0, 0.0), goal=(3.0, 0.0))

        assert result_1.path != result_2.path