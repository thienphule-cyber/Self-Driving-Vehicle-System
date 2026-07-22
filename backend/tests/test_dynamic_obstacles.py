# test_dynamic_obstacles.py
# Unit tests for dynamic (moving) obstacles (core/avoidance/dynamic_obstacles.py).

import math
import pytest

from core.avoidance.dynamic_obstacles import DynamicObstacle, DynamicObstacleManager


class TestDynamicObstacleMotion:
    def test_starts_at_start_position(self):
        obstacle = DynamicObstacle(start_x=0.0, start_y=0.0, end_x=2.0, end_y=0.0, speed=1.0)

        assert obstacle.x == pytest.approx(0.0)
        assert obstacle.y == pytest.approx(0.0)

    def test_moves_toward_end_point(self):
        obstacle = DynamicObstacle(start_x=0.0, start_y=0.0, end_x=2.0, end_y=0.0, speed=1.0)

        obstacle.update(dt=0.5)

        assert obstacle.x > 0.0
        assert obstacle.x <= 2.0

    def test_reaches_end_point_after_expected_time(self):
        # Segment length 2.0m at speed 1.0 m/s -> should take 2 seconds
        obstacle = DynamicObstacle(start_x=0.0, start_y=0.0, end_x=2.0, end_y=0.0, speed=1.0)

        for _ in range(20):
            obstacle.update(dt=0.1)  # 2.0 seconds total

        assert obstacle.x == pytest.approx(2.0, abs=0.01)
        assert obstacle.y == pytest.approx(0.0, abs=0.01)

    def test_reverses_direction_after_reaching_end(self):
        obstacle = DynamicObstacle(start_x=0.0, start_y=0.0, end_x=1.0, end_y=0.0, speed=1.0)

        # Overshoot past the end point in simulated time
        for _ in range(15):
            obstacle.update(dt=0.1)  # 1.5 seconds, segment only takes 1.0s

        # Should have reversed and started moving back toward start
        assert obstacle.x < 1.0

    def test_patrols_back_and_forth_indefinitely(self):
        obstacle = DynamicObstacle(start_x=0.0, start_y=0.0, end_x=1.0, end_y=0.0, speed=1.0)

        positions = []
        for _ in range(60):  # 6 seconds, several back-and-forth cycles
            obstacle.update(dt=0.1)
            positions.append(obstacle.x)

        # Position should stay within the [start, end] segment at all times
        assert all(-1e-6 <= x <= 1.0 + 1e-6 for x in positions)
        # And should have both increased and decreased at some point
        assert max(positions) > min(positions)

    def test_zero_length_segment_does_not_crash(self):
        obstacle = DynamicObstacle(start_x=1.0, start_y=1.0, end_x=1.0, end_y=1.0, speed=1.0)

        obstacle.update(dt=1.0)  # Should not raise, should stay in place

        assert obstacle.x == pytest.approx(1.0)
        assert obstacle.y == pytest.approx(1.0)

    def test_diagonal_movement(self):
        obstacle = DynamicObstacle(start_x=0.0, start_y=0.0, end_x=3.0, end_y=4.0, speed=1.0)
        # Segment length = 5.0 (3-4-5 triangle)

        for _ in range(50):  # 5 seconds
            obstacle.update(dt=0.1)

        assert obstacle.x == pytest.approx(3.0, abs=0.05)
        assert obstacle.y == pytest.approx(4.0, abs=0.05)


class TestDynamicObstacleManager:
    def test_default_manager_has_obstacles(self):
        manager = DynamicObstacleManager()
        assert len(manager.obstacles) > 0

    def test_update_advances_all_obstacles(self):
        manager = DynamicObstacleManager([
            DynamicObstacle(start_x=0.0, start_y=0.0, end_x=1.0, end_y=0.0, speed=1.0),
            DynamicObstacle(start_x=0.0, start_y=1.0, end_x=1.0, end_y=1.0, speed=1.0),
        ])

        initial_positions = [(o.x, o.y) for o in manager.obstacles]
        manager.update(dt=0.5)
        updated_positions = [(o.x, o.y) for o in manager.obstacles]

        assert initial_positions != updated_positions

    def test_get_positions_returns_x_y_radius_tuples(self):
        manager = DynamicObstacleManager([
            DynamicObstacle(start_x=1.0, start_y=2.0, end_x=3.0, end_y=2.0, radius=0.4),
        ])

        positions = manager.get_positions()

        assert len(positions) == 1
        x, y, radius = positions[0]
        assert x == pytest.approx(1.0)
        assert y == pytest.approx(2.0)
        assert radius == pytest.approx(0.4)

    def test_to_dict_returns_serializable_list(self):
        manager = DynamicObstacleManager([
            DynamicObstacle(start_x=0.0, start_y=0.0, end_x=1.0, end_y=0.0),
        ])

        result = manager.to_dict()

        assert isinstance(result, list)
        assert set(result[0].keys()) == {"x", "y", "radius", "extrusion_height"}