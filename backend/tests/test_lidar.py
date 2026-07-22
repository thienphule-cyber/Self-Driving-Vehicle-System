# test_lidar.py
# Unit tests for the 360-degree LiDAR sensor (core/sensors/lidar.py).
# Noise is set to 0 in most tests to keep geometric assertions deterministic;
# noise behavior is tested separately with a fixed random seed.

import math
import random
import pytest

from core.sensors.lidar import Lidar
from core.state import Pose
from core.world import World, Obstacle


@pytest.fixture
def large_world():
    """
    A world with bounds far away from the origin, so rays that don't hit
    an obstacle simply reach max_range without being cut short by a wall.
    """
    world = World()
    world.obstacles = []
    world.bounds = {"min_x": -100.0, "max_x": 100.0, "min_y": -100.0, "max_y": 100.0}
    return world


@pytest.fixture
def origin_pose():
    return Pose(x=0.0, y=0.0, theta=0.0)


class TestScanShape:
    def test_scan_returns_expected_keys(self, large_world, origin_pose):
        lidar = Lidar(num_rays=8, max_range=5.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, large_world)

        assert set(result.keys()) == {"num_rays", "max_range", "angles", "distances"}

    def test_scan_returns_correct_number_of_rays(self, large_world, origin_pose):
        lidar = Lidar(num_rays=8, max_range=5.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, large_world)

        assert len(result["angles"]) == 8
        assert len(result["distances"]) == 8

    def test_angles_are_evenly_spaced_around_full_circle(self, large_world, origin_pose):
        lidar = Lidar(num_rays=4, max_range=5.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, large_world)

        expected_angles = [0.0, math.pi / 2, math.pi, 3 * math.pi / 2]
        for actual, expected in zip(result["angles"], expected_angles):
            assert actual == pytest.approx(expected)


class TestNoObstacles:
    def test_all_rays_reach_max_range_when_nothing_is_in_the_way(self, large_world, origin_pose):
        lidar = Lidar(num_rays=8, max_range=5.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, large_world)

        for distance in result["distances"]:
            assert distance == pytest.approx(5.0)


class TestCircleObstacle:
    def test_ray_hits_circle_directly_ahead(self, large_world, origin_pose):
        # Circle centered at (2, 0) with radius 0.5, directly along angle 0.
        large_world.obstacles = [Obstacle(type="circle", x=2.0, y=0.0, radius=0.5)]

        lidar = Lidar(num_rays=4, max_range=5.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, large_world)

        # Ray 0 points along +x (relative angle 0, theta 0), should hit the
        # near edge of the circle at distance 2.0 - 0.5 = 1.5
        assert result["distances"][0] == pytest.approx(1.5, abs=1e-6)

    def test_ray_pointing_away_from_circle_is_unaffected(self, large_world, origin_pose):
        large_world.obstacles = [Obstacle(type="circle", x=2.0, y=0.0, radius=0.5)]

        lidar = Lidar(num_rays=4, max_range=5.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, large_world)

        # Ray 2 points along -x (relative angle pi), away from the circle
        assert result["distances"][2] == pytest.approx(5.0, abs=1e-6)

    def test_vehicle_heading_offsets_ray_directions(self, large_world):
        # Circle directly "north" of origin (+y). With theta=0, ray 1
        # (relative angle pi/2) points +y and should hit it.
        large_world.obstacles = [Obstacle(type="circle", x=0.0, y=2.0, radius=0.5)]
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        lidar = Lidar(num_rays=4, max_range=5.0, noise_stddev=0.0)
        result = lidar.scan(pose, large_world)

        assert result["distances"][1] == pytest.approx(1.5, abs=1e-6)


class TestRectangleObstacle:
    def test_ray_hits_rectangle_directly_ahead(self, large_world, origin_pose):
        # Rectangle centered at (3, 0), width=2, height=2 -> near edge at x=2
        large_world.obstacles = [
            Obstacle(type="rectangle", x=3.0, y=0.0, width=2.0, height=2.0)
        ]

        lidar = Lidar(num_rays=4, max_range=10.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, large_world)

        assert result["distances"][0] == pytest.approx(2.0, abs=1e-6)

    def test_ray_missing_rectangle_reaches_max_range(self, large_world, origin_pose):
        # Rectangle far off to the side, ray pointing along +x should miss it
        large_world.obstacles = [
            Obstacle(type="rectangle", x=0.0, y=10.0, width=1.0, height=1.0)
        ]

        lidar = Lidar(num_rays=4, max_range=5.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, large_world)

        assert result["distances"][0] == pytest.approx(5.0, abs=1e-6)


class TestWorldBounds:
    def test_ray_hits_boundary_wall_when_no_obstacles(self, origin_pose):
        world = World()
        world.obstacles = []
        world.bounds = {"min_x": -3.0, "max_x": 3.0, "min_y": -3.0, "max_y": 3.0}

        lidar = Lidar(num_rays=4, max_range=10.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, world)

        # Ray 0 points along +x, wall is at x=3.0
        assert result["distances"][0] == pytest.approx(3.0, abs=1e-6)

    def test_closest_of_wall_and_obstacle_is_reported(self, origin_pose):
        world = World()
        world.bounds = {"min_x": -10.0, "max_x": 10.0, "min_y": -10.0, "max_y": 10.0}
        world.obstacles = [Obstacle(type="circle", x=2.0, y=0.0, radius=0.3)]

        lidar = Lidar(num_rays=4, max_range=20.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, world)

        # Obstacle (distance 1.7) is closer than the wall (distance 10.0)
        assert result["distances"][0] == pytest.approx(1.7, abs=1e-6)


class TestClamping:
    def test_distance_never_exceeds_max_range(self, large_world, origin_pose):
        lidar = Lidar(num_rays=4, max_range=2.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, large_world)

        for distance in result["distances"]:
            assert distance <= 2.0

    def test_distance_never_negative_even_with_noise(self, large_world, origin_pose):
        # Large noise combined with a very short max_range should still
        # clamp to >= 0.
        random.seed(42)
        lidar = Lidar(num_rays=8, max_range=0.1, noise_stddev=1.0)
        result = lidar.scan(origin_pose, large_world)

        for distance in result["distances"]:
            assert distance >= 0.0


class TestNoise:
    def test_noise_changes_distance_from_exact_value(self, large_world, origin_pose):
        large_world.obstacles = [Obstacle(type="circle", x=2.0, y=0.0, radius=0.5)]

        random.seed(123)
        lidar = Lidar(num_rays=4, max_range=5.0, noise_stddev=0.1)
        result = lidar.scan(origin_pose, large_world)

        # With a fixed seed and nonzero noise, the measured distance should
        # differ from the exact geometric distance (1.5) at least once.
        assert result["distances"][0] != pytest.approx(1.5, abs=1e-9)

    def test_zero_noise_is_exact(self, large_world, origin_pose):
        large_world.obstacles = [Obstacle(type="circle", x=2.0, y=0.0, radius=0.5)]

        lidar = Lidar(num_rays=4, max_range=5.0, noise_stddev=0.0)
        result = lidar.scan(origin_pose, large_world)

        assert result["distances"][0] == pytest.approx(1.5, abs=1e-9)