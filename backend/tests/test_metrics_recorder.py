# test_metrics_recorder.py
# Unit tests for Stage 7's metrics recording (core/analytics/metrics_recorder.py).

import pytest

from core.analytics.metrics_recorder import MetricsRecorder, check_collision
from core.state import Pose


def circle_obstacle(x, y, radius=0.3):
    return {"x": x, "y": y, "radius": radius}


def rectangle_obstacle(x, y, width=0.5, height=0.5):
    return {"x": x, "y": y, "width": width, "height": height}


class TestCheckCollision:
    def test_no_collision_when_far_from_obstacles(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=5.0, y=5.0)]

        assert check_collision(pose, obstacles, vehicle_radius=0.25) is False

    def test_collision_when_overlapping_circle_obstacle(self):
        pose = Pose(x=1.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=1.1, y=0.0, radius=0.3)]

        assert check_collision(pose, obstacles, vehicle_radius=0.25) is True

    def test_no_collision_just_outside_circle_obstacle(self):
        pose = Pose(x=1.0, y=0.0, theta=0.0)
        # Distance 1.0, radii sum 0.25 + 0.3 = 0.55 - well clear
        obstacles = [circle_obstacle(x=2.0, y=0.0, radius=0.3)]

        assert check_collision(pose, obstacles, vehicle_radius=0.25) is False

    def test_collision_when_inside_rectangle_obstacle(self):
        pose = Pose(x=2.0, y=2.0, theta=0.0)
        obstacles = [rectangle_obstacle(x=2.0, y=2.0, width=1.0, height=1.0)]

        assert check_collision(pose, obstacles, vehicle_radius=0.25) is True

    def test_no_collision_with_empty_obstacle_list(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        assert check_collision(pose, [], vehicle_radius=0.25) is False

    def test_collision_detected_among_multiple_obstacles(self):
        pose = Pose(x=5.0, y=5.0, theta=0.0)
        obstacles = [
            circle_obstacle(x=0.0, y=0.0),
            circle_obstacle(x=5.05, y=5.0, radius=0.3),  # This one overlaps
            circle_obstacle(x=-5.0, y=-5.0),
        ]

        assert check_collision(pose, obstacles, vehicle_radius=0.25) is True


class TestMetricsRecorderInitialState:
    def test_starts_with_zeroed_metrics(self):
        recorder = MetricsRecorder()
        summary = recorder.get_summary()

        assert summary["elapsed_time_seconds"] == 0.0
        assert summary["path_length_meters"] == 0.0
        assert summary["collision_count"] == 0
        assert summary["average_localization_drift"] is None
        assert summary["average_slam_drift"] is None


class TestElapsedTime:
    def test_elapsed_time_accumulates_across_updates(self):
        recorder = MetricsRecorder()
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        for _ in range(5):
            recorder.update(pose, dt=0.1, obstacles=[])

        assert recorder.get_summary()["elapsed_time_seconds"] == pytest.approx(0.5)


class TestPathLength:
    def test_path_length_zero_after_first_update(self):
        # First update has no previous pose to measure distance from.
        recorder = MetricsRecorder()
        pose = Pose(x=1.0, y=1.0, theta=0.0)

        recorder.update(pose, dt=0.1, obstacles=[])

        assert recorder.get_summary()["path_length_meters"] == pytest.approx(0.0)

    def test_path_length_accumulates_with_movement(self):
        recorder = MetricsRecorder()

        recorder.update(Pose(x=0.0, y=0.0, theta=0.0), dt=0.1, obstacles=[])
        recorder.update(Pose(x=1.0, y=0.0, theta=0.0), dt=0.1, obstacles=[])
        recorder.update(Pose(x=1.0, y=1.0, theta=0.0), dt=0.1, obstacles=[])

        assert recorder.get_summary()["path_length_meters"] == pytest.approx(2.0)

    def test_path_length_does_not_change_when_stationary(self):
        recorder = MetricsRecorder()
        pose = Pose(x=2.0, y=2.0, theta=0.0)

        for _ in range(5):
            recorder.update(pose, dt=0.1, obstacles=[])

        assert recorder.get_summary()["path_length_meters"] == pytest.approx(0.0)


class TestCollisionCounting:
    def test_collision_count_zero_when_never_colliding(self):
        recorder = MetricsRecorder()
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=10.0, y=10.0)]

        for _ in range(5):
            recorder.update(pose, dt=0.1, obstacles=obstacles)

        assert recorder.get_summary()["collision_count"] == 0

    def test_single_sustained_collision_counts_once(self):
        # A collision that persists across many consecutive steps should
        # count as ONE event, not once per step - otherwise a single
        # contact lasting a couple seconds would wildly overcount.
        recorder = MetricsRecorder()
        pose = Pose(x=1.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=1.05, y=0.0, radius=0.3)]

        for _ in range(20):
            recorder.update(pose, dt=0.1, obstacles=obstacles)

        assert recorder.get_summary()["collision_count"] == 1

    def test_separate_collisions_are_counted_individually(self):
        recorder = MetricsRecorder()
        obstacle = [circle_obstacle(x=0.0, y=0.0, radius=0.3)]
        far_pose = Pose(x=10.0, y=10.0, theta=0.0)
        colliding_pose = Pose(x=0.1, y=0.0, theta=0.0)

        # Collision 1
        recorder.update(colliding_pose, dt=0.1, obstacles=obstacle)
        recorder.update(colliding_pose, dt=0.1, obstacles=obstacle)
        # Move away
        recorder.update(far_pose, dt=0.1, obstacles=obstacle)
        recorder.update(far_pose, dt=0.1, obstacles=obstacle)
        # Collision 2
        recorder.update(colliding_pose, dt=0.1, obstacles=obstacle)

        assert recorder.get_summary()["collision_count"] == 2


class TestDriftTracking:
    def test_average_drift_is_none_when_no_samples_given(self):
        recorder = MetricsRecorder()
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        recorder.update(pose, dt=0.1, obstacles=[])

        assert recorder.get_summary()["average_localization_drift"] is None
        assert recorder.get_summary()["average_slam_drift"] is None

    def test_average_localization_drift_computed_correctly(self):
        recorder = MetricsRecorder()
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        recorder.update(pose, dt=0.1, obstacles=[], localization_drift=0.1)
        recorder.update(pose, dt=0.1, obstacles=[], localization_drift=0.3)

        assert recorder.get_summary()["average_localization_drift"] == pytest.approx(0.2)

    def test_average_slam_drift_computed_independently_of_localization_drift(self):
        recorder = MetricsRecorder()
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        recorder.update(pose, dt=0.1, obstacles=[], localization_drift=0.5, slam_drift=0.1)
        recorder.update(pose, dt=0.1, obstacles=[], localization_drift=0.5, slam_drift=0.3)

        summary = recorder.get_summary()
        assert summary["average_localization_drift"] == pytest.approx(0.5)
        assert summary["average_slam_drift"] == pytest.approx(0.2)


class TestReset:
    def test_reset_clears_all_metrics(self):
        recorder = MetricsRecorder()
        pose = Pose(x=1.0, y=1.0, theta=0.0)

        recorder.update(pose, dt=0.1, obstacles=[], localization_drift=0.5)
        recorder.update(Pose(x=2.0, y=2.0, theta=0.0), dt=0.1, obstacles=[], localization_drift=0.6)

        recorder.reset()
        summary = recorder.get_summary()

        assert summary["elapsed_time_seconds"] == 0.0
        assert summary["path_length_meters"] == 0.0
        assert summary["collision_count"] == 0
        assert summary["average_localization_drift"] is None

    def test_reset_allows_fresh_path_length_tracking(self):
        recorder = MetricsRecorder()
        recorder.update(Pose(x=0.0, y=0.0, theta=0.0), dt=0.1, obstacles=[])
        recorder.update(Pose(x=5.0, y=0.0, theta=0.0), dt=0.1, obstacles=[])

        recorder.reset()

        # After reset, the first update should again have no "previous
        # pose" to measure distance from.
        recorder.update(Pose(x=100.0, y=100.0, theta=0.0), dt=0.1, obstacles=[])

        assert recorder.get_summary()["path_length_meters"] == pytest.approx(0.0)