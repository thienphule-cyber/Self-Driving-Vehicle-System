# test_pure_pursuit.py
# Unit tests for the Pure Pursuit controller (core/control/pure_pursuit.py).

import math
import pytest

from core.control.pure_pursuit import PurePursuit
from core.state import Pose


class TestIsFinished:
    def test_not_finished_when_far_from_goal(self):
        path = [(0.0, 0.0), (5.0, 0.0)]
        controller = PurePursuit(path, goal_tolerance=0.15)

        pose = Pose(x=0.0, y=0.0, theta=0.0)
        assert controller.is_finished(pose) is False

    def test_finished_when_within_goal_tolerance(self):
        path = [(0.0, 0.0), (5.0, 0.0)]
        controller = PurePursuit(path, goal_tolerance=0.15)

        pose = Pose(x=4.95, y=0.0, theta=0.0)
        assert controller.is_finished(pose) is True

    def test_empty_path_is_immediately_finished(self):
        controller = PurePursuit([])
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        assert controller.is_finished(pose) is True


class TestComputeControl:
    def test_returns_zero_when_path_is_empty(self):
        controller = PurePursuit([])
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        linear, angular = controller.compute_control(pose)
        assert linear == 0.0
        assert angular == 0.0

    def test_returns_zero_when_already_finished(self):
        path = [(0.0, 0.0), (1.0, 0.0)]
        controller = PurePursuit(path, goal_tolerance=0.2)
        pose = Pose(x=1.0, y=0.0, theta=0.0)

        linear, angular = controller.compute_control(pose)
        assert linear == 0.0
        assert angular == 0.0

    def test_straight_path_ahead_produces_zero_angular_velocity(self):
        # Path directly along +x, vehicle facing +x, positioned exactly on
        # the path - should require no steering correction.
        path = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (5.0, 0.0)]
        controller = PurePursuit(path, lookahead_distance=1.0, goal_tolerance=0.1)
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        linear, angular = controller.compute_control(pose)

        assert linear > 0.0
        assert angular == pytest.approx(0.0, abs=1e-6)

    def test_path_to_the_left_produces_positive_angular_velocity(self):
        # Path curves toward +y (to the vehicle's left, given theta=0)
        path = [(0.0, 0.0), (0.5, 0.5), (1.0, 1.0), (2.0, 2.0)]
        controller = PurePursuit(path, lookahead_distance=1.0, goal_tolerance=0.1)
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        linear, angular = controller.compute_control(pose)

        assert angular > 0.0

    def test_path_to_the_right_produces_negative_angular_velocity(self):
        path = [(0.0, 0.0), (0.5, -0.5), (1.0, -1.0), (2.0, -2.0)]
        controller = PurePursuit(path, lookahead_distance=1.0, goal_tolerance=0.1)
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        linear, angular = controller.compute_control(pose)

        assert angular < 0.0

    def test_falls_back_to_final_waypoint_near_end_of_path(self):
        # Vehicle near the end of a short path, lookahead distance larger
        # than remaining path length - should not crash, should still
        # steer toward the last waypoint.
        path = [(0.0, 0.0), (0.2, 0.0)]
        controller = PurePursuit(path, lookahead_distance=1.0, goal_tolerance=0.01)
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        linear, angular = controller.compute_control(pose)
        assert linear > 0.0


class TestLookaheadProgress:
    def test_closest_index_does_not_move_backward(self):
        path = [(0.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0), (4.0, 0.0)]
        controller = PurePursuit(path, lookahead_distance=0.5, goal_tolerance=0.1)

        pose_far_along = Pose(x=3.0, y=0.0, theta=0.0)
        controller.compute_control(pose_far_along)
        index_after_first_call = controller._closest_index

        # Simulate the vehicle "jumping back" (shouldn't normally happen,
        # but the pointer should not regress even if queried again with
        # an earlier pose).
        pose_earlier = Pose(x=0.5, y=0.0, theta=0.0)
        controller.compute_control(pose_earlier)

        assert controller._closest_index >= index_after_first_call