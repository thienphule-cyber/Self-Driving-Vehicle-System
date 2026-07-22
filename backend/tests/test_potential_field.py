# test_potential_field.py
# Unit tests for the Potential Field local avoidance layer
# (core/avoidance/potential_field.py).

import math
import pytest

from core.avoidance.potential_field import compute_adjusted_control
from core.state import Pose


class TestNoObstaclesInRange:
    def test_returns_unchanged_control_when_no_obstacles(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        linear, angular = compute_adjusted_control(
            pose, proposed_linear=1.0, proposed_angular=0.2, obstacle_positions=[]
        )

        assert linear == 1.0
        assert angular == 0.2

    def test_returns_unchanged_control_when_obstacle_far_away(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        far_obstacle = [(10.0, 10.0, 0.3)]  # Well beyond influence radius

        linear, angular = compute_adjusted_control(
            pose, proposed_linear=1.0, proposed_angular=0.2,
            obstacle_positions=far_obstacle, influence_radius=1.2,
        )

        assert linear == 1.0
        assert angular == 0.2


class TestObstacleInfluence:
    def test_nearby_obstacle_changes_angular_velocity(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        nearby_obstacle = [(0.5, 0.0, 0.3)]  # Directly ahead, within influence radius

        linear, angular = compute_adjusted_control(
            pose, proposed_linear=1.0, proposed_angular=0.0,
            obstacle_positions=nearby_obstacle, influence_radius=1.2,
        )

        # An obstacle directly ahead should force a nonzero steering
        # correction to avoid it.
        assert angular != pytest.approx(0.0, abs=1e-6)

    def test_obstacle_directly_ahead_steers_away_from_zero(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        # Obstacle slightly to the left of straight-ahead
        obstacle_on_left = [(0.5, 0.3, 0.2)]

        linear, angular = compute_adjusted_control(
            pose, proposed_linear=1.0, proposed_angular=0.0,
            obstacle_positions=obstacle_on_left, influence_radius=1.5,
        )

        # Repulsive force should push the vehicle away from an obstacle on
        # its left, i.e. steer right (negative angular velocity), since
        # the combined desired heading shifts away from the obstacle.
        assert angular < 0.0

    def test_closer_obstacle_produces_larger_correction_than_farther_one(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        close_obstacle = [(0.7, 0.3, 0.2)]
        far_obstacle = [(1.2, 0.3, 0.2)]

        # Use a reduced repulsive_gain so neither scenario saturates at
        # VEHICLE_MAX_ANGULAR_VELOCITY - otherwise both would clamp to the
        # same ceiling and the comparison below would be meaningless.
        _, angular_close = compute_adjusted_control(
            pose, proposed_linear=1.0, proposed_angular=0.0,
            obstacle_positions=close_obstacle, influence_radius=1.5,
            repulsive_gain=0.3,
        )
        _, angular_far = compute_adjusted_control(
            pose, proposed_linear=1.0, proposed_angular=0.0,
            obstacle_positions=far_obstacle, influence_radius=1.5,
            repulsive_gain=0.3,
        )

        assert abs(angular_close) > abs(angular_far)

    def test_linear_velocity_is_preserved_by_default(self):
        # Current implementation only adjusts angular velocity, not linear.
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        nearby_obstacle = [(0.5, 0.0, 0.3)]

        linear, _ = compute_adjusted_control(
            pose, proposed_linear=0.8, proposed_angular=0.0,
            obstacle_positions=nearby_obstacle, influence_radius=1.2,
        )

        assert linear == 0.8


class TestMultipleObstacles:
    def test_symmetric_obstacles_on_both_sides_roughly_cancel(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        # Two identical obstacles positioned symmetrically to the side.
        # Positioned far enough apart, with a small enough gain, that the
        # *magnitude* of the combined repulsive force stays well below the
        # attractive force's magnitude (attractive_gain=1.0) - otherwise
        # the resulting heading flips toward the repulsive direction
        # regardless of gain, since atan2 only depends on the combined
        # vector's angle, not its magnitude.
        symmetric_obstacles = [(1.0, 0.6, 0.2), (1.0, -0.6, 0.2)]

        linear, angular = compute_adjusted_control(
            pose, proposed_linear=1.0, proposed_angular=0.0,
            obstacle_positions=symmetric_obstacles, influence_radius=1.5,
            repulsive_gain=0.1,
        )

        # Lateral (y) components cancel by symmetry, and the residual
        # forward (x) repulsion is small relative to the attractive force,
        # so the resulting angular correction should stay small.
        assert angular == pytest.approx(0.0, abs=0.5)

    def test_obstacle_directly_behind_does_not_dominate_forward_motion(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        behind_obstacle = [(-0.5, 0.0, 0.2)]

        linear, angular = compute_adjusted_control(
            pose, proposed_linear=1.0, proposed_angular=0.0,
            obstacle_positions=behind_obstacle, influence_radius=1.5,
        )

        # An obstacle behind the vehicle still has some influence, but
        # should not prevent forward motion.
        assert linear == 1.0


class TestEdgeCases:
    def test_obstacle_overlapping_vehicle_position_does_not_crash(self):
        pose = Pose(x=1.0, y=1.0, theta=0.0)
        overlapping_obstacle = [(1.0, 1.0, 0.3)]  # Same position as vehicle

        # Should not raise a division-by-zero error
        linear, angular = compute_adjusted_control(
            pose, proposed_linear=1.0, proposed_angular=0.0,
            obstacle_positions=overlapping_obstacle, influence_radius=1.2,
        )

        assert isinstance(linear, float)
        assert isinstance(angular, float)


class TestAngularVelocityClamping:
    def test_angular_velocity_never_exceeds_vehicle_max(self):
        # An obstacle very close and directly ahead should produce a
        # strong avoidance response, but the result must still respect
        # VEHICLE_MAX_ANGULAR_VELOCITY rather than returning an
        # unrealistic raw value.
        from core.config import VEHICLE_MAX_ANGULAR_VELOCITY

        pose = Pose(x=0.0, y=0.0, theta=0.0)
        very_close_obstacle = [(0.15, 0.05, 0.2)]

        _, angular = compute_adjusted_control(
            pose, proposed_linear=1.0, proposed_angular=0.0,
            obstacle_positions=very_close_obstacle, influence_radius=1.5,
        )

        assert abs(angular) <= VEHICLE_MAX_ANGULAR_VELOCITY