# test_vehicle.py
# Unit tests for the Differential Drive kinematic model (core/vehicle.py).
# Focuses on verifying the update equations, velocity clamping, and
# angle normalization in isolation, without involving the API or the
# simulation loop.

import math
import pytest

from core.vehicle import DifferentialDriveVehicle
from core.config import (
    VEHICLE_MAX_LINEAR_VELOCITY,
    VEHICLE_MAX_ANGULAR_VELOCITY,
)


@pytest.fixture
def vehicle():
    return DifferentialDriveVehicle()


class TestInitialState:
    def test_initial_pose_is_at_origin(self, vehicle):
        assert vehicle.pose.x == 0.0
        assert vehicle.pose.y == 0.0
        assert vehicle.pose.theta == 0.0

    def test_initial_velocity_is_zero(self, vehicle):
        assert vehicle.velocity.linear == 0.0
        assert vehicle.velocity.angular == 0.0


class TestSetControl:
    def test_sets_linear_and_angular_velocity(self, vehicle):
        vehicle.set_control(linear=0.5, angular=0.3)

        assert vehicle.velocity.linear == 0.5
        assert vehicle.velocity.angular == 0.3

    def test_clamps_linear_velocity_to_max(self, vehicle):
        vehicle.set_control(linear=VEHICLE_MAX_LINEAR_VELOCITY + 10, angular=0.0)

        assert vehicle.velocity.linear == VEHICLE_MAX_LINEAR_VELOCITY

    def test_clamps_linear_velocity_to_min(self, vehicle):
        vehicle.set_control(linear=-VEHICLE_MAX_LINEAR_VELOCITY - 10, angular=0.0)

        assert vehicle.velocity.linear == -VEHICLE_MAX_LINEAR_VELOCITY

    def test_clamps_angular_velocity_to_max(self, vehicle):
        vehicle.set_control(linear=0.0, angular=VEHICLE_MAX_ANGULAR_VELOCITY + 10)

        assert vehicle.velocity.angular == VEHICLE_MAX_ANGULAR_VELOCITY

    def test_clamps_angular_velocity_to_min(self, vehicle):
        vehicle.set_control(linear=0.0, angular=-VEHICLE_MAX_ANGULAR_VELOCITY - 10)

        assert vehicle.velocity.angular == -VEHICLE_MAX_ANGULAR_VELOCITY


class TestUpdate:
    def test_moving_forward_along_x_axis(self, vehicle):
        # theta = 0 means facing along the positive x-axis
        vehicle.set_control(linear=1.0, angular=0.0)
        vehicle.update(dt=1.0)

        assert vehicle.pose.x == pytest.approx(1.0)
        assert vehicle.pose.y == pytest.approx(0.0)
        assert vehicle.pose.theta == pytest.approx(0.0)

    def test_moving_forward_along_y_axis_when_facing_up(self, vehicle):
        vehicle.pose.theta = math.pi / 2  # facing +y direction
        vehicle.set_control(linear=1.0, angular=0.0)
        vehicle.update(dt=1.0)

        assert vehicle.pose.x == pytest.approx(0.0, abs=1e-9)
        assert vehicle.pose.y == pytest.approx(1.0)

    def test_pure_rotation_does_not_change_position(self, vehicle):
        vehicle.set_control(linear=0.0, angular=1.0)
        vehicle.update(dt=1.0)

        assert vehicle.pose.x == pytest.approx(0.0)
        assert vehicle.pose.y == pytest.approx(0.0)
        assert vehicle.pose.theta == pytest.approx(1.0)

    def test_zero_control_does_not_change_pose(self, vehicle):
        vehicle.set_control(linear=0.0, angular=0.0)
        vehicle.update(dt=1.0)

        assert vehicle.pose.x == pytest.approx(0.0)
        assert vehicle.pose.y == pytest.approx(0.0)
        assert vehicle.pose.theta == pytest.approx(0.0)

    def test_multiple_small_steps_accumulate_like_one_large_step(self, vehicle):
        # Sanity check that repeated small dt updates behave consistently
        # with a single larger update, for straight-line motion.
        vehicle.set_control(linear=1.0, angular=0.0)

        for _ in range(10):
            vehicle.update(dt=0.1)

        assert vehicle.pose.x == pytest.approx(1.0, abs=1e-9)

    def test_theta_normalizes_beyond_pi(self, vehicle):
        # Angular velocity large enough to push theta past pi within one update
        vehicle.set_control(linear=0.0, angular=VEHICLE_MAX_ANGULAR_VELOCITY)
        for _ in range(20):
            vehicle.update(dt=0.5)

        assert -math.pi <= vehicle.pose.theta <= math.pi