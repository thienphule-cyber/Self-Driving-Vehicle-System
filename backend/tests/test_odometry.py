# test_odometry.py
# Unit tests for dead-reckoning odometry (core/localization/odometry.py).
# Verifies that odometry correctly integrates encoder readings using the
# same unicycle kinematics as the ground-truth vehicle model, and that it
# starts from and updates independently of the true vehicle pose.

import math
import pytest

from core.localization.odometry import Odometry
from core.state import Pose


@pytest.fixture
def odometry():
    return Odometry(initial_pose=Pose(x=0.0, y=0.0, theta=0.0), wheel_base=0.3)


class TestInitialState:
    def test_starts_at_given_initial_pose(self):
        odom = Odometry(initial_pose=Pose(x=1.0, y=2.0, theta=0.5), wheel_base=0.3)

        pose = odom.get_pose()
        assert pose.x == pytest.approx(1.0)
        assert pose.y == pytest.approx(2.0)
        assert pose.theta == pytest.approx(0.5)

    def test_defaults_to_origin_when_no_initial_pose_given(self):
        odom = Odometry(wheel_base=0.3)

        pose = odom.get_pose()
        assert pose.x == 0.0
        assert pose.y == 0.0
        assert pose.theta == 0.0


class TestUpdate:
    def test_equal_wheel_velocities_move_straight(self, odometry):
        # left == right -> pure forward motion, no rotation
        encoder_reading = {"left_wheel_velocity": 1.0, "right_wheel_velocity": 1.0}
        pose = odometry.update(encoder_reading, dt=1.0)

        assert pose.x == pytest.approx(1.0)
        assert pose.y == pytest.approx(0.0, abs=1e-9)
        assert pose.theta == pytest.approx(0.0)

    def test_opposite_wheel_velocities_rotate_in_place(self, odometry):
        # right positive, left negative and equal magnitude -> pure rotation.
        # Values chosen so the resulting angle stays within [-pi, pi] after
        # one update, avoiding angle-wrapping complications in this assertion
        # (wrap-around behavior is covered separately in
        # test_theta_normalizes_beyond_pi).
        encoder_reading = {"left_wheel_velocity": -0.3, "right_wheel_velocity": 0.3}
        pose = odometry.update(encoder_reading, dt=1.0)

        expected_angular_velocity = (0.3 - (-0.3)) / 0.3  # = 2.0 rad, within [-pi, pi]
        assert pose.x == pytest.approx(0.0, abs=1e-9)
        assert pose.y == pytest.approx(0.0, abs=1e-9)
        assert pose.theta == pytest.approx(expected_angular_velocity)

    def test_zero_velocities_do_not_change_pose(self, odometry):
        encoder_reading = {"left_wheel_velocity": 0.0, "right_wheel_velocity": 0.0}
        pose = odometry.update(encoder_reading, dt=1.0)

        assert pose.x == pytest.approx(0.0)
        assert pose.y == pytest.approx(0.0)
        assert pose.theta == pytest.approx(0.0)

    def test_theta_normalizes_beyond_pi(self, odometry):
        # Large sustained angular velocity should still keep theta in [-pi, pi]
        encoder_reading = {"left_wheel_velocity": -1.0, "right_wheel_velocity": 1.0}

        for _ in range(20):
            pose = odometry.update(encoder_reading, dt=0.5)

        assert -math.pi <= pose.theta <= math.pi

    def test_multiple_updates_accumulate(self, odometry):
        encoder_reading = {"left_wheel_velocity": 1.0, "right_wheel_velocity": 1.0}

        for _ in range(5):
            odometry.update(encoder_reading, dt=0.1)

        pose = odometry.get_pose()
        assert pose.x == pytest.approx(0.5, abs=1e-9)  # 1.0 m/s * 0.1s * 5

    def test_update_returns_same_object_as_get_pose(self, odometry):
        encoder_reading = {"left_wheel_velocity": 1.0, "right_wheel_velocity": 1.0}
        returned_pose = odometry.update(encoder_reading, dt=1.0)

        assert returned_pose is odometry.get_pose()


class TestIndependenceFromGroundTruth:
    def test_odometry_drifts_when_encoder_readings_are_biased(self, odometry):
        # Simulate a biased encoder (e.g. due to noise) reporting slightly
        # more velocity than the true vehicle actually has. Odometry has no
        # way to know this and will drift accordingly - this is the
        # expected, intentional behavior being tested here.
        biased_reading = {"left_wheel_velocity": 1.1, "right_wheel_velocity": 1.1}
        pose = odometry.update(biased_reading, dt=1.0)

        # True vehicle (not modeled here) may have only moved 1.0m, but
        # odometry believes it moved 1.1m - demonstrating drift potential.
        assert pose.x == pytest.approx(1.1)