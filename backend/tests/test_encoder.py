# test_encoder.py
# Unit tests for the wheel encoder simulation (core/sensors/encoder.py).

import random
import pytest

from core.sensors.encoder import Encoder
from core.state import Velocity


class TestEncoderNoNoise:
    def test_straight_motion_gives_equal_wheel_velocities(self):
        encoder = Encoder(wheel_base=0.3, noise_stddev=0.0)
        velocity = Velocity(linear=1.0, angular=0.0)

        result = encoder.read(velocity)

        assert result["left_wheel_velocity"] == pytest.approx(1.0)
        assert result["right_wheel_velocity"] == pytest.approx(1.0)

    def test_pure_rotation_gives_opposite_wheel_velocities(self):
        encoder = Encoder(wheel_base=0.3, noise_stddev=0.0)
        velocity = Velocity(linear=0.0, angular=2.0)

        result = encoder.read(velocity)

        expected_offset = 2.0 * 0.3 / 2  # angular * wheel_base / 2
        assert result["left_wheel_velocity"] == pytest.approx(-expected_offset)
        assert result["right_wheel_velocity"] == pytest.approx(expected_offset)

    def test_combined_linear_and_angular_motion(self):
        encoder = Encoder(wheel_base=0.4, noise_stddev=0.0)
        velocity = Velocity(linear=1.0, angular=1.0)

        result = encoder.read(velocity)

        offset = 1.0 * 0.4 / 2
        assert result["left_wheel_velocity"] == pytest.approx(1.0 - offset)
        assert result["right_wheel_velocity"] == pytest.approx(1.0 + offset)

    def test_zero_velocity_gives_zero_wheel_velocities(self):
        encoder = Encoder(wheel_base=0.3, noise_stddev=0.0)
        velocity = Velocity(linear=0.0, angular=0.0)

        result = encoder.read(velocity)

        assert result["left_wheel_velocity"] == pytest.approx(0.0)
        assert result["right_wheel_velocity"] == pytest.approx(0.0)

    def test_wheel_base_affects_rotation_offset(self):
        velocity = Velocity(linear=0.0, angular=1.0)

        narrow_encoder = Encoder(wheel_base=0.2, noise_stddev=0.0)
        wide_encoder = Encoder(wheel_base=0.6, noise_stddev=0.0)

        narrow_result = narrow_encoder.read(velocity)
        wide_result = wide_encoder.read(velocity)

        # A wider wheel base should produce a larger difference between
        # left and right wheel velocities for the same angular velocity.
        narrow_spread = narrow_result["right_wheel_velocity"] - narrow_result["left_wheel_velocity"]
        wide_spread = wide_result["right_wheel_velocity"] - wide_result["left_wheel_velocity"]

        assert wide_spread > narrow_spread


class TestEncoderNoise:
    def test_noise_changes_reading_from_exact_value(self):
        random.seed(7)
        encoder = Encoder(wheel_base=0.3, noise_stddev=0.05)
        velocity = Velocity(linear=1.0, angular=0.0)

        result = encoder.read(velocity)

        assert result["left_wheel_velocity"] != pytest.approx(1.0, abs=1e-9)

    def test_zero_noise_is_exact(self):
        encoder = Encoder(wheel_base=0.3, noise_stddev=0.0)
        velocity = Velocity(linear=1.0, angular=0.0)

        result = encoder.read(velocity)

        assert result["left_wheel_velocity"] == pytest.approx(1.0, abs=1e-9)
        assert result["right_wheel_velocity"] == pytest.approx(1.0, abs=1e-9)