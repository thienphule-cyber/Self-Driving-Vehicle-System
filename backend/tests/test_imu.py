# test_imu.py
# Unit tests for the IMU simulation (core/sensors/imu.py).
# Acceleration is derived via finite difference between consecutive
# velocity readings, so several tests exercise the sensor across multiple
# calls rather than in isolation.

import random
import pytest

from core.sensors.imu import Imu
from core.state import Velocity


class TestGyroscope:
    def test_angular_velocity_matches_input_with_no_noise(self):
        imu = Imu(gyro_noise_stddev=0.0, accel_noise_stddev=0.0)
        velocity = Velocity(linear=0.0, angular=1.5)

        result = imu.read(velocity, dt=0.02)

        assert result["angular_velocity"] == pytest.approx(1.5)

    def test_gyro_noise_changes_reading(self):
        random.seed(1)
        imu = Imu(gyro_noise_stddev=0.1, accel_noise_stddev=0.0)
        velocity = Velocity(linear=0.0, angular=1.0)

        result = imu.read(velocity, dt=0.02)

        assert result["angular_velocity"] != pytest.approx(1.0, abs=1e-9)


class TestAccelerometer:
    def test_first_reading_uses_zero_as_previous_velocity(self):
        # Previous velocity starts at 0.0, so acceleration = (v - 0) / dt
        imu = Imu(gyro_noise_stddev=0.0, accel_noise_stddev=0.0)
        velocity = Velocity(linear=1.0, angular=0.0)

        result = imu.read(velocity, dt=0.5)

        assert result["linear_acceleration"] == pytest.approx(1.0 / 0.5)

    def test_constant_velocity_gives_zero_acceleration_after_first_read(self):
        imu = Imu(gyro_noise_stddev=0.0, accel_noise_stddev=0.0)
        velocity = Velocity(linear=1.0, angular=0.0)

        imu.read(velocity, dt=0.1)  # First read establishes previous velocity
        result = imu.read(velocity, dt=0.1)  # Second read: no change in velocity

        assert result["linear_acceleration"] == pytest.approx(0.0, abs=1e-9)

    def test_increasing_velocity_gives_positive_acceleration(self):
        imu = Imu(gyro_noise_stddev=0.0, accel_noise_stddev=0.0)

        imu.read(Velocity(linear=0.0, angular=0.0), dt=0.1)
        result = imu.read(Velocity(linear=1.0, angular=0.0), dt=0.1)

        assert result["linear_acceleration"] == pytest.approx(10.0)  # (1.0 - 0.0) / 0.1

    def test_decreasing_velocity_gives_negative_acceleration(self):
        imu = Imu(gyro_noise_stddev=0.0, accel_noise_stddev=0.0)

        imu.read(Velocity(linear=2.0, angular=0.0), dt=0.1)
        result = imu.read(Velocity(linear=1.0, angular=0.0), dt=0.1)

        assert result["linear_acceleration"] == pytest.approx(-10.0)  # (1.0 - 2.0) / 0.1

    def test_zero_dt_returns_zero_acceleration(self):
        # Guards against division by zero
        imu = Imu(gyro_noise_stddev=0.0, accel_noise_stddev=0.0)
        velocity = Velocity(linear=1.0, angular=0.0)

        result = imu.read(velocity, dt=0.0)

        assert result["linear_acceleration"] == pytest.approx(0.0)

    def test_accel_noise_changes_reading(self):
        random.seed(3)
        imu = Imu(gyro_noise_stddev=0.0, accel_noise_stddev=0.5)
        velocity = Velocity(linear=1.0, angular=0.0)

        result = imu.read(velocity, dt=0.1)

        # Exact value would be 10.0; with noise it should differ.
        assert result["linear_acceleration"] != pytest.approx(10.0, abs=1e-9)