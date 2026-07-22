# imu.py
# Simulates an IMU: a gyroscope (angular velocity) and an accelerometer
# (linear acceleration). Since the Differential Drive model sets velocity
# directly (no inertia), linear acceleration is approximated via finite
# difference between consecutive velocity readings.

import random
from typing import Dict, Any

from core.state import Velocity
from core.config import IMU_GYRO_NOISE_STDDEV, IMU_ACCEL_NOISE_STDDEV


class Imu:
    def __init__(
        self,
        gyro_noise_stddev: float = IMU_GYRO_NOISE_STDDEV,
        accel_noise_stddev: float = IMU_ACCEL_NOISE_STDDEV,
    ) -> None:
        self.gyro_noise_stddev = gyro_noise_stddev
        self.accel_noise_stddev = accel_noise_stddev
        self._previous_linear_velocity = 0.0

    def read(self, velocity: Velocity, dt: float) -> Dict[str, Any]:
        """
        Returns simulated gyroscope and accelerometer readings.
        `dt` must match the simulation timestep used since the last call,
        since acceleration is derived from the change in velocity over time.
        """
        angular_velocity = velocity.angular + random.gauss(0, self.gyro_noise_stddev)

        if dt > 0:
            linear_acceleration = (velocity.linear - self._previous_linear_velocity) / dt
        else:
            linear_acceleration = 0.0

        linear_acceleration += random.gauss(0, self.accel_noise_stddev)

        self._previous_linear_velocity = velocity.linear

        return {
            "angular_velocity": angular_velocity,
            "linear_acceleration": linear_acceleration,
        }