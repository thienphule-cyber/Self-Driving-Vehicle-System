# encoder.py
# Simulates a wheel encoder pair, deriving left/right wheel velocities from
# the vehicle's Differential Drive body-frame velocity (linear, angular),
# with added Gaussian noise to mimic real sensor imprecision.

import random
from typing import Dict, Any

from core.state import Velocity
from core.config import VEHICLE_WHEEL_BASE, ENCODER_NOISE_STDDEV


class Encoder:
    def __init__(
        self,
        wheel_base: float = VEHICLE_WHEEL_BASE,
        noise_stddev: float = ENCODER_NOISE_STDDEV,
    ) -> None:
        self.wheel_base = wheel_base
        self.noise_stddev = noise_stddev

    def read(self, velocity: Velocity) -> Dict[str, Any]:
        """
        Converts body-frame linear/angular velocity into individual wheel
        velocities using standard Differential Drive kinematics:
            v_left  = v - (omega * wheel_base / 2)
            v_right = v + (omega * wheel_base / 2)
        """
        left_wheel_velocity = velocity.linear - (velocity.angular * self.wheel_base / 2)
        right_wheel_velocity = velocity.linear + (velocity.angular * self.wheel_base / 2)

        left_wheel_velocity += random.gauss(0, self.noise_stddev)
        right_wheel_velocity += random.gauss(0, self.noise_stddev)

        return {
            "left_wheel_velocity": left_wheel_velocity,
            "right_wheel_velocity": right_wheel_velocity,
        }