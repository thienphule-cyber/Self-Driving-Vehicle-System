import math

from core.state import Pose, Velocity
from core.config import (
    VEHICLE_MAX_LINEAR_VELOCITY,
    VEHICLE_MAX_ANGULAR_VELOCITY,
    VEHICLE_INITIAL_X,
    VEHICLE_INITIAL_Y,
    VEHICLE_INITIAL_THETA,
)

class DifferentialDriveVehicle:
    def __init__(self) -> None:
        self.pose = Pose(
            x=VEHICLE_INITIAL_X,
            y=VEHICLE_INITIAL_Y,
            theta=VEHICLE_INITIAL_THETA,
        )
        self.velocity = Velocity(linear=0.0, angular=0.0)

    def set_control(self, linear: float, angular: float) -> None:
        self.velocity.linear = self._clamp(
            linear, -VEHICLE_MAX_LINEAR_VELOCITY, VEHICLE_MAX_LINEAR_VELOCITY
        )
        self.velocity.angular = self._clamp(
            angular, -VEHICLE_MAX_ANGULAR_VELOCITY, VEHICLE_MAX_ANGULAR_VELOCITY
        )

    def update(self, dt: float) -> None:
        self.pose.x += self.velocity.linear * math.cos(self.pose.theta) * dt
        self.pose.y += self.velocity.linear * math.sin(self.pose.theta) * dt
        self.pose.theta += self.velocity.angular * dt

        # Keep theta within [-pi, pi] to avoid unbounded growth
        self.pose.theta = self._normalize_angle(self.pose.theta)

    @staticmethod
    def _clamp(value: float, min_value: float, max_value: float) -> float:
        return max(min_value, min(max_value, value))

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        """Wraps an angle to the range [-pi, pi]."""
        return math.atan2(math.sin(angle), math.cos(angle))
