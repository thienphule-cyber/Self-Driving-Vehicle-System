import math
from typing import Dict, Any

from core.state import Pose
from core.config import VEHICLE_WHEEL_BASE

class Odometry:
    def __init__(
        self,
        initial_pose: Pose = None,
        wheel_base: float = VEHICLE_WHEEL_BASE,
    ) -> None:
        self.pose = Pose(
            x=initial_pose.x if initial_pose else 0.0,
            y=initial_pose.y if initial_pose else 0.0,
            theta=initial_pose.theta if initial_pose else 0.0,
        )
        self.wheel_base = wheel_base

    def update(self, encoder_reading: Dict[str, float], dt: float) -> Pose:
        left_velocity = encoder_reading["left_wheel_velocity"]
        right_velocity = encoder_reading["right_wheel_velocity"]

        linear_velocity = (left_velocity + right_velocity) / 2
        angular_velocity = (right_velocity - left_velocity) / self.wheel_base

        self.pose.x += linear_velocity * math.cos(self.pose.theta) * dt
        self.pose.y += linear_velocity * math.sin(self.pose.theta) * dt
        self.pose.theta += angular_velocity * dt
        self.pose.theta = self._normalize_angle(self.pose.theta)

        return self.pose
    
    def get_pose(self) -> Pose:
        return self.pose

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        """Wraps an angle to the range [-pi, pi]."""
        return math.atan2(math.sin(angle), math.cos(angle))