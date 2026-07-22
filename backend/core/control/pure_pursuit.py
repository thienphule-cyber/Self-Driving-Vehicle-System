import math
from typing import List, Tuple, Optional

from core.state import Pose
from core.config import (
    PURE_PURSUIT_LOOKAHEAD_DISTANCE,
    PURE_PURSUIT_MAX_LINEAR_VELOCITY,
    PURE_PURSUIT_GOAL_TOLERANCE,
)

class PurePursuit:
    def __init__(
        self,
        path: List[Tuple[float, float]],
        lookahead_distance: float = PURE_PURSUIT_LOOKAHEAD_DISTANCE,
        max_linear_velocity: float = PURE_PURSUIT_MAX_LINEAR_VELOCITY,
        goal_tolerance: float = PURE_PURSUIT_GOAL_TOLERANCE,
    ) -> None:
        self.path = path
        self.lookahead_distance = lookahead_distance
        self.max_linear_velocity = max_linear_velocity
        self.goal_tolerance = goal_tolerance
        self._closest_index = 0  # Tracks progress along the path to avoid going backward

    def is_finished(self, pose: Pose) -> bool:
        if not self.path:
            return True
        goal_x, goal_y = self.path[-1]
        distance_to_goal = math.hypot(goal_x - pose.x, goal_y - pose.y)
        return distance_to_goal <= self.goal_tolerance
    
    def compute_control(self, pose: Pose) -> Tuple[float, float]:
        if self.is_finished(pose) or not self.path:
            return 0.0, 0.0

        lookahead_point = self._find_lookahead_point(pose)
        if lookahead_point is None:
            return 0.0, 0.0

        target_x, target_y = lookahead_point

        # Transform the lookahead point into the vehicle's local frame
        dx = target_x - pose.x
        dy = target_y - pose.y
        local_x = math.cos(-pose.theta) * dx - math.sin(-pose.theta) * dy
        local_y = math.sin(-pose.theta) * dx + math.cos(-pose.theta) * dy

        lookahead_sq = local_x ** 2 + local_y ** 2
        if lookahead_sq < 1e-9:
            return 0.0, 0.0

        # Pure Pursuit curvature formula: kappa = 2 * y / L^2
        curvature = (2 * local_y) / lookahead_sq

        linear_velocity = self.max_linear_velocity
        angular_velocity = curvature * linear_velocity

        return linear_velocity, angular_velocity
    
    def _find_lookahead_point(self, pose: Pose) -> Optional[Tuple[float, float]]:
        for i in range(self._closest_index, len(self.path)):
            point_x, point_y = self.path[i]
            distance = math.hypot(point_x - pose.x, point_y - pose.y)

            if distance >= self.lookahead_distance:
                self._closest_index = i
                return point_x, point_y

        # No point far enough ahead - fall back to the final waypoint
        return self.path[-1]