import math
from typing import Dict, Any, List, Optional, Tuple

from core.state import Pose
from core.config import VEHICLE_RADIUS, COLLISION_CHECK_MARGIN

def check_collision(
    pose: Pose,
    obstacles: List[Dict[str, Any]],
    vehicle_radius: float = VEHICLE_RADIUS,
    margin: float = COLLISION_CHECK_MARGIN,
) -> bool:
    for obstacle in obstacles:
        if _overlaps(pose, obstacle, vehicle_radius, margin):
            return True
    return False

def _overlaps(pose: Pose, obstacle: Dict[str, Any], vehicle_radius: float, margin: float) -> bool:
    if "radius" in obstacle:
        distance = math.hypot(pose.x - obstacle["x"], pose.y - obstacle["y"])
        return distance <= (vehicle_radius + obstacle["radius"] + margin)
    else:
        half_w = obstacle.get("width", 0.3) / 2 + vehicle_radius + margin
        half_h = obstacle.get("height", 0.3) / 2 + vehicle_radius + margin
        return (
            obstacle["x"] - half_w <= pose.x <= obstacle["x"] + half_w
            and obstacle["y"] - half_h <= pose.y <= obstacle["y"] + half_h
        )
    
class MetricsRecorder:
    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.elapsed_time: float = 0.0
        self.path_length_meters: float = 0.0
        self.collision_count: int = 0
        self._previous_pose: Optional[Pose] = None
        self._was_colliding: bool = False
        self._localization_drift_samples: List[float] = []
        self._slam_drift_samples: List[float] = []

    def update(
        self,
        pose: Pose,
        dt: float,
        obstacles: List[Dict[str, Any]],
        localization_drift: Optional[float] = None,
        slam_drift: Optional[float] = None,
    ) -> None:
        self.elapsed_time += dt

        if self._previous_pose is not None:
            self.path_length_meters += math.hypot(
                pose.x - self._previous_pose.x, pose.y - self._previous_pose.y
            )
        self._previous_pose = Pose(x=pose.x, y=pose.y, theta=pose.theta)

        is_colliding = check_collision(pose, obstacles)
        if is_colliding and not self._was_colliding:
            self.collision_count += 1
        self._was_colliding = is_colliding

        if localization_drift is not None:
            self._localization_drift_samples.append(localization_drift)
        if slam_drift is not None:
            self._slam_drift_samples.append(slam_drift)

    def get_summary(self) -> Dict[str, Any]:
        return {
            "elapsed_time_seconds": self.elapsed_time,
            "path_length_meters": self.path_length_meters,
            "collision_count": self.collision_count,
            "average_localization_drift": _average(self._localization_drift_samples),
            "average_slam_drift": _average(self._slam_drift_samples),
        }
    
def _average(samples: List[float]) -> Optional[float]:
    if not samples:
        return None
    return sum(samples) / len(samples)