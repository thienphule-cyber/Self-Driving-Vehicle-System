import math
from dataclasses import dataclass, field
from typing import List, Dict, Any, Tuple

from core.config import DYNAMIC_OBSTACLE_RADIUS, DYNAMIC_OBSTACLE_SPEED
from core.config import DYNAMIC_OBSTACLE_RADIUS, DYNAMIC_OBSTACLE_SPEED, DEFAULT_OBSTACLE_HEIGHT

@dataclass
class DynamicObstacle:
    """A single moving obstacle, patrolling back and forth between two points."""
    start_x: float
    start_y: float
    end_x: float
    end_y: float
    radius: float = DYNAMIC_OBSTACLE_RADIUS
    speed: float = DYNAMIC_OBSTACLE_SPEED
    extrusion_height: float = DEFAULT_OBSTACLE_HEIGHT  # Stage 6: 3D height for rendering/perception

    x: float = field(init=False)
    y: float = field(init=False)
    _progress: float = field(default=0.0, init=False)  # 0.0 to 1.0 along the segment
    _direction: int = field(default=1, init=False)      # 1 = moving toward end, -1 = toward start

    def __post_init__(self) -> None:
        self.x = self.start_x
        self.y = self.start_y

    def update(self, dt: float) -> None:
        segment_length = math.hypot(self.end_x - self.start_x, self.end_y - self.start_y)
        if segment_length < 1e-9:
            return

        progress_delta = (self.speed * dt) / segment_length
        self._progress += progress_delta * self._direction

        if self._progress >= 1.0:
            self._progress = 1.0
            self._direction = -1
        elif self._progress <= 0.0:
            self._progress = 0.0
            self._direction = 1

        self.x = self.start_x + (self.end_x - self.start_x) * self._progress
        self.y = self.start_y + (self.end_y - self.start_y) * self._progress

    def to_dict(self) -> Dict[str, Any]:
        return {"x": self.x, "y": self.y, "radius": self.radius, "extrusion_height": self.extrusion_height}
    
class DynamicObstacleManager:
    def __init__(self, obstacles: List[DynamicObstacle] = None) -> None:
        self.obstacles = obstacles if obstacles is not None else self._create_default_obstacles()

    @staticmethod
    def _create_default_obstacles() -> List[DynamicObstacle]:
        """A couple of patrolling obstacles for demo/testing purposes."""
        return [
            DynamicObstacle(start_x=-2.0, start_y=2.5, end_x=2.0, end_y=2.5),
            DynamicObstacle(start_x=1.5, start_y=-2.5, end_x=-1.5, end_y=-2.5, speed=0.3),
        ]

    def update(self, dt: float) -> None:
        for obstacle in self.obstacles:
            obstacle.update(dt)

    def get_positions(self) -> List[Tuple[float, float, float]]:
        """Returns a list of (x, y, radius) tuples for collision/avoidance checks."""
        return [(o.x, o.y, o.radius) for o in self.obstacles]

    def to_dict(self) -> List[Dict[str, Any]]:
        return [o.to_dict() for o in self.obstacles]