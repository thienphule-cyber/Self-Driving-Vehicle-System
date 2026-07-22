from dataclasses import dataclass, field
from typing import List, Dict, Any, Literal

from core.config import WORLD_BOUNDS

@dataclass
class Obstacle:
    type: Literal["circle", "rectangle"]
    x: float
    y: float
    radius: float = 0.0
    width: float = 0.0
    height: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        data = {"type": self.type, "x": self.x, "y": self.y}
        if self.type == "circle":
            data["radius"] = self.radius
        elif self.type == "rectangle":
            data["width"] = self.width
            data["height"] = self.height
        return data
    
class World:
    def __init__(self) -> None:
        self.bounds = WORLD_BOUNDS
        self.obstacles: List[Obstacle] = self._create_default_obstacles()

    @staticmethod
    def _create_default_obstacles() -> List[Obstacle]:
        return [
            Obstacle(type="circle", x=2.0, y=1.5, radius=0.4),
            Obstacle(type="rectangle", x=-1.5, y=-2.0, width=1.0, height=0.6),
            Obstacle(type="circle", x=-2.5, y=2.0, radius=0.3),
        ]
    
    def to_dict(self) -> Dict[str, Any]:
        return {
            "bounds": self.bounds,
            "obstacles": [obstacle.to_dict() for obstacle in self.obstacles],
        }