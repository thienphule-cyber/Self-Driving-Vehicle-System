from dataclasses import dataclass, field
from typing import List, Tuple, Dict, Any

@dataclass
class PlanningResult:
    """
    Uniform output format for all planners.
    `path` is a list of (x, y) world-frame waypoints from start to goal,
    empty if no path was found.
    """
    success: bool
    path: List[Tuple[float, float]] = field(default_factory=list)
    planning_time_seconds: float = 0.0
    nodes_explored: int = 0
    path_length_meters: float = 0.0
    algorithm: str = ""

    def to_dict(self) -> Dict[str, Any]:
        return {
            "success": self.success,
            "path": [{"x": x, "y": y} for x, y in self.path],
            "planning_time_seconds": self.planning_time_seconds,
            "nodes_explored": self.nodes_explored,
            "path_length_meters": self.path_length_meters,
            "algorithm": self.algorithm,
        }