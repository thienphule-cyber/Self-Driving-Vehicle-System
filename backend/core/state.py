from dataclasses import dataclass, field
from typing import List, Dict, Any

@dataclass
class Pose:
    """Vehicle pose in 2D space."""
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0  # heading, radians

    def to_dict(self) -> Dict[str, float]:
        return {"x": self.x, "y": self.y, "theta": self.theta}
    
@dataclass
class Velocity:
    """Vehicle velocity command/state (Differential Drive control inputs)."""
    linear: float = 0.0   # m/s
    angular: float = 0.0  # rad/s

    def to_dict(self) -> Dict[str, float]:
        return {"linear": self.linear, "angular": self.angular}
    
@dataclass
class SimulationState:
    """
    Full simulation state exposed to the API layer.
    The `world` field is expected to be a plain dict already shaped for the
    frontend (see World.to_dict() in world.py) to avoid duplicating
    serialization logic. The `sensors` field holds the latest readings
    from all virtual sensors (Stage 1: LiDAR, Encoder, IMU).
    """
    pose: Pose = field(default_factory=Pose)
    velocity: Velocity = field(default_factory=Velocity)
    timestamp: float = 0.0
    world: Dict[str, Any] = field(default_factory=dict)
    sensors: Dict[str, Any] = field(default_factory=dict)
    localization: Dict[str, Any] = field(default_factory=dict)
    autonomous: Dict[str, Any] = field(default_factory=dict)
    mapping: Dict[str, Any] = field(default_factory=dict)
    slam: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        return {
            "pose": self.pose.to_dict(),
            "velocity": self.velocity.to_dict(),
            "timestamp": self.timestamp,
            "world": self.world,
            "sensors": self.sensors,
            "localization": self.localization,
            "autonomous": self.autonomous,
            "mapping": self.mapping,
            "slam": self.slam,
        }