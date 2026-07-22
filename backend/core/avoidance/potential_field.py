import math
from typing import List, Tuple

from core.state import Pose
from core.config import (
    POTENTIAL_FIELD_INFLUENCE_RADIUS,
    POTENTIAL_FIELD_REPULSIVE_GAIN,
    POTENTIAL_FIELD_ATTRACTIVE_GAIN,
)
from core.config import VEHICLE_MAX_ANGULAR_VELOCITY

def compute_adjusted_control(
    pose: Pose,
    proposed_linear: float,
    proposed_angular: float,
    obstacle_positions: List[Tuple[float, float, float]],
    influence_radius: float = POTENTIAL_FIELD_INFLUENCE_RADIUS,
    repulsive_gain: float = POTENTIAL_FIELD_REPULSIVE_GAIN,
    attractive_gain: float = POTENTIAL_FIELD_ATTRACTIVE_GAIN,
) -> Tuple[float, float]:
    repulsive_x, repulsive_y = _compute_repulsive_force(pose, obstacle_positions, influence_radius, repulsive_gain)

    if repulsive_x == 0.0 and repulsive_y == 0.0:
        # No nearby obstacles - avoidance has nothing to contribute.
        return proposed_linear, proposed_angular

    # Attractive force: unit vector in the direction Pure Pursuit wants to go,
    # derived from the proposed heading change (approximate as "straight
    # ahead in the vehicle's current facing direction" scaled by attractive_gain).
    attractive_x = attractive_gain * math.cos(pose.theta)
    attractive_y = attractive_gain * math.sin(pose.theta)

    combined_x = attractive_x + repulsive_x
    combined_y = attractive_y + repulsive_y

    if combined_x == 0.0 and combined_y == 0.0:
        return proposed_linear, proposed_angular

    desired_heading = math.atan2(combined_y, combined_x)
    heading_error = _normalize_angle(desired_heading - pose.theta)

    # Blend: use the potential field's suggested heading correction as the
    # angular velocity, scaled to stay within a reasonable range, while
    # keeping the linear velocity from Pure Pursuit (optionally reduced
    # when very close to an obstacle, handled by the caller if desired).
    adjusted_angular = heading_error * 2.0  # Proportional steering gain
    adjusted_angular = max(-VEHICLE_MAX_ANGULAR_VELOCITY, min(VEHICLE_MAX_ANGULAR_VELOCITY, adjusted_angular))

    return proposed_linear, adjusted_angular

def _compute_repulsive_force(
    pose: Pose,
    obstacle_positions: List[Tuple[float, float, float]],
    influence_radius: float,
    repulsive_gain: float,
) -> Tuple[float, float]:
    force_x = 0.0
    force_y = 0.0

    for obstacle_x, obstacle_y, obstacle_radius in obstacle_positions:
        dx = pose.x - obstacle_x
        dy = pose.y - obstacle_y
        distance = math.hypot(dx, dy) - obstacle_radius

        if distance <= 0.0:
            distance = 0.01  # Avoid division by zero when directly overlapping

        if distance >= influence_radius:
            continue  # Obstacle too far away to matter

        # Standard repulsive potential field gradient magnitude
        magnitude = repulsive_gain * (1.0 / distance - 1.0 / influence_radius) * (1.0 / (distance ** 2))

        force_x += magnitude * (dx / (distance + obstacle_radius))
        force_y += magnitude * (dy / (distance + obstacle_radius))

    return force_x, force_y

def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))