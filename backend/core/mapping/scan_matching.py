import math
from typing import Dict, Any, List, Tuple

from core.state import Pose
from core.mapping.occupancy_grid import OccupancyGrid
from core.config import (
    SCAN_MATCH_POSITION_SEARCH_RANGE,
    SCAN_MATCH_POSITION_STEP,
    SCAN_MATCH_ANGLE_SEARCH_RANGE,
    SCAN_MATCH_ANGLE_STEP,
    SCAN_MATCH_MIN_SCORE_IMPROVEMENT,
)

def match_scan_to_map(
    pose_estimate: Pose,
    lidar_scan: Dict[str, Any],
    occupancy_grid: OccupancyGrid,
) -> Tuple[Pose, float, float]:
    baseline_score = _score_pose(pose_estimate, lidar_scan, occupancy_grid)

    best_pose = pose_estimate
    best_score = baseline_score

    for dx in _search_offsets(SCAN_MATCH_POSITION_SEARCH_RANGE, SCAN_MATCH_POSITION_STEP):
        for dy in _search_offsets(SCAN_MATCH_POSITION_SEARCH_RANGE, SCAN_MATCH_POSITION_STEP):
            for dtheta in _search_offsets(SCAN_MATCH_ANGLE_SEARCH_RANGE, SCAN_MATCH_ANGLE_STEP):
                if dx == 0.0 and dy == 0.0 and dtheta == 0.0:
                    continue  # Already scored as the baseline above

                candidate = Pose(
                    x=pose_estimate.x + dx,
                    y=pose_estimate.y + dy,
                    theta=pose_estimate.theta + dtheta,
                )

                score = _score_pose(candidate, lidar_scan, occupancy_grid)

                if score > best_score:
                    best_score = score
                    best_pose = candidate

    return best_pose, best_score, baseline_score

def should_apply_correction(baseline_score: float, corrected_score: float) -> bool:
    return (corrected_score - baseline_score) >= SCAN_MATCH_MIN_SCORE_IMPROVEMENT

def _score_pose(pose: Pose, lidar_scan: Dict[str, Any], occupancy_grid: OccupancyGrid) -> float:
    angles = lidar_scan["angles"]
    distances = lidar_scan["distances"]
    max_range = lidar_scan["max_range"]

    total_score = 0.0

    for angle, distance in zip(angles, distances):
        if distance >= max_range - 1e-6:
            continue  # No hit on this ray - nothing to match against

        world_angle = pose.theta + angle
        hit_x = pose.x + math.cos(world_angle) * distance
        hit_y = pose.y + math.sin(world_angle) * distance

        cell = occupancy_grid.world_to_grid(hit_x, hit_y)
        total_score += occupancy_grid.get_probability(cell)

    return total_score

def _search_offsets(search_range: float, step: float) -> List[float]:
    if step <= 0:
        return [0.0]

    offsets = []
    value = -search_range
    while value <= search_range + 1e-9:
        offsets.append(round(value, 6))
        value += step
    return offsets