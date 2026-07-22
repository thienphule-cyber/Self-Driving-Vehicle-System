import math
from typing import Dict, Any, List, Tuple

from core.state import Pose
from core.config import (
    OCCUPANCY_GRID_CELL_SIZE,
    OCCUPANCY_LOG_ODDS_OCCUPIED,
    OCCUPANCY_LOG_ODDS_FREE,
    OCCUPANCY_LOG_ODDS_MIN,
    OCCUPANCY_LOG_ODDS_MAX,
    OCCUPANCY_FREE_THRESHOLD,
    OCCUPANCY_OCCUPIED_THRESHOLD,
)

class OccupancyGrid:
    def __init__(
        self,
        bounds: Dict[str, float],
        cell_size: float = OCCUPANCY_GRID_CELL_SIZE,
    ) -> None:
        self.bounds = bounds
        self.cell_size = cell_size

        self.width_cells = int(math.ceil((bounds["max_x"] - bounds["min_x"]) / cell_size))
        self.height_cells = int(math.ceil((bounds["max_y"] - bounds["min_y"]) / cell_size))

        # All cells start at log-odds 0.0 = perfectly unknown (50% probability)
        self._log_odds: List[List[float]] = [
            [0.0 for _ in range(self.height_cells)] for _ in range(self.width_cells)
        ]

    def world_to_grid(self, x: float, y: float) -> Tuple[int, int]:
        col = int((x - self.bounds["min_x"]) / self.cell_size)
        row = int((y - self.bounds["min_y"]) / self.cell_size)
        return col, row

    def grid_to_world(self, cell: Tuple[int, int]) -> Tuple[float, float]:
        col, row = cell
        x = self.bounds["min_x"] + (col + 0.5) * self.cell_size
        y = self.bounds["min_y"] + (row + 0.5) * self.cell_size
        return x, y

    def is_within_bounds(self, cell: Tuple[int, int]) -> bool:
        col, row = cell
        return 0 <= col < self.width_cells and 0 <= row < self.height_cells
    
    def update_from_scan(self, pose: Pose, lidar_scan: Dict[str, Any]) -> None:
        angles = lidar_scan["angles"]
        distances = lidar_scan["distances"]
        max_range = lidar_scan["max_range"]

        for angle, distance in zip(angles, distances):
            world_angle = pose.theta + angle
            hit_occurred = distance < max_range - 1e-6

            self._update_ray(pose.x, pose.y, world_angle, distance, hit_occurred)

    def _update_ray(
        self, origin_x: float, origin_y: float, angle: float, distance: float, hit_occurred: bool
    ) -> None:
        direction_x = math.cos(angle)
        direction_y = math.sin(angle)

        # Step along the ray in cell_size increments, marking each
        # traversed cell as more likely free (this is the ray's "free
        # space carving" - the space between the sensor and the obstacle,
        # or between the sensor and max_range if nothing was hit).
        num_steps = max(1, int(distance / self.cell_size))

        for step in range(num_steps):
            step_distance = step * self.cell_size
            sample_x = origin_x + direction_x * step_distance
            sample_y = origin_y + direction_y * step_distance

            cell = self.world_to_grid(sample_x, sample_y)
            self._apply_log_odds_update(cell, OCCUPANCY_LOG_ODDS_FREE)

        if hit_occurred:
            hit_x = origin_x + direction_x * distance
            hit_y = origin_y + direction_y * distance
            hit_cell = self.world_to_grid(hit_x, hit_y)
            self._apply_log_odds_update(hit_cell, OCCUPANCY_LOG_ODDS_OCCUPIED)

    def _apply_log_odds_update(self, cell: Tuple[int, int], delta: float) -> None:
        if not self.is_within_bounds(cell):
            return

        col, row = cell
        updated = self._log_odds[col][row] + delta
        self._log_odds[col][row] = max(OCCUPANCY_LOG_ODDS_MIN, min(OCCUPANCY_LOG_ODDS_MAX, updated))

    def get_probability(self, cell: Tuple[int, int]) -> float:
        """Converts a cell's log-odds value to a probability in [0, 1] via the sigmoid function."""
        if not self.is_within_bounds(cell):
            return 0.5  # Unknown by definition outside the mapped area

        col, row = cell
        log_odds = self._log_odds[col][row]
        return 1.0 / (1.0 + math.exp(-log_odds))
    
    def classify(self, cell: Tuple[int, int]) -> str:
        """Returns 'free', 'occupied', or 'unknown' based on probability thresholds."""
        probability = self.get_probability(cell)

        if probability >= OCCUPANCY_OCCUPIED_THRESHOLD:
            return "occupied"
        elif probability <= OCCUPANCY_FREE_THRESHOLD:
            return "free"
        else:
            return "unknown"
        
    def to_dict(self) -> Dict[str, Any]:
        cells = []

        for col in range(self.width_cells):
            for row in range(self.height_cells):
                log_odds = self._log_odds[col][row]
                if log_odds == 0.0:
                    continue  # Still fully unknown, skip to reduce payload size

                classification = self.classify((col, row))
                if classification == "unknown":
                    continue  # Explored but inconclusive, still skip for payload size

                world_x, world_y = self.grid_to_world((col, row))
                cells.append({
                    "x": world_x,
                    "y": world_y,
                    "state": classification,
                })

        return {
            "cell_size": self.cell_size,
            "bounds": self.bounds,
            "cells": cells,
        }