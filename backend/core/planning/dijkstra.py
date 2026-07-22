import heapq
import math
import time
from typing import Tuple, Dict, List, Optional

from core.planning.grid_map import GridMap
from core.planning.planner_base import PlanningResult

def plan(grid_map: GridMap, start: Tuple[float, float], goal: Tuple[float, float]) -> PlanningResult:
    start_time = time.perf_counter()

    start_cell = grid_map.world_to_grid(*start)
    goal_cell = grid_map.world_to_grid(*goal)

    if not grid_map.is_free(start_cell) or not grid_map.is_free(goal_cell):
        return PlanningResult(success=False, algorithm="dijkstra")

    distances: Dict[Tuple[int, int], float] = {start_cell: 0.0}
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    visited = set()

    priority_queue = [(0.0, start_cell)]
    nodes_explored = 0

    while priority_queue:
        current_distance, current_cell = heapq.heappop(priority_queue)

        if current_cell in visited:
            continue
        visited.add(current_cell)
        nodes_explored += 1

        if current_cell == goal_cell:
            break

        for neighbor, step_cost in grid_map.neighbors(current_cell):
            if neighbor in visited:
                continue

            new_distance = current_distance + step_cost
            if new_distance < distances.get(neighbor, math.inf):
                distances[neighbor] = new_distance
                came_from[neighbor] = current_cell
                heapq.heappush(priority_queue, (new_distance, neighbor))

    planning_time = time.perf_counter() - start_time

    if goal_cell not in came_from and goal_cell != start_cell:
        return PlanningResult(
            success=False,
            planning_time_seconds=planning_time,
            nodes_explored=nodes_explored,
            algorithm="dijkstra",
        )

    path_cells = _reconstruct_path(came_from, start_cell, goal_cell)
    path_world = [grid_map.grid_to_world(cell) for cell in path_cells]
    path_length = _compute_path_length(path_world)

    return PlanningResult(
        success=True,
        path=path_world,
        planning_time_seconds=planning_time,
        nodes_explored=nodes_explored,
        path_length_meters=path_length,
        algorithm="dijkstra",
    )

def _reconstruct_path(
    came_from: Dict[Tuple[int, int], Tuple[int, int]],
    start: Tuple[int, int],
    goal: Tuple[int, int],
) -> List[Tuple[int, int]]:
    path = [goal]
    current = goal
    while current != start:
        current = came_from[current]
        path.append(current)
    path.reverse()
    return path

def _compute_path_length(path_world: List[Tuple[float, float]]) -> float:
    length = 0.0
    for i in range(1, len(path_world)):
        x1, y1 = path_world[i - 1]
        x2, y2 = path_world[i]
        length += math.hypot(x2 - x1, y2 - y1)
    return length