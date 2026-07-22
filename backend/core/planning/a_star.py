# a_star.py
# A* algorithm on the discretized GridMap. Same structure as Dijkstra but
# guided by a Euclidean-distance heuristic toward the goal, typically
# exploring far fewer nodes for the same guaranteed-shortest-path result
# (since the heuristic is admissible/consistent on a uniform grid).

import heapq
import math
import time
from typing import Tuple, Dict, List

from core.planning.grid_map import GridMap
from core.planning.planner_base import PlanningResult


def _heuristic(cell_a: Tuple[int, int], cell_b: Tuple[int, int]) -> float:
    """Euclidean distance in grid-cell units - admissible for 8-connected
    movement since diagonal steps already cost sqrt(2)."""
    return math.hypot(cell_a[0] - cell_b[0], cell_a[1] - cell_b[1])


def plan(grid_map: GridMap, start: Tuple[float, float], goal: Tuple[float, float]) -> PlanningResult:
    start_time = time.perf_counter()

    start_cell = grid_map.world_to_grid(*start)
    goal_cell = grid_map.world_to_grid(*goal)

    if not grid_map.is_free(start_cell) or not grid_map.is_free(goal_cell):
        return PlanningResult(success=False, algorithm="a_star")

    g_score: Dict[Tuple[int, int], float] = {start_cell: 0.0}
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    visited = set()

    # Priority queue entries: (f_score, cell)
    priority_queue = [(_heuristic(start_cell, goal_cell), start_cell)]
    nodes_explored = 0

    while priority_queue:
        _, current_cell = heapq.heappop(priority_queue)

        if current_cell in visited:
            continue
        visited.add(current_cell)
        nodes_explored += 1

        if current_cell == goal_cell:
            break

        for neighbor, step_cost in grid_map.neighbors(current_cell):
            if neighbor in visited:
                continue

            tentative_g_score = g_score[current_cell] + step_cost
            if tentative_g_score < g_score.get(neighbor, math.inf):
                g_score[neighbor] = tentative_g_score
                came_from[neighbor] = current_cell
                f_score = tentative_g_score + _heuristic(neighbor, goal_cell)
                heapq.heappush(priority_queue, (f_score, neighbor))

    planning_time = time.perf_counter() - start_time

    if goal_cell not in came_from and goal_cell != start_cell:
        return PlanningResult(
            success=False,
            planning_time_seconds=planning_time,
            nodes_explored=nodes_explored,
            algorithm="a_star",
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
        algorithm="a_star",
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