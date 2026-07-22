# rrt.py
# Rapidly-exploring Random Tree (RRT) planner operating directly on the
# World's continuous geometry - no grid discretization involved. Explores
# by randomly sampling points and incrementally growing a tree toward
# them, biased occasionally toward the goal to speed convergence.
#
# Unlike Dijkstra/A*, RRT does not guarantee the shortest path, and its
# output can vary between runs (randomized algorithm) - this is expected
# and part of what Stage 3's algorithm comparison is meant to illustrate.

import math
import random
import time
from typing import Tuple, List, Optional, Dict

from core.world import World, Obstacle
from core.planning.planner_base import PlanningResult
from core.config import (
    RRT_MAX_ITERATIONS,
    RRT_STEP_SIZE,
    RRT_GOAL_SAMPLE_RATE,
    RRT_GOAL_TOLERANCE,
    PLANNING_SAFETY_MARGIN,
)


class _Node:
    __slots__ = ("x", "y", "parent")

    def __init__(self, x: float, y: float, parent: Optional["_Node"] = None) -> None:
        self.x = x
        self.y = y
        self.parent = parent


def plan(
    world: World,
    start: Tuple[float, float],
    goal: Tuple[float, float],
    max_iterations: int = RRT_MAX_ITERATIONS,
    step_size: float = RRT_STEP_SIZE,
    goal_sample_rate: float = RRT_GOAL_SAMPLE_RATE,
    goal_tolerance: float = RRT_GOAL_TOLERANCE,
) -> PlanningResult:
    start_time = time.perf_counter()

    if _point_in_collision(start[0], start[1], world) or _point_in_collision(goal[0], goal[1], world):
        return PlanningResult(success=False, algorithm="rrt")

    start_node = _Node(start[0], start[1])
    nodes: List[_Node] = [start_node]
    nodes_explored = 0

    goal_node: Optional[_Node] = None

    for _ in range(max_iterations):
        nodes_explored += 1

        sample_x, sample_y = _sample_point(goal, world.bounds, goal_sample_rate)

        nearest_node = _find_nearest_node(nodes, sample_x, sample_y)
        new_x, new_y = _steer(nearest_node.x, nearest_node.y, sample_x, sample_y, step_size)

        if not world.bounds["min_x"] <= new_x <= world.bounds["max_x"]:
            continue
        if not world.bounds["min_y"] <= new_y <= world.bounds["max_y"]:
            continue

        if _segment_in_collision(nearest_node.x, nearest_node.y, new_x, new_y, world):
            continue

        new_node = _Node(new_x, new_y, parent=nearest_node)
        nodes.append(new_node)

        if math.hypot(new_x - goal[0], new_y - goal[1]) <= goal_tolerance:
            goal_node = new_node
            break

    planning_time = time.perf_counter() - start_time

    if goal_node is None:
        return PlanningResult(
            success=False,
            planning_time_seconds=planning_time,
            nodes_explored=nodes_explored,
            algorithm="rrt",
        )

    path_world = _reconstruct_path(goal_node)
    path_length = _compute_path_length(path_world)

    return PlanningResult(
        success=True,
        path=path_world,
        planning_time_seconds=planning_time,
        nodes_explored=nodes_explored,
        path_length_meters=path_length,
        algorithm="rrt",
    )


def _sample_point(
    goal: Tuple[float, float], bounds: Dict[str, float], goal_sample_rate: float
) -> Tuple[float, float]:
    if random.random() < goal_sample_rate:
        return goal
    x = random.uniform(bounds["min_x"], bounds["max_x"])
    y = random.uniform(bounds["min_y"], bounds["max_y"])
    return x, y


def _find_nearest_node(nodes: List[_Node], x: float, y: float) -> _Node:
    return min(nodes, key=lambda node: (node.x - x) ** 2 + (node.y - y) ** 2)


def _steer(from_x: float, from_y: float, to_x: float, to_y: float, step_size: float) -> Tuple[float, float]:
    distance = math.hypot(to_x - from_x, to_y - from_y)
    if distance <= step_size:
        return to_x, to_y
    angle = math.atan2(to_y - from_y, to_x - from_x)
    return from_x + math.cos(angle) * step_size, from_y + math.sin(angle) * step_size


def _point_in_collision(x: float, y: float, world: World) -> bool:
    for obstacle in world.obstacles:
        if _point_intersects_obstacle(x, y, obstacle):
            return True
    return False


def _point_intersects_obstacle(x: float, y: float, obstacle: Obstacle) -> bool:
    if obstacle.type == "circle":
        return math.hypot(x - obstacle.x, y - obstacle.y) <= obstacle.radius + PLANNING_SAFETY_MARGIN
    elif obstacle.type == "rectangle":
        half_w = obstacle.width / 2 + PLANNING_SAFETY_MARGIN
        half_h = obstacle.height / 2 + PLANNING_SAFETY_MARGIN
        return (
            obstacle.x - half_w <= x <= obstacle.x + half_w
            and obstacle.y - half_h <= y <= obstacle.y + half_h
        )
    return False


def _segment_in_collision(x1: float, y1: float, x2: float, y2: float, world: World) -> bool:
    """
    Collision-checks a line segment by sampling points along it at a
    resolution fine enough relative to obstacle sizes. Simple and
    sufficient for this simulation's obstacle scale.
    """
    segment_length = math.hypot(x2 - x1, y2 - y1)
    num_samples = max(2, int(segment_length / 0.05))

    for i in range(num_samples + 1):
        t = i / num_samples
        sample_x = x1 + (x2 - x1) * t
        sample_y = y1 + (y2 - y1) * t
        if _point_in_collision(sample_x, sample_y, world):
            return True
    return False


def _reconstruct_path(goal_node: _Node) -> List[Tuple[float, float]]:
    path = []
    current: Optional[_Node] = goal_node
    while current is not None:
        path.append((current.x, current.y))
        current = current.parent
    path.reverse()
    return path


def _compute_path_length(path_world: List[Tuple[float, float]]) -> float:
    length = 0.0
    for i in range(1, len(path_world)):
        x1, y1 = path_world[i - 1]
        x2, y2 = path_world[i]
        length += math.hypot(x2 - x1, y2 - y1)
    return length