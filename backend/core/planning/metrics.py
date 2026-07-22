# metrics.py
# Utility for comparing multiple PlanningResult objects side by side -
# used by the API layer when a request asks for all three algorithms to
# run against the same start/goal for comparison purposes.

from typing import List, Dict, Any

from core.planning.planner_base import PlanningResult


def compare_results(results: List[PlanningResult]) -> Dict[str, Any]:
    """
    Produces a comparison summary across multiple planning results
    (e.g. one from Dijkstra, one from A*, one from RRT), identifying the
    fastest algorithm and the shortest path among the successful runs.
    """
    successful = [r for r in results if r.success]

    summary: Dict[str, Any] = {
        "results": {r.algorithm: r.to_dict() for r in results},
        "fastest_algorithm": None,
        "shortest_path_algorithm": None,
    }

    if successful:
        fastest = min(successful, key=lambda r: r.planning_time_seconds)
        shortest = min(successful, key=lambda r: r.path_length_meters)
        summary["fastest_algorithm"] = fastest.algorithm
        summary["shortest_path_algorithm"] = shortest.algorithm

    return summary