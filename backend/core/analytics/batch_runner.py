# batch_runner.py
# Stage 7: runs the simulation HEADLESSLY - no Flask API, no frontend,
# no wall-clock synchronization - to statistically compare planning
# algorithms (Dijkstra/A*/RRT) across many repeated trials quickly. A
# single trial that would take ~10-20 real seconds to drive through the
# browser runs in a small fraction of that time here, since the loop
# just calls Simulation.step() back-to-back with no sleep().
#
# This intentionally bypasses api/server.py and api/routes.py entirely -
# it constructs and drives a Simulation object directly, the same way
# tests/test_simulation.py does, just repeated many times with timing
# and outcome recorded per trial.

import statistics
from typing import Dict, Any, List, Tuple, Optional

from core.simulation import Simulation
from core.analytics.metrics_recorder import MetricsRecorder
from core.config import SIMULATION_TIMESTEP_SECONDS, BENCHMARK_MAX_STEPS, BENCHMARK_DEFAULT_TRIALS


def run_single_trial(
    algorithm: str,
    start: Tuple[float, float],
    goal: Tuple[float, float],
    max_steps: int = BENCHMARK_MAX_STEPS,
) -> Dict[str, Any]:
    """
    Runs one full trial: plans a path with the given algorithm, drives
    the vehicle autonomously along it, and records metrics until the
    vehicle finishes the path or max_steps is reached (a safety cap in
    case a planner produces no path or the vehicle never converges).
    Returns a dict combining the planning result and the drive metrics.
    """
    simulation = Simulation()  # Fresh instance per trial - clean state, no cross-trial contamination

    # The vehicle always initializes at (0, 0, 0) regardless of the
    # requested `start` point (see core/vehicle.py's default pose) - it
    # must be placed at `start` explicitly here, or Pure Pursuit ends up
    # driving from the origin toward a path that begins somewhere else
    # entirely, potentially never converging within any reasonable step
    # budget. This mismatch never surfaces when driving through the
    # browser (main.js always uses the vehicle's CURRENT pose as the
    # planning start - see planning-client.js since Stage 3), which is
    # why it only showed up here, where an arbitrary start point can be
    # requested independently of where the vehicle actually is.
    simulation.vehicle.pose.x = start[0]
    simulation.vehicle.pose.y = start[1]

    recorder = MetricsRecorder()

    planning_result = _plan_with_algorithm(simulation, algorithm, start, goal)

    if not planning_result["success"]:
        return {
            "algorithm": algorithm,
            "planning_success": False,
            "drive_completed": False,
            "planning_time_seconds": planning_result["planning_time_seconds"],
            "metrics": recorder.get_summary(),
        }

    path = [(point["x"], point["y"]) for point in planning_result["path"]]
    started = simulation.start_autonomous_drive(path)

    if not started:
        return {
            "algorithm": algorithm,
            "planning_success": True,
            "drive_completed": False,
            "planning_time_seconds": planning_result["planning_time_seconds"],
            "metrics": recorder.get_summary(),
        }

    drive_completed = False
    for _ in range(max_steps):
        simulation.step(SIMULATION_TIMESTEP_SECONDS)

        state = simulation.get_state()
        obstacles = state["world"]["obstacles"] + state["autonomous"]["dynamic_obstacles"]
        pose = simulation.vehicle.pose

        localization_drift = _compute_drift(state["localization"])

        recorder.update(pose, SIMULATION_TIMESTEP_SECONDS, obstacles, localization_drift=localization_drift)

        if state["autonomous"]["mode"] == "manual":
            # Simulation.step() automatically switches back to "manual"
            # once the path is finished (see core/simulation.py) - this
            # is the trial's natural end condition.
            drive_completed = True
            break

    return {
        "algorithm": algorithm,
        "planning_success": True,
        "drive_completed": drive_completed,
        "planning_time_seconds": planning_result["planning_time_seconds"],
        "planned_path_length_meters": planning_result["path_length_meters"],
        "metrics": recorder.get_summary(),
    }


def run_benchmark(
    algorithms: List[str],
    start: Tuple[float, float],
    goal: Tuple[float, float],
    trials: int = BENCHMARK_DEFAULT_TRIALS,
) -> Dict[str, Any]:
    """
    Runs `trials` repeated trials for each algorithm and aggregates
    results. RRT's trials will naturally vary (randomized algorithm,
    unseeded here on purpose - see docs/stage7-notes.md); Dijkstra/A*
    trials will be identical to each other since they're deterministic,
    but are still run `trials` times each for symmetry in the output
    and to keep drive-phase metrics (which do have some sensor noise)
    consistent in how they're aggregated across algorithms.
    """
    results: Dict[str, Any] = {}

    for algorithm in algorithms:
        trial_results = [run_single_trial(algorithm, start, goal) for _ in range(trials)]
        results[algorithm] = _aggregate_trials(algorithm, trial_results)

    return results


def _plan_with_algorithm(
    simulation: Simulation, algorithm: str, start: Tuple[float, float], goal: Tuple[float, float]
) -> Dict[str, Any]:
    from core.planning import dijkstra, a_star, rrt

    grid_map = simulation.get_grid_map()
    world = simulation.get_world()

    if algorithm == "dijkstra":
        result = dijkstra.plan(grid_map, start, goal)
    elif algorithm == "a_star":
        result = a_star.plan(grid_map, start, goal)
    elif algorithm == "rrt":
        result = rrt.plan(world, start, goal)
    else:
        raise ValueError(f"Unknown algorithm: {algorithm}")

    return result.to_dict()


def _compute_drift(localization: Dict[str, Any]) -> Optional[float]:
    if not localization or not localization.get("ground_truth") or not localization.get("estimate"):
        return None

    truth = localization["ground_truth"]
    estimate = localization["estimate"]

    dx = truth["x"] - estimate["x"]
    dy = truth["y"] - estimate["y"]
    return (dx ** 2 + dy ** 2) ** 0.5


def _aggregate_trials(algorithm: str, trial_results: List[Dict[str, Any]]) -> Dict[str, Any]:
    successful = [t for t in trial_results if t["planning_success"] and t["drive_completed"]]

    summary: Dict[str, Any] = {
        "algorithm": algorithm,
        "trials_run": len(trial_results),
        "trials_succeeded": len(successful),
        "trials": trial_results,
    }

    if not successful:
        summary["mean_completion_time_seconds"] = None
        summary["mean_path_length_meters"] = None
        summary["mean_collision_count"] = None
        summary["mean_planning_time_seconds"] = None
        return summary

    completion_times = [t["metrics"]["elapsed_time_seconds"] for t in successful]
    path_lengths = [t["metrics"]["path_length_meters"] for t in successful]
    collision_counts = [t["metrics"]["collision_count"] for t in successful]
    planning_times = [t["planning_time_seconds"] for t in successful]

    summary["mean_completion_time_seconds"] = statistics.mean(completion_times)
    summary["mean_path_length_meters"] = statistics.mean(path_lengths)
    summary["mean_collision_count"] = statistics.mean(collision_counts)
    summary["mean_planning_time_seconds"] = statistics.mean(planning_times)

    if len(successful) > 1:
        summary["stdev_completion_time_seconds"] = statistics.stdev(completion_times)
        summary["stdev_path_length_meters"] = statistics.stdev(path_lengths)
    else:
        summary["stdev_completion_time_seconds"] = 0.0
        summary["stdev_path_length_meters"] = 0.0

    return summary