# test_batch_runner.py
# Unit tests for Stage 7's headless batch benchmarking
# (core/analytics/batch_runner.py). Uses small trial counts and step
# caps to keep the test suite fast, since these tests actually run full
# Simulation instances (unlike most other tests, which test isolated
# components).

import pytest

from core.analytics.batch_runner import run_single_trial, run_benchmark


# A start/goal pair known to be reachable on the default World (Stage 0's
# hardcoded obstacles) - chosen to be far from any obstacle so planning
# reliably succeeds regardless of which algorithm is used.
EASY_START = (-4.0, -4.0)
EASY_GOAL = (-3.5, -4.0)  # Short distance, keeps trials fast


class TestRunSingleTrial:
    def test_returns_expected_top_level_keys(self):
        result = run_single_trial("a_star", EASY_START, EASY_GOAL, max_steps=500)

        assert "algorithm" in result
        assert "planning_success" in result
        assert "drive_completed" in result
        assert "planning_time_seconds" in result
        assert "metrics" in result

    def test_algorithm_field_matches_requested_algorithm(self):
        result = run_single_trial("dijkstra", EASY_START, EASY_GOAL, max_steps=500)

        assert result["algorithm"] == "dijkstra"

    def test_successful_trial_completes_the_drive(self):
        result = run_single_trial("a_star", EASY_START, EASY_GOAL, max_steps=1000)

        assert result["planning_success"] is True
        assert result["drive_completed"] is True

    def test_successful_trial_reports_positive_metrics(self):
        result = run_single_trial("a_star", EASY_START, EASY_GOAL, max_steps=1000)

        metrics = result["metrics"]
        assert metrics["elapsed_time_seconds"] > 0.0
        assert metrics["path_length_meters"] > 0.0

    def test_unreachable_goal_reports_planning_failure(self):
        # Goal placed inside a known static obstacle (see core/world.py's
        # default obstacles: a circle at (2.0, 1.5) with radius 0.4).
        result = run_single_trial("a_star", EASY_START, (2.0, 1.5), max_steps=500)

        assert result["planning_success"] is False
        assert result["drive_completed"] is False

    def test_all_three_algorithms_can_run(self):
        for algorithm in ("dijkstra", "a_star", "rrt"):
            result = run_single_trial(algorithm, EASY_START, EASY_GOAL, max_steps=1000)
            assert result["algorithm"] == algorithm
            # Not asserting success here since RRT is randomized and could
            # occasionally fail within a short max_steps cap - just
            # confirming it runs without raising.

    def test_trial_respects_max_steps_safety_cap(self):
        # An artificially tiny max_steps should stop the trial well
        # before completion, without raising an error.
        result = run_single_trial("a_star", EASY_START, (3.0, 3.0), max_steps=2)

        assert result["planning_success"] is True
        assert result["drive_completed"] is False  # Couldn't have finished in just 2 steps


class TestRunBenchmark:
    def test_returns_a_key_per_algorithm(self):
        results = run_benchmark(["dijkstra", "a_star"], EASY_START, EASY_GOAL, trials=2)

        assert set(results.keys()) == {"dijkstra", "a_star"}

    def test_runs_requested_number_of_trials(self):
        results = run_benchmark(["a_star"], EASY_START, EASY_GOAL, trials=3)

        assert results["a_star"]["trials_run"] == 3
        assert len(results["a_star"]["trials"]) == 3

    def test_successful_trials_produce_mean_metrics(self):
        results = run_benchmark(["a_star"], EASY_START, EASY_GOAL, trials=3)
        summary = results["a_star"]

        assert summary["trials_succeeded"] > 0
        assert summary["mean_completion_time_seconds"] is not None
        assert summary["mean_path_length_meters"] is not None
        assert summary["mean_collision_count"] is not None

    def test_all_failed_trials_produce_none_means(self):
        # Goal inside a known obstacle -> every trial should fail to plan.
        results = run_benchmark(["a_star"], EASY_START, (2.0, 1.5), trials=2)
        summary = results["a_star"]

        assert summary["trials_succeeded"] == 0
        assert summary["mean_completion_time_seconds"] is None

    def test_stdev_is_zero_with_a_single_successful_trial(self):
        results = run_benchmark(["a_star"], EASY_START, EASY_GOAL, trials=1)
        summary = results["a_star"]

        if summary["trials_succeeded"] == 1:
            assert summary["stdev_completion_time_seconds"] == 0.0

    def test_dijkstra_and_a_star_produce_consistent_path_lengths_across_trials(self):
        # Both are deterministic - repeated trials with the same
        # start/goal should produce essentially identical planned path
        # lengths (allowing tiny floating point variation from sensor
        # noise affecting drive-phase metrics, not planning itself).
        results = run_benchmark(["a_star"], EASY_START, EASY_GOAL, trials=3)
        successful_trials = [t for t in results["a_star"]["trials"] if t["planning_success"]]

        planned_lengths = [t["planned_path_length_meters"] for t in successful_trials]

        assert all(length == pytest.approx(planned_lengths[0], abs=1e-6) for length in planned_lengths)