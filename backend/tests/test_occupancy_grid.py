# test_occupancy_grid.py
# Unit tests for the Stage 5a occupancy grid mapping
# (core/mapping/occupancy_grid.py).

import math
import pytest

from core.mapping.occupancy_grid import OccupancyGrid
from core.state import Pose


@pytest.fixture
def bounds():
    return {"min_x": -5.0, "max_x": 5.0, "min_y": -5.0, "max_y": 5.0}


def make_scan(angles, distances, max_range=5.0):
    return {"angles": angles, "distances": distances, "max_range": max_range}


class TestGridSetup:
    def test_grid_dimensions_match_bounds(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=1.0)

        assert grid.width_cells == 10
        assert grid.height_cells == 10

    def test_all_cells_start_unknown(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.5)

        for col in range(grid.width_cells):
            for row in range(grid.height_cells):
                assert grid.get_probability((col, row)) == pytest.approx(0.5)
                assert grid.classify((col, row)) == "unknown"

    def test_coordinate_round_trip(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.5)

        cell = grid.world_to_grid(1.3, -2.1)
        recovered_x, recovered_y = grid.grid_to_world(cell)

        assert abs(recovered_x - 1.3) <= 0.5
        assert abs(recovered_y - (-2.1)) <= 0.5

    def test_cell_outside_bounds_reports_unknown(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.5)

        assert grid.get_probability((-1, 0)) == pytest.approx(0.5)
        assert grid.classify((999, 999)) == "unknown"


class TestSingleRayUpdate:
    def test_ray_that_hits_marks_endpoint_occupied(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.2)
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        # Single ray straight ahead (angle 0), hits something at distance 2.0
        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)
        grid.update_from_scan(pose, scan)

        hit_cell = grid.world_to_grid(2.0, 0.0)
        assert grid.classify(hit_cell) == "occupied"

    def test_ray_that_hits_marks_path_free(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.2)
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)
        grid.update_from_scan(pose, scan)

        midpoint_cell = grid.world_to_grid(1.0, 0.0)
        assert grid.classify(midpoint_cell) == "free"

    def test_ray_that_reaches_max_range_does_not_mark_occupied(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.2)
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        # Ray reaches max_range without hitting anything - no obstacle evidence
        scan = make_scan(angles=[0.0], distances=[5.0], max_range=5.0)
        grid.update_from_scan(pose, scan)

        end_cell = grid.world_to_grid(5.0, 0.0)
        assert grid.classify(end_cell) != "occupied"

    def test_ray_that_reaches_max_range_still_marks_path_free(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.2)
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        scan = make_scan(angles=[0.0], distances=[5.0], max_range=5.0)
        grid.update_from_scan(pose, scan)

        near_cell = grid.world_to_grid(1.0, 0.0)
        assert grid.classify(near_cell) == "free"

    def test_ray_direction_respects_vehicle_heading(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.2)
        # Vehicle facing +y (theta = pi/2), ray at relative angle 0 -> points +y
        pose = Pose(x=0.0, y=0.0, theta=math.pi / 2)

        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)
        grid.update_from_scan(pose, scan)

        hit_cell = grid.world_to_grid(0.0, 2.0)
        assert grid.classify(hit_cell) == "occupied"

        # Cell along +x (where the ray would have gone if heading were 0)
        # should remain unaffected
        unaffected_cell = grid.world_to_grid(2.0, 0.0)
        assert grid.classify(unaffected_cell) == "unknown"

    def test_cell_outside_grid_bounds_does_not_crash(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.2)
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        # Ray that would land far outside the grid's bounds
        scan = make_scan(angles=[0.0], distances=[100.0], max_range=100.0)
        grid.update_from_scan(pose, scan)  # Should not raise


class TestRepeatedUpdatesIncreaseConfidence:
    def test_repeated_hits_increase_occupied_probability(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.2)
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)

        hit_cell = grid.world_to_grid(2.0, 0.0)

        grid.update_from_scan(pose, scan)
        probability_after_one = grid.get_probability(hit_cell)

        for _ in range(5):
            grid.update_from_scan(pose, scan)
        probability_after_several = grid.get_probability(hit_cell)

        assert probability_after_several > probability_after_one
        assert probability_after_several > 0.9

    def test_repeated_misses_decrease_probability_toward_free(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.2)
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        scan = make_scan(angles=[0.0], distances=[5.0], max_range=5.0)  # Always a miss

        target_cell = grid.world_to_grid(1.0, 0.0)

        for _ in range(10):
            grid.update_from_scan(pose, scan)

        probability = grid.get_probability(target_cell)
        assert probability < 0.3

    def test_log_odds_are_clamped_and_do_not_overflow(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.2)
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)

        # Many repeated hits should not cause overflow or errors when
        # computing probability (exp() of an unbounded log-odds would
        # eventually overflow).
        for _ in range(1000):
            grid.update_from_scan(pose, scan)

        hit_cell = grid.world_to_grid(2.0, 0.0)
        probability = grid.get_probability(hit_cell)

        assert 0.0 <= probability <= 1.0


class TestMultiRayScan:
    def test_scan_with_multiple_rays_updates_multiple_cells(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.2)
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        scan = make_scan(
            angles=[0.0, math.pi / 2, math.pi, -math.pi / 2],
            distances=[2.0, 2.0, 2.0, 2.0],
            max_range=5.0,
        )
        grid.update_from_scan(pose, scan)

        assert grid.classify(grid.world_to_grid(2.0, 0.0)) == "occupied"
        assert grid.classify(grid.world_to_grid(0.0, 2.0)) == "occupied"
        assert grid.classify(grid.world_to_grid(-2.0, 0.0)) == "occupied"
        assert grid.classify(grid.world_to_grid(0.0, -2.0)) == "occupied"


class TestToDict:
    def test_to_dict_returns_expected_shape(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.5)
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)
        grid.update_from_scan(pose, scan)

        result = grid.to_dict()

        assert set(result.keys()) == {"cell_size", "bounds", "cells"}
        assert result["cell_size"] == 0.5
        assert result["bounds"] == bounds
        assert isinstance(result["cells"], list)

    def test_to_dict_omits_fully_unknown_cells(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=1.0)
        # No scans applied - every cell should still be at log-odds 0.0

        result = grid.to_dict()

        assert result["cells"] == []

    def test_to_dict_cells_have_expected_fields(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.5)
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)
        grid.update_from_scan(pose, scan)

        result = grid.to_dict()

        assert len(result["cells"]) > 0
        for cell in result["cells"]:
            assert set(cell.keys()) == {"x", "y", "state"}
            assert cell["state"] in {"free", "occupied"}

    def test_to_dict_includes_both_free_and_occupied_cells(self, bounds):
        grid = OccupancyGrid(bounds, cell_size=0.2)
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)

        # Multiple updates to push cells past the classification thresholds
        for _ in range(5):
            grid.update_from_scan(pose, scan)

        result = grid.to_dict()
        states = {cell["state"] for cell in result["cells"]}

        assert "occupied" in states
        assert "free" in states