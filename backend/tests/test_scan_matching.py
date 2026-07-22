import math
import pytest

from core.mapping.scan_matching import match_scan_to_map, should_apply_correction
from core.mapping.occupancy_grid import OccupancyGrid
from core.state import Pose

@pytest.fixture
def bounds():
    return {"min_x": -5.0, "max_x": 5.0, "min_y": -5.0, "max_y": 5.0}


def make_scan(angles, distances, max_range=5.0):
    return {"angles": angles, "distances": distances, "max_range": max_range}

def build_map_with_known_obstacle(bounds, obstacle_x, obstacle_y, from_pose=None):
    grid = OccupancyGrid(bounds, cell_size=0.2)
    pose = from_pose or Pose(x=0.0, y=0.0, theta=0.0)

    distance = math.hypot(obstacle_x - pose.x, obstacle_y - pose.y)
    angle = math.atan2(obstacle_y - pose.y, obstacle_x - pose.x) - pose.theta

    scan = make_scan(angles=[angle], distances=[distance], max_range=5.0)

    for _ in range(10):
        grid.update_from_scan(pose, scan)

    return grid

class TestScoringBehavior:
    def test_pose_at_true_position_scores_higher_than_far_off_pose(self, bounds):
        occupancy_grid = build_map_with_known_obstacle(bounds, obstacle_x=2.0, obstacle_y=0.0)

        true_pose = Pose(x=0.0, y=0.0, theta=0.0)
        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)

        # A pose offset far enough that the ray would land on a
        # completely different (unmapped) part of the grid
        wrong_pose = Pose(x=0.0, y=2.0, theta=0.0)

        best_pose, best_score, baseline_score = match_scan_to_map(true_pose, scan, occupancy_grid)
        _, _, wrong_baseline_score = match_scan_to_map(wrong_pose, scan, occupancy_grid)

        assert baseline_score > wrong_baseline_score

    def test_empty_map_gives_neutral_score_everywhere(self, bounds):
        # On a completely unmapped grid, every cell is "unknown" (log-odds
        # 0.0 -> probability 0.5, not 0.0). A single ray hitting one
        # unknown cell should score exactly 0.5, the neutral midpoint -
        # not 0.0, which would incorrectly imply "confidently free."
        empty_grid = OccupancyGrid(bounds, cell_size=0.2)
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)

        _, best_score, baseline_score = match_scan_to_map(pose, scan, empty_grid)

        assert baseline_score == pytest.approx(0.5, abs=1e-6)
        # Since every cell in an empty map is equally unknown (0.5), no
        # candidate pose can score higher than any other - best_score
        # should match the baseline.
        assert best_score == pytest.approx(0.5, abs=1e-6)

    def test_scan_with_no_hits_scores_zero(self, bounds):
        occupancy_grid = build_map_with_known_obstacle(bounds, obstacle_x=2.0, obstacle_y=0.0)
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        # All rays reach max_range - no hit points to match against
        scan = make_scan(angles=[0.0], distances=[5.0], max_range=5.0)

        _, best_score, baseline_score = match_scan_to_map(pose, scan, occupancy_grid)

        assert baseline_score == pytest.approx(0.0, abs=1e-6)

class TestCorrection:
    def test_slightly_offset_pose_can_be_corrected_toward_better_alignment(self, bounds):
        occupancy_grid = build_map_with_known_obstacle(bounds, obstacle_x=2.0, obstacle_y=0.0)

        # Pose slightly off from the true position where the obstacle was mapped
        slightly_off_pose = Pose(x=0.05, y=0.05, theta=0.0)
        scan = make_scan(angles=[0.0], distances=[math.hypot(2.0 - 0.05, -0.05)], max_range=5.0)

        best_pose, best_score, baseline_score = match_scan_to_map(slightly_off_pose, scan, occupancy_grid)

        # The search should find at least as good an alignment as the
        # starting pose already had (never worse).
        assert best_score >= baseline_score

    def test_returns_unchanged_pose_when_already_optimal(self, bounds):
        occupancy_grid = build_map_with_known_obstacle(bounds, obstacle_x=2.0, obstacle_y=0.0)
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)

        best_pose, best_score, baseline_score = match_scan_to_map(pose, scan, occupancy_grid)

        # If the original pose is already the best (or tied), best_pose
        # should remain very close to the original.
        if best_score == pytest.approx(baseline_score, abs=1e-9):
            assert best_pose.x == pytest.approx(pose.x, abs=1e-9)
            assert best_pose.y == pytest.approx(pose.y, abs=1e-9)

class TestShouldApplyCorrection:
    def test_returns_true_for_significant_improvement(self):
        assert should_apply_correction(baseline_score=1.0, corrected_score=5.0) is True

    def test_returns_false_for_negligible_improvement(self):
        assert should_apply_correction(baseline_score=1.0, corrected_score=1.1) is False

    def test_returns_false_when_score_is_equal(self):
        assert should_apply_correction(baseline_score=2.0, corrected_score=2.0) is False

    def test_returns_false_when_score_decreases(self):
        assert should_apply_correction(baseline_score=3.0, corrected_score=1.0) is False

    def test_guards_against_early_exploration_noise(self):
        # Early in exploration, scores are all near zero - a tiny
        # "improvement" between two near-zero scores should NOT be
        # treated as a meaningful correction.
        assert should_apply_correction(baseline_score=0.05, corrected_score=0.12) is False

class TestReturnShape:
    def test_returns_pose_score_and_baseline_tuple(self, bounds):
        occupancy_grid = build_map_with_known_obstacle(bounds, obstacle_x=2.0, obstacle_y=0.0)
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        scan = make_scan(angles=[0.0], distances=[2.0], max_range=5.0)

        result = match_scan_to_map(pose, scan, occupancy_grid)

        assert len(result) == 3
        best_pose, best_score, baseline_score = result
        assert isinstance(best_pose, Pose)
        assert isinstance(best_score, float)
        assert isinstance(baseline_score, float)

    def test_best_score_never_less_than_baseline(self, bounds):
        # The search always includes the original pose as a candidate
        # (the baseline itself), so best_score should never be lower.
        occupancy_grid = build_map_with_known_obstacle(bounds, obstacle_x=1.5, obstacle_y=1.5)
        pose = Pose(x=0.3, y=0.2, theta=0.1)
        scan = make_scan(
            angles=[0.0],
            distances=[math.hypot(1.5 - 0.3, 1.5 - 0.2)],
            max_range=5.0,
        )

        _, best_score, baseline_score = match_scan_to_map(pose, scan, occupancy_grid)

        assert best_score >= baseline_score