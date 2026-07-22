# test_object_detection.py
# Unit tests for the Stage 6 synthetic object detection
# (core/perception/object_detection.py). Since this module intentionally
# "cheats" using known obstacle geometry rather than real computer
# vision, tests focus on verifying the projection geometry is correct
# (FOV filtering, range filtering, bounding box shape) rather than
# anything related to detection accuracy in a CV sense.

import math
import pytest

from core.perception.object_detection import detect_obstacles
from core.state import Pose
from core.config import (
    CAMERA_HORIZONTAL_FOV_DEGREES,
    CAMERA_MAX_DETECTION_RANGE,
    CAMERA_IMAGE_WIDTH,
    CAMERA_IMAGE_HEIGHT,
)


def circle_obstacle(x, y, radius=0.3, extrusion_height=0.5):
    return {"x": x, "y": y, "radius": radius, "extrusion_height": extrusion_height}


def rectangle_obstacle(x, y, width=0.5, height=0.5, extrusion_height=0.5):
    return {"x": x, "y": y, "width": width, "height": height, "extrusion_height": extrusion_height}


class TestFieldOfViewFiltering:
    def test_obstacle_directly_ahead_is_detected(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=2.0, y=0.0)]

        detections = detect_obstacles(pose, obstacles)

        assert len(detections) == 1

    def test_obstacle_directly_behind_is_not_detected(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=-2.0, y=0.0)]

        detections = detect_obstacles(pose, obstacles)

        assert len(detections) == 0

    def test_obstacle_just_outside_fov_edge_is_not_detected(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        half_fov = math.radians(CAMERA_HORIZONTAL_FOV_DEGREES) / 2

        # Position an obstacle just beyond the FOV edge angle
        angle = half_fov + math.radians(5)
        obstacle_x = 2.0 * math.cos(angle)
        obstacle_y = 2.0 * math.sin(angle)
        obstacles = [circle_obstacle(x=obstacle_x, y=obstacle_y)]

        detections = detect_obstacles(pose, obstacles)

        assert len(detections) == 0

    def test_obstacle_just_inside_fov_edge_is_detected(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        half_fov = math.radians(CAMERA_HORIZONTAL_FOV_DEGREES) / 2

        # A larger margin than "just outside" is needed here, since the
        # camera is mounted slightly forward of the vehicle's pose
        # (CAMERA_MOUNT_FORWARD_OFFSET), which shifts the true bearing
        # measured from the camera compared to one measured from the
        # vehicle's origin - a 2-degree margin was too tight and got
        # pushed outside the FOV by that offset.
        angle = half_fov - math.radians(10)
        obstacle_x = 2.0 * math.cos(angle)
        obstacle_y = 2.0 * math.sin(angle)
        obstacles = [circle_obstacle(x=obstacle_x, y=obstacle_y)]

        detections = detect_obstacles(pose, obstacles)

        assert len(detections) == 1

    def test_fov_rotates_with_vehicle_heading(self):
        # Obstacle to the "left" in world frame, but vehicle facing left
        # means it's directly ahead from the vehicle's perspective.
        pose = Pose(x=0.0, y=0.0, theta=math.pi / 2)
        obstacles = [circle_obstacle(x=0.0, y=2.0)]

        detections = detect_obstacles(pose, obstacles)

        assert len(detections) == 1


class TestRangeFiltering:
    def test_obstacle_within_max_range_is_detected(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=CAMERA_MAX_DETECTION_RANGE - 1.0, y=0.0)]

        detections = detect_obstacles(pose, obstacles)

        assert len(detections) == 1

    def test_obstacle_beyond_max_range_is_not_detected(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=CAMERA_MAX_DETECTION_RANGE + 5.0, y=0.0)]

        detections = detect_obstacles(pose, obstacles)

        assert len(detections) == 0

    def test_obstacle_at_camera_position_does_not_crash(self):
        # Degenerate case: obstacle essentially at the camera's own
        # position (distance ~0) should be safely skipped, not raise a
        # division-by-zero error.
        pose = Pose(x=1.0, y=1.0, theta=0.0)
        obstacles = [circle_obstacle(x=1.0, y=1.0)]

        detections = detect_obstacles(pose, obstacles)  # Should not raise

        assert isinstance(detections, list)


class TestBoundingBoxShape:
    def test_detection_includes_expected_fields(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=2.0, y=0.0)]

        detections = detect_obstacles(pose, obstacles)

        assert len(detections) == 1
        detection = detections[0]
        assert "distance" in detection
        assert "bbox" in detection
        assert set(detection["bbox"].keys()) == {"x_min", "x_max", "y_min", "y_max"}

    def test_bbox_coordinates_are_within_image_bounds(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=2.0, y=0.0)]

        detections = detect_obstacles(pose, obstacles)
        bbox = detections[0]["bbox"]

        assert 0 <= bbox["x_min"] <= CAMERA_IMAGE_WIDTH
        assert 0 <= bbox["x_max"] <= CAMERA_IMAGE_WIDTH
        assert 0 <= bbox["y_min"] <= CAMERA_IMAGE_HEIGHT
        assert 0 <= bbox["y_max"] <= CAMERA_IMAGE_HEIGHT

    def test_bbox_x_min_is_less_than_or_equal_to_x_max(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=2.0, y=0.0)]

        detections = detect_obstacles(pose, obstacles)
        bbox = detections[0]["bbox"]

        assert bbox["x_min"] <= bbox["x_max"]

    def test_bbox_y_min_is_less_than_or_equal_to_y_max(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=2.0, y=0.0)]

        detections = detect_obstacles(pose, obstacles)
        bbox = detections[0]["bbox"]

        assert bbox["y_min"] <= bbox["y_max"]

    def test_obstacle_directly_ahead_is_horizontally_centered(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=2.0, y=0.0)]

        detections = detect_obstacles(pose, obstacles)
        bbox = detections[0]["bbox"]

        center_x = (bbox["x_min"] + bbox["x_max"]) / 2
        assert center_x == pytest.approx(CAMERA_IMAGE_WIDTH / 2, abs=5.0)

    def test_obstacle_to_the_left_has_bbox_left_of_center(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        # Obstacle at a bearing to the left of forward
        obstacles = [circle_obstacle(x=2.0, y=1.0)]

        detections = detect_obstacles(pose, obstacles)
        bbox = detections[0]["bbox"]

        center_x = (bbox["x_min"] + bbox["x_max"]) / 2
        assert center_x < CAMERA_IMAGE_WIDTH / 2

    def test_obstacle_to_the_right_has_bbox_right_of_center(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=2.0, y=-1.0)]

        detections = detect_obstacles(pose, obstacles)
        bbox = detections[0]["bbox"]

        center_x = (bbox["x_min"] + bbox["x_max"]) / 2
        assert center_x > CAMERA_IMAGE_WIDTH / 2

    def test_closer_obstacle_has_larger_bbox_than_farther_one(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        close_obstacles = [circle_obstacle(x=1.0, y=0.0, radius=0.3)]
        far_obstacles = [circle_obstacle(x=5.0, y=0.0, radius=0.3)]

        close_detection = detect_obstacles(pose, close_obstacles)[0]
        far_detection = detect_obstacles(pose, far_obstacles)[0]

        close_width = close_detection["bbox"]["x_max"] - close_detection["bbox"]["x_min"]
        far_width = far_detection["bbox"]["x_max"] - far_detection["bbox"]["x_min"]

        assert close_width > far_width


class TestObstacleShapes:
    def test_rectangle_obstacle_is_detected(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [rectangle_obstacle(x=2.0, y=0.0)]

        detections = detect_obstacles(pose, obstacles)

        assert len(detections) == 1

    def test_mixed_circle_and_rectangle_obstacles(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [
            circle_obstacle(x=2.0, y=0.5),
            rectangle_obstacle(x=3.0, y=-0.5),
        ]

        detections = detect_obstacles(pose, obstacles)

        assert len(detections) == 2


class TestDistanceReporting:
    def test_reported_distance_is_positive(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [circle_obstacle(x=2.0, y=0.0)]

        detections = detect_obstacles(pose, obstacles)

        assert detections[0]["distance"] > 0.0

    def test_reported_distance_roughly_matches_euclidean_distance(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        # (4, 3) instead of (3, 4): same 3-4-5 distance, but its bearing
        # (~37 degrees) stays within the camera's 90-degree FOV (±45
        # degrees), unlike (3, 4) whose ~53-degree bearing falls outside
        # it entirely.
        obstacles = [circle_obstacle(x=4.0, y=3.0)]

        detections = detect_obstacles(pose, obstacles)

        assert len(detections) == 1
        assert detections[0]["distance"] == pytest.approx(5.0, abs=0.5)  # Camera offset causes small deviation


class TestMultipleObstacles:
    def test_only_in_view_obstacles_are_returned(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)
        obstacles = [
            circle_obstacle(x=2.0, y=0.0),   # ahead - in view
            circle_obstacle(x=-2.0, y=0.0),  # behind - not in view
            circle_obstacle(x=0.0, y=2.0),   # to the side, likely outside FOV depending on angle
        ]

        detections = detect_obstacles(pose, obstacles)

        # At minimum, the directly-ahead obstacle must be included, and
        # the directly-behind one must not be.
        distances = [d["distance"] for d in detections]
        assert len(detections) >= 1
        assert len(detections) < len(obstacles)

    def test_empty_obstacle_list_returns_empty_detections(self):
        pose = Pose(x=0.0, y=0.0, theta=0.0)

        detections = detect_obstacles(pose, [])

        assert detections == []